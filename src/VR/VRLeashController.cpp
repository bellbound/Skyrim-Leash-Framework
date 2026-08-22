#include "VRLeashController.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <string_view>
#include <type_traits>
#include <variant>

#include "../Movement/DirectLocomotion.h"
#include "../PCH.h"
#include "MovementClamp.h"

namespace LeashFramework::VR {
    namespace {
        constexpr float kYankCooldown = 0.4F;
        constexpr float kDirectionEpsilon = 0.001F;
        constexpr float kAccelerationWindow = 0.033F;
        constexpr float kReferenceFrameTime = 1.0F / 60.0F;
        constexpr float kHandSpeedWindow = 0.033F;
        constexpr float kCollarTrackShort = 0.05F;
        constexpr float kCollarTrackLong = 0.15F;
        // Never longer than the cooldown, so a drag cannot outlive the window that
        // stops it being read as a new yank.
        constexpr float kYankSustainDuration = kYankCooldown;
        constexpr float kMaximumYankSpeed = 2500.0F;

        // Bones the player's hands drive, through the VR skeleton or a held node.
        constexpr std::array kHandHeldBones{"hand"sv, "forearm"sv, "upperarm"sv, "finger"sv, "weapon"sv, "shield"sv, "wand"sv, "controller"sv};

        [[nodiscard]] bool ContainsInsensitive(std::string_view a_haystack, std::string_view a_needle) {
            if (a_needle.empty() || a_needle.size() > a_haystack.size()) {
                return false;
            }
            const auto lower = [](char a_character) { return static_cast<char>(std::tolower(static_cast<unsigned char>(a_character))); };
            for (std::size_t start = 0; start + a_needle.size() <= a_haystack.size(); ++start) {
                bool matched = true;
                for (std::size_t index = 0; index < a_needle.size(); ++index) {
                    if (lower(a_haystack[start + index]) != a_needle[index]) {
                        matched = false;
                        break;
                    }
                }
                if (matched) {
                    return true;
                }
            }
            return false;
        }

        void PushSpeedSample(VRLeashController::State& a_state, float a_speed, const RE::NiPoint3& a_handMotion, const RE::NiPoint3& a_collarMotion, float a_deltaTime) {
            a_state.handMotion[a_state.historyIndex] = a_handMotion;
            a_state.speedHistory[a_state.historyIndex] = a_speed;
            a_state.frameTimes[a_state.historyIndex] = a_deltaTime;
            a_state.collarMotion[a_state.historyIndex] = a_collarMotion;
            a_state.historyIndex = (a_state.historyIndex + 1) % VRLeashController::kSpeedHistory;
            a_state.historyCount = std::min(a_state.historyCount + 1, VRLeashController::kSpeedHistory);
        }

        struct Acceleration {
            float value{};
            float elapsed{};
            std::size_t frames{};
        };

        // Mean acceleration over the most recent a_window seconds, in units per second
        // squared. A window of zero gives the last frame alone. The frames it actually
        // covered come back with it, because the ceiling it is judged against depends on
        // how long they were.
        [[nodiscard]] Acceleration AccelerationOver(const VRLeashController::State& a_state, float a_window) {
            if (a_state.historyCount < 2) {
                return {};
            }
            constexpr auto kHistory = VRLeashController::kSpeedHistory;
            auto index = (a_state.historyIndex + kHistory - 1) % kHistory;
            const auto currentSpeed = a_state.speedHistory[index];
            auto elapsed = 0.0F;
            auto earliest = currentSpeed;
            std::size_t frames = 0;
            for (std::size_t step = 1; step < a_state.historyCount; ++step) {
                elapsed += a_state.frameTimes[index];
                ++frames;
                index = (index + kHistory - 1) % kHistory;
                earliest = a_state.speedHistory[index];
                if (elapsed >= a_window) {
                    break;
                }
            }
            return {.value = elapsed > 0.0F ? (currentSpeed - earliest) / elapsed : 0.0F, .elapsed = elapsed, .frames = frames};
        }

        struct CollarTrack {
            float instant{};   // the single frame the deduction is actually taken from
            float mean{};      // what that frame would read if it were smoothed
            float peak{};
            float trough{};
            float deviation{};  // rms spread about the mean: how far a frame typically sits from it
            float chop{};       // mean change between neighbouring frames: noise rather than motion
            // Displacement over the window divided by the real time it spanned. This is
            // the honest velocity, and the one the deduction uses: a mean of per-frame
            // speeds would weight a short frame the same as a long one.
            float velocity{};
            float window{};
            std::size_t frames{};
        };

        // The collar rides a bone, so a one-frame difference of its position carries
        // animation and ragdoll jitter as well as travel. Walked back over a window and
        // projected onto the axis the yank landed along, which is the only direction the
        // deduction cares about.
        [[nodiscard]] CollarTrack MeasureCollarTrack(const VRLeashController::State& a_state, const RE::NiPoint3& a_axis, float a_window) {
            CollarTrack track{};
            if (a_state.historyCount == 0) {
                return track;
            }
            constexpr auto kHistory = VRLeashController::kSpeedHistory;
            std::array<float, kHistory> samples{};
            auto displacement = 0.0F;
            auto index = (a_state.historyIndex + kHistory - 1) % kHistory;
            for (std::size_t step = 0; step < a_state.historyCount; ++step) {
                const auto frameTime = a_state.frameTimes[index];
                if (frameTime <= 0.0F) {
                    break;
                }
                const auto projected = a_state.collarMotion[index].Dot(a_axis);
                samples[track.frames++] = projected / frameTime;
                displacement += projected;
                track.window += frameTime;
                index = (index + kHistory - 1) % kHistory;
                if (track.window >= a_window) {
                    break;
                }
            }
            if (track.frames == 0) {
                return track;
            }

            track.instant = samples[0];
            track.peak = samples[0];
            track.trough = samples[0];
            auto total = 0.0F;
            for (std::size_t i = 0; i < track.frames; ++i) {
                total += samples[i];
                track.peak = std::max(track.peak, samples[i]);
                track.trough = std::min(track.trough, samples[i]);
                if (i > 0) {
                    track.chop += std::abs(samples[i] - samples[i - 1]);
                }
            }
            track.mean = total / static_cast<float>(track.frames);
            track.velocity = track.window > 0.0F ? displacement / track.window : 0.0F;
            auto squared = 0.0F;
            for (std::size_t i = 0; i < track.frames; ++i) {
                const auto difference = samples[i] - track.mean;
                squared += difference * difference;
            }
            track.deviation = std::sqrt(squared / static_cast<float>(track.frames));
            if (track.frames > 1) {
                track.chop /= static_cast<float>(track.frames - 1);
            }
            return track;
        }

        // What the hand speed would read if it were taken over real time rather than one
        // frame. Logged next to the raw figure so the thresholds can be moved onto it
        // without guessing at the factor.
        [[nodiscard]] float MeanHandSpeed(const VRLeashController::State& a_state, float a_window) {
            if (a_state.historyCount == 0) {
                return 0.0F;
            }
            constexpr auto kHistory = VRLeashController::kSpeedHistory;
            RE::NiPoint3 displacement;
            auto elapsed = 0.0F;
            auto index = (a_state.historyIndex + kHistory - 1) % kHistory;
            for (std::size_t step = 0; step < a_state.historyCount; ++step) {
                const auto frameTime = a_state.frameTimes[index];
                if (frameTime <= 0.0F) {
                    break;
                }
                displacement += a_state.handMotion[index];
                elapsed += frameTime;
                index = (index + kHistory - 1) % kHistory;
                if (elapsed >= a_window) {
                    break;
                }
            }
            return elapsed > 0.0F ? displacement.Length() / elapsed : 0.0F;
        }

        [[nodiscard]] bool CanHold(const RE::Actor& a_actor) {
            const auto* actorState = a_actor.AsActorState();
            return !a_actor.IsDead(false) && !a_actor.IsInRagdollState() && !actorState->IsUnconscious() && actorState->GetLifeState() != RE::ACTOR_LIFE_STATE::kRestrained &&
                   !a_actor.GetActorRuntimeData().boolFlags.any(RE::Actor::BOOL_FLAGS::kMovementBlocked);
        }

        // The thumbstick basis flattened to the ground plane, matching the conversion
        // PullController uses to read the player's move input.
        [[nodiscard]] bool GetStickBasis(const RE::Actor& a_player, RE::NiPoint3& a_right, RE::NiPoint3& a_forward) {
            if (const auto* camera = RE::PlayerCamera::GetSingleton(); camera && camera->cameraRoot) {
                const auto& rotation = camera->cameraRoot->world.rotate;
                a_right = {rotation.entry[0][0], rotation.entry[1][0], 0.0F};
                a_forward = {rotation.entry[0][1], rotation.entry[1][1], 0.0F};
            } else {
                const auto heading = a_player.GetAngleZ();
                a_right = {std::cos(heading), -std::sin(heading), 0.0F};
                a_forward = {std::sin(heading), std::cos(heading), 0.0F};
            }
            return a_right.Unitize() > kDirectionEpsilon && a_forward.Unitize() > kDirectionEpsilon;
        }

        [[nodiscard]] bool UseLeftHandForMovement(std::int32_t a_movementHand) {
            switch (a_movementHand) {
                case 1:
                    return true;
                case 2:
                    return false;
                default:
                    // Movement lives on the off hand, which left-handed mode swaps.
                    return !RE::BSOpenVRControllerDevice::IsLeftHandedMode();
            }
        }
    }  // namespace

    bool IsHandHeldAnchor(const LeashAnchorDefinition& a_anchor) {
        return std::visit(
            []<typename T>(const T& a_value) {
                if constexpr (std::is_same_v<T, HandAnchor>) {
                    return true;
                } else if constexpr (std::is_same_v<T, ActorBoneAnchor>) {
                    return std::ranges::any_of(kHandHeldBones, [&](std::string_view a_bone) { return ContainsInsensitive(a_value.boneName, a_bone); });
                } else {
                    return false;
                }
            },
            a_anchor);
    }

    void VRLeashController::SetSettings(VRLeashSettings a_settings) noexcept {
        const VRLeashSettings defaults;
        a_settings.softZone = std::isfinite(a_settings.softZone) ? std::max(a_settings.softZone, 1.0F) : defaults.softZone;
        a_settings.yankSpeed = std::isfinite(a_settings.yankSpeed) ? std::max(a_settings.yankSpeed, 1.0F) : defaults.yankSpeed;
        a_settings.yankMinimumTravel = std::isfinite(a_settings.yankMinimumTravel) ? std::max(a_settings.yankMinimumTravel, 0.0F) : defaults.yankMinimumTravel;
        a_settings.yankMaximumAcceleration = std::isfinite(a_settings.yankMaximumAcceleration) ? std::max(a_settings.yankMaximumAcceleration, 0.0F) : defaults.yankMaximumAcceleration;
        a_settings.yankMinimumImpulse = std::isfinite(a_settings.yankMinimumImpulse) ? std::max(a_settings.yankMinimumImpulse, 0.0F) : defaults.yankMinimumImpulse;
        a_settings.yankSustainScale = std::isfinite(a_settings.yankSustainScale) ? std::max(a_settings.yankSustainScale, 0.0F) : defaults.yankSustainScale;
        a_settings.yankSustainSpeed = std::isfinite(a_settings.yankSustainSpeed) ? std::max(a_settings.yankSustainSpeed, 0.0F) : defaults.yankSustainSpeed;
        a_settings.yankCollarWindow = std::isfinite(a_settings.yankCollarWindow) ? std::clamp(a_settings.yankCollarWindow, 0.0F, 0.3F) : defaults.yankCollarWindow;
        a_settings.yankDownLift = std::isfinite(a_settings.yankDownLift) ? std::max(a_settings.yankDownLift, 0.0F) : defaults.yankDownLift;
        a_settings.yankGetUpBoost = std::isfinite(a_settings.yankGetUpBoost) ? std::max(a_settings.yankGetUpBoost, 0.0F) : defaults.yankGetUpBoost;
        a_settings.yankAlignment = std::isfinite(a_settings.yankAlignment) ? std::clamp(a_settings.yankAlignment, 0.0F, 1.0F) : defaults.yankAlignment;
        a_settings.yankImpulseScale = std::isfinite(a_settings.yankImpulseScale) ? std::max(a_settings.yankImpulseScale, 0.0F) : defaults.yankImpulseScale;
        a_settings.yankSpeedPivot = std::isfinite(a_settings.yankSpeedPivot) ? std::max(a_settings.yankSpeedPivot, 1.0F) : defaults.yankSpeedPivot;
        a_settings.yankSpeedCurve = std::isfinite(a_settings.yankSpeedCurve) ? std::clamp(a_settings.yankSpeedCurve, 0.1F, 4.0F) : defaults.yankSpeedCurve;
        a_settings.yankRopeBias = std::isfinite(a_settings.yankRopeBias) ? std::clamp(a_settings.yankRopeBias, 0.0F, 1.0F) : defaults.yankRopeBias;
        a_settings.yankOpposingWeight = std::isfinite(a_settings.yankOpposingWeight) ? std::clamp(a_settings.yankOpposingWeight, 0.0F, 1.0F) : defaults.yankOpposingWeight;
        a_settings.yankLeashedWeight = std::isfinite(a_settings.yankLeashedWeight) ? std::clamp(a_settings.yankLeashedWeight, 0.0F, 1.0F) : defaults.yankLeashedWeight;
        a_settings.yankImpulseRadius = std::isfinite(a_settings.yankImpulseRadius) ? std::max(a_settings.yankImpulseRadius, 0.0F) : defaults.yankImpulseRadius;
        a_settings.movementHand = std::clamp(a_settings.movementHand, 0, 2);
        _settings = a_settings;
    }

    VRLeashController::Yank VRLeashController::UpdateYank(State& a_state, const Context& a_context) {
        if (!MovementClamp::IsVR()) {
            return {};
        }
        a_state.yankCooldown = std::max(a_state.yankCooldown - a_context.deltaTime, 0.0F);

        auto* player = RE::PlayerCharacter::GetSingleton();
        const auto eligible = _settings.yank && a_context.holderHandAnchor && a_context.leashed && a_context.holder == player && a_context.leashed != player;
        if (!eligible) {
            a_state.hasLastHolderAnchor = false;
            return {};
        }

        // Measured against the body so walking, riding and teleporting do not read as
        // hand movement.
        const auto holderAnchor = a_context.holderAnchor - player->GetPosition();
        const auto previousAnchor = a_state.lastHolderAnchor;
        const auto previousAnchorWorld = a_state.lastHolderAnchorWorld;
        const auto previousCollarAnchor = a_state.lastCollarAnchor;
        const auto hadPrevious = a_state.hasLastHolderAnchor;
        a_state.lastHolderAnchor = holderAnchor;
        a_state.lastHolderAnchorWorld = a_context.holderAnchor;
        a_state.lastCollarAnchor = a_context.collarAnchor;
        a_state.hasLastHolderAnchor = true;
        if (!hadPrevious) {
            a_state.yankTravel = 0.0F;
            a_state.yankFastTime = 0.0F;
            return {};
        }

        const auto handMotion = holderAnchor - previousAnchor;
        auto handDirection = handMotion;
        const auto travelled = handDirection.Unitize();
        const auto speed = travelled / a_context.deltaTime;
        // Sampled before any of the gates, so the run-up to a yank is on record even for
        // the frames that were too slow to count towards one.
        PushSpeedSample(a_state, speed, handMotion, a_context.collarAnchor - previousCollarAnchor, a_context.deltaTime);
        // The history keeps the raw per-frame figure, because the acceleration gate needs
        // to see the single-frame spike a position jump makes. The gates below use the
        // windowed speed, which is the same number at any frame rate.
        const auto windowedSpeed = MeanHandSpeed(a_state, kHandSpeedWindow);

        // The hit has landed and the hand is still going, so keep feeding it rather than
        // letting one frame decide the whole pull. Sits inside the cooldown, which is what
        // keeps the drag from reading as a fresh yank.
        if (a_state.yankSustainTime > 0.0F) {
            a_state.yankTravel = 0.0F;
            a_state.yankFastTime = 0.0F;
            a_state.yankSustainTime = std::max(a_state.yankSustainTime - a_context.deltaTime, 0.0F);
            Yank drag{};
            if (windowedSpeed >= _settings.yankSustainSpeed) {
                a_state.yankSustainElapsed += a_context.deltaTime;
                drag = EvaluateYank(a_state, a_context, handMotion, handDirection, previousAnchorWorld, _settings.yankSustainScale, false);
            } else {
                // The hand stopped, so the pull is over whatever is left of the window.
                a_state.yankSustainTime = 0.0F;
            }
            if (a_state.yankSustainTime <= 0.0F) {
                if (a_state.yankSustainElapsed > 0.0F) {
                    SKSE::log::info("Yank drag on {:08X} fed for {:.0f}ms", a_context.leashed->GetFormID(), a_state.yankSustainElapsed * 1000.0F);
                }
                a_state.yankSustainElapsed = 0.0F;
            }
            if (drag.triggered && drag.speed > 0.0F) {
                drag.sustained = true;
                return drag;
            }
            return {};
        }
        if (a_state.yankCooldown > 0.0F) {
            a_state.yankTravel = 0.0F;
            a_state.yankFastTime = 0.0F;
            a_state.yankSustainElapsed = 0.0F;
            return {};
        }
        if (windowedSpeed < _settings.yankSpeed) {
            a_state.yankTravel = 0.0F;
            a_state.yankFastTime = 0.0F;
            return {};
        }

        // Distance covered while the hand has stayed fast, so a lone spiking frame - a
        // tracking glitch, a snapped-back controller - cannot pass for a yank on its own.
        a_state.yankTravel += travelled;
        a_state.yankFastTime += a_context.deltaTime;
        if (a_state.yankTravel < _settings.yankMinimumTravel) {
            return {};
        }

        // A hand cannot gain speed this hard. What can is the player position jumping under
        // a still hand, which the body-relative gesture reads as an enormous one-frame yank
        // and which clears the travel gate in that single frame. Measured against real
        // yanks the two do not overlap, so this costs nothing real.
        // A jump covers a fixed distance in one frame, so the speed it reads scales as
        // 1/dt, and so does the tracking noise it has to be told apart from. The real
        // acceleration of a real yank does neither. A ceiling fixed in absolute terms
        // therefore only holds at the frame rate it was measured at - at 90Hz it would sit
        // below the worst honest yank and reject the lot. Scaled to the frames it was
        // actually taken over: unchanged at 60, correct elsewhere.
        const auto acceleration = AccelerationOver(a_state, kAccelerationWindow);
        const auto frameTime = acceleration.frames > 0 ? acceleration.elapsed / static_cast<float>(acceleration.frames) : a_context.deltaTime;
        const auto ceiling = _settings.yankMaximumAcceleration * (kReferenceFrameTime / std::max(frameTime, 0.001F));
        if (acceleration.value > ceiling) {
            SKSE::log::info("Yank against {:08X} dropped: {:.0f} u/s in {:.0f}ms is {:.0f} u/s2, past the {:.0f} ceiling for {:.1f}ms frames", a_context.leashed->GetFormID(), speed,
                a_state.yankFastTime * 1000.0F, acceleration.value, ceiling, frameTime * 1000.0F);
            a_state.yankTravel = 0.0F;
            a_state.yankFastTime = 0.0F;
            return {};
        }

        const auto yank = EvaluateYank(a_state, a_context, handMotion, handDirection, previousAnchorWorld, _settings.yankImpulseScale, true);
        if (!yank.triggered) {
            return {};
        }

        // Too soft to be worth a ragdoll. Left uncommitted rather than reset, so a tug
        // still building has the next frame to earn it.
        if (yank.speed < _settings.yankMinimumImpulse) {
            return {};
        }

        SKSE::log::info("Yank run-up for {:08X}: speed {:.0f} u/s over {:.0f}ms and {:.1f} units, accel {:.0f} u/s2", a_context.leashed->GetFormID(), speed,
            a_state.yankFastTime * 1000.0F, a_state.yankTravel, acceleration.value);
        SKSE::log::info("Hand for {:08X}: one frame {:.0f}, gated on {:.0f} over 33ms, 50ms {:.0f}, 100ms {:.0f} u/s", a_context.leashed->GetFormID(), speed, windowedSpeed,
            MeanHandSpeed(a_state, 0.05F), MeanHandSpeed(a_state, 0.1F));

        // Nothing smooths the deduction yet. Logged so it can be seen whether the single
        // frame it is taken from is representative of where the collar was actually going,
        // or whether bone jitter is deciding a slice of the impulse.
        const auto shortTrack = MeasureCollarTrack(a_state, yank.direction, kCollarTrackShort);
        const auto longTrack = MeasureCollarTrack(a_state, yank.direction, kCollarTrackLong);
        SKSE::log::info(
            "Collar track for {:08X} along the yank: now {:.0f}, mean {:.0f} over {:.0f}ms, {:.0f} over {:.0f}ms ({} frames), peak {:.0f}, low {:.0f}, rms {:.0f}, chop {:.0f} u/s; deduction {:.0f} -> {:.0f}",
            a_context.leashed->GetFormID(), longTrack.instant, shortTrack.mean, shortTrack.window * 1000.0F, longTrack.mean, longTrack.window * 1000.0F, longTrack.frames, longTrack.peak,
            longTrack.trough, longTrack.deviation, longTrack.chop, longTrack.instant * _settings.yankLeashedWeight, longTrack.mean * _settings.yankLeashedWeight);

        a_state.yankTravel = 0.0F;
        a_state.yankFastTime = 0.0F;
        a_state.yankCooldown = kYankCooldown;
        a_state.yankSustainTime = _settings.yankSustain ? kYankSustainDuration : 0.0F;
        a_state.yankSustainElapsed = 0.0F;
        return yank;
    }

    VRLeashController::Yank VRLeashController::EvaluateYank(const State& a_state, const Context& a_context, const RE::NiPoint3& a_handMotion, const RE::NiPoint3& a_handDirection,
        const RE::NiPoint3& a_previousAnchorWorld, float a_scale, bool a_log) const {
        const auto rope = a_context.holderAnchor - a_context.collarAnchor;

        auto alignmentRope = rope;
        auto alignmentMotion = a_handDirection;
        if (a_context.leashedDown) {
            // The rope to a collar on the floor runs mostly vertical, so aligning against
            // it would ask for a yank straight up. Judge the pull along the ground, which
            // is what dragging one of them actually looks like.
            alignmentRope.z = 0.0F;
            alignmentMotion.z = 0.0F;
            alignmentMotion.Unitize();
        }

        // Directly under the hand there is no direction to align against, so anything counts.
        if (alignmentRope.Unitize() > kDirectionEpsilon && alignmentMotion.Dot(alignmentRope) < _settings.yankAlignment) {
            return {};
        }

        // The gesture is what gets detected, but what lands is the hand travelling
        // through the world, so running the yank in puts the legs behind it in both
        // direction and speed.
        const auto worldMotion = a_context.holderAnchor - a_previousAnchorWorld;
        auto worldDirection = worldMotion;
        if (worldDirection.Unitize() <= kDirectionEpsilon) {
            worldDirection = a_handDirection;
        }

        // A rope only pulls along itself, so part of the motion arrives as a tug towards
        // the player whichever way the hand went. Without this, yanking straight up over
        // a floored actor lifts them and drags them nowhere.
        auto impulseDirection = worldDirection;
        if (auto ropeDirection = rope; ropeDirection.Unitize() > kDirectionEpsilon) {
            impulseDirection = worldDirection * (1.0F - _settings.yankRopeBias) + ropeDirection * _settings.yankRopeBias;
            if (impulseDirection.Unitize() <= kDirectionEpsilon) {
                impulseDirection = ropeDirection;
            }
        }

        // What lands is the closing speed along the impulse, taken apart so each half can
        // be weighted. The legs help at full weight and fight at a fraction of it, so a
        // run-in adds more than a mistimed step back takes away, with no cliff between
        // them. The actor own travel is deducted under weight: one already moving the way
        // the yank points has less to be given, but the player still counts for more.
        const auto bodyMotion = worldMotion - a_handMotion;
        const auto handSpeed = a_handMotion.Dot(impulseDirection) / a_context.deltaTime;
        const auto bodySpeed = bodyMotion.Dot(impulseDirection) / a_context.deltaTime;
        const auto collarSpeed = MeasureCollarTrack(a_state, impulseDirection, _settings.yankCollarWindow).velocity;
        const auto bodyContribution = bodySpeed >= 0.0F ? bodySpeed : bodySpeed * _settings.yankOpposingWeight;
        const auto closingSpeed = std::max(handSpeed + bodyContribution - collarSpeed * _settings.yankLeashedWeight, 0.0F);

        // Bent around the pivot rather than taken flat, so a half-hearted tug is softer
        // than its speed and a hard one is harder. A flat scale could only move both ends
        // together.
        const auto shapedSpeed = closingSpeed > 0.0F ? std::min(_settings.yankSpeedPivot * std::pow(closingSpeed / _settings.yankSpeedPivot, _settings.yankSpeedCurve), kMaximumYankSpeed) : 0.0F;
        auto finalDirection = impulseDirection;
        auto finalSpeed = shapedSpeed * a_scale;

        // Off the floor they need lifting, not scraping. The upward part alone is scaled
        // and the vector is then folded back into the speed, so the lift is real force
        // rather than a tilt that borrows from the horizontal. Nothing to boost if the
        // yank already points down.
        if (a_context.leashedDown && finalDirection.z > 0.0F) {
            finalDirection.z *= _settings.yankDownLift;
            finalSpeed *= finalDirection.Unitize();
        }
        // Halfway up they have their own momentum to overcome, so the whole vector gains.
        if (a_context.leashedGettingUp) {
            finalSpeed *= _settings.yankGetUpBoost;
        }
        if (a_log) {
            SKSE::log::info("Leash yanked against {:08X}{}: hand {:.0f}, legs {:.0f}, theirs {:.0f}, closing {:.0f}, shaped {:.0f}, impulse {:.0f} units/s", a_context.leashed->GetFormID(),
            a_context.leashedGettingUp ? " (getting up)" : (a_context.leashedDown ? " (already down)" : ""), handSpeed, bodySpeed, collarSpeed, closingSpeed, shapedSpeed, finalSpeed);
        }
        return {.direction = finalDirection, .speed = finalSpeed, .radius = _settings.yankImpulseRadius, .triggered = true};
    }

    bool VRLeashController::UpdateLeashedPlayer(State& a_state, const Context& a_context) {
        if (!MovementClamp::IsVR()) {
            return false;
        }
        auto* player = RE::PlayerCharacter::GetSingleton();
        if (!_settings.clampMovement || !player || a_context.leashed != player) {
            Release(a_state, a_context.holder);
            return false;
        }

        auto away = a_context.collarAnchor - a_context.holderAnchor;
        away.z = 0.0F;
        const auto distance = away.Unitize();
        if (distance <= kDirectionEpsilon) {
            Release(a_state, a_context.holder);
            return false;
        }

        RE::NiPoint3 right;
        RE::NiPoint3 forward;
        if (!GetStickBasis(*player, right, forward)) {
            Release(a_state, a_context.holder);
            return false;
        }

        const auto slack = std::clamp((a_context.maxLength - distance) / _settings.softZone, 0.0F, 1.0F);
        MovementClamp::Publish(UseLeftHandForMovement(_settings.movementHand), slack, away.Dot(right), away.Dot(forward));

        // Out of leash entirely: the player cannot drag an NPC holder, so hold the holder
        // where it stands rather than let it walk off a rope it is not pulling.
        if (_settings.holdHolder && slack <= 0.0F && a_context.holder && !a_context.holder->IsPlayerRef()) {
            HoldHolder(a_state, *a_context.holder);
        } else {
            Release(a_state, a_context.holder);
        }
        return true;
    }

    void VRLeashController::HoldHolder(State& a_state, RE::Actor& a_holder) {
        if (!a_state.holdingHolder) {
            if (!CanHold(a_holder) || Movement::IsDirectLocomotionActive(a_holder) || !Movement::StartDirectLocomotion(a_holder, false)) {
                return;
            }
            a_state.holdingHolder = true;
            SKSE::log::info("Holding leash holder {:08X} while the player is out of leash", a_holder.GetFormID());
        }
        if (!CanHold(a_holder) || !Movement::IsDirectLocomotionActive(a_holder)) {
            Release(a_state, std::addressof(a_holder));
            return;
        }
        static_cast<void>(Movement::DriveDirectLocomotion(a_holder, a_holder.GetPosition(), 0.0F));
    }

    void VRLeashController::Release(State& a_state, RE::Actor* a_holder) {
        if (!a_state.holdingHolder) {
            return;
        }
        a_state.holdingHolder = false;
        if (a_holder) {
            Movement::StopDirectLocomotion(*a_holder);
        }
    }
}  // namespace LeashFramework::VR
