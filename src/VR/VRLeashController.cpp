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
        // Frames the hand has to have been travelling before the acceleration ceiling is
        // relaxed: a player position jump is a single-frame event by construction.
        constexpr std::size_t kSustainedGestureFrames = 3;
        // What the ceiling becomes for those frames.
        constexpr float kSustainedCeilingScale = 3.0F;
        // Body speed past which the game moved the player rather than the player walking.
        // Logged locomotion peaked at 394; the gentlest logged jump was 742.
        constexpr float kBodyTeleportSpeed = 600.0F;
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

        // The collar rides a bone, so its displacement carries animation and ragdoll jitter
        // as well as travel. Taken as displacement over the window divided by real time,
        // projected onto the yank axis.
        [[nodiscard]] float CollarVelocityOver(const VRLeashController::State& a_state, const RE::NiPoint3& a_axis, float a_window) {
            if (a_state.historyCount == 0) {
                return 0.0F;
            }
            constexpr auto kHistory = VRLeashController::kSpeedHistory;
            auto displacement = 0.0F;
            auto elapsed = 0.0F;
            auto index = (a_state.historyIndex + kHistory - 1) % kHistory;
            for (std::size_t step = 0; step < a_state.historyCount; ++step) {
                const auto frameTime = a_state.frameTimes[index];
                if (frameTime <= 0.0F) {
                    break;
                }
                displacement += a_state.collarMotion[index].Dot(a_axis);
                elapsed += frameTime;
                index = (index + kHistory - 1) % kHistory;
                if (elapsed >= a_window) {
                    break;
                }
            }
            return elapsed > 0.0F ? displacement / elapsed : 0.0F;
        }

        // Hand speed over real time rather than one frame: the per-frame motions telescope
        // into a two-point difference across the window, so it reads the same at any frame
        // rate. A minimum frame count would be wrong for the same reason.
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
        const auto playerPosition = player->GetPosition();
        const auto holderAnchor = a_context.holderAnchor - playerPosition;
        // Kept whether or not a yank comes of it, so rejections can be read against it.
        const auto bodyStep = a_state.hasLastHolderAnchor ? playerPosition - a_state.lastPlayerPosition : RE::NiPoint3{};
        const auto bodySpeed = a_context.deltaTime > 0.0F ? bodyStep.Length() / a_context.deltaTime : 0.0F;
        const auto previousAnchor = a_state.lastHolderAnchor;
        const auto previousAnchorWorld = a_state.lastHolderAnchorWorld;
        const auto previousCollarAnchor = a_state.lastCollarAnchor;
        const auto hadPrevious = a_state.hasLastHolderAnchor;
        a_state.lastHolderAnchor = holderAnchor;
        a_state.lastHolderAnchorWorld = a_context.holderAnchor;
        a_state.lastCollarAnchor = a_context.collarAnchor;
        a_state.lastPlayerPosition = playerPosition;
        a_state.hasLastHolderAnchor = true;
        if (!hadPrevious) {
            a_state.yankTravel = 0.0F;
            a_state.yankFastTime = 0.0F;
            a_state.yankFastFrames = 0;
            return {};
        }

        // Discarded unsampled so a teleport cannot trigger or feed anything.
        if (bodySpeed > kBodyTeleportSpeed) {
            if (_diagnosticsEnabled) {
                SKSE::log::info("Yank on {:08X} ignored a frame the game moved the player: body {:.0f} u/s ({:.1f} units) in {:.1f}ms", a_context.leashed->GetFormID(), bodySpeed,
                    bodyStep.Length(), a_context.deltaTime * 1000.0F);
            }
            a_state.yankTravel = 0.0F;
            a_state.yankFastTime = 0.0F;
            a_state.yankFastFrames = 0;
            // The windows restart from here: the gap stops the samples summing to a real
            // displacement.
            a_state.historyCount = 0;
            return {};
        }

        const auto handMotion = holderAnchor - previousAnchor;
        auto handDirection = handMotion;
        const auto travelled = handDirection.Unitize();
        const auto speed = travelled / a_context.deltaTime;
        // Sampled before any of the gates, so the run-up to a yank is on record.
        PushSpeedSample(a_state, speed, handMotion, a_context.collarAnchor - previousCollarAnchor, a_context.deltaTime);
        // The history keeps the raw per-frame figure for the acceleration gate; the gates
        // below use the windowed speed, which is the same number at any frame rate.
        const auto windowedSpeed = MeanHandSpeed(a_state, kHandSpeedWindow);

        if (a_state.yankCooldown > 0.0F) {
            a_state.yankTravel = 0.0F;
            a_state.yankFastTime = 0.0F;
            a_state.yankFastFrames = 0;
            return {};
        }
        if (windowedSpeed < _settings.yankSpeed) {
            a_state.yankTravel = 0.0F;
            a_state.yankFastTime = 0.0F;
            a_state.yankFastFrames = 0;
            return {};
        }

        // Distance covered while the hand has stayed fast, so a lone spiking frame - a
        // tracking glitch, a snapped-back controller - cannot pass for a yank on its own.
        a_state.yankTravel += travelled;
        a_state.yankFastTime += a_context.deltaTime;
        ++a_state.yankFastFrames;
        if (a_state.yankTravel < _settings.yankMinimumTravel) {
            return {};
        }

        // A jump covers a fixed distance in one frame, so the speed it reads scales as
        // 1/dt, and so does the tracking noise it has to be told apart from. The ceiling
        // is therefore scaled to the frame time it was measured over; the sustained
        // relaxation keeps a real pull alive at low frame rates.
        const auto acceleration = AccelerationOver(a_state, kAccelerationWindow);
        const auto frameTime = acceleration.frames > 0 ? acceleration.elapsed / static_cast<float>(acceleration.frames) : a_context.deltaTime;
        const auto sustained = a_state.yankFastFrames >= kSustainedGestureFrames;
        const auto ceiling = _settings.yankMaximumAcceleration * (kReferenceFrameTime / std::max(frameTime, 0.001F)) * (sustained ? kSustainedCeilingScale : 1.0F);
        if (acceleration.value > ceiling) {
            if (_diagnosticsEnabled) {
                SKSE::log::info("Yank on {:08X} dropped: accel {:.0f} over {}f past the {:.0f} {} ceiling | hand {:.0f} raw {:.0f} windowed, travel {:.1f} in {:.0f}ms | body {:.0f} u/s ({:.1f} units) | frames {:.1f}ms",
                    a_context.leashed->GetFormID(), acceleration.value, a_state.yankFastFrames, ceiling, sustained ? "sustained" : "single-frame", speed, windowedSpeed, a_state.yankTravel,
                    a_state.yankFastTime * 1000.0F, bodySpeed, bodyStep.Length(), frameTime * 1000.0F);
            }
            a_state.yankTravel = 0.0F;
            a_state.yankFastTime = 0.0F;
            a_state.yankFastFrames = 0;
            return {};
        }

        const auto yank = EvaluateYank(a_state, a_context, handMotion, handDirection, previousAnchorWorld, _settings.yankImpulseScale);
        if (!yank.triggered) {
            return {};
        }

        // Too soft to be worth a ragdoll.
        if (yank.speed < _settings.yankMinimumImpulse) {
            return {};
        }

        if (_diagnosticsEnabled) {
            SKSE::log::info("Yank on {:08X} passed: accel {:.0f} over {}f under the {:.0f} {} ceiling | hand {:.0f} raw {:.0f} windowed, travel {:.1f} in {:.0f}ms | body {:.0f} u/s ({:.1f} units) | frames {:.1f}ms",
                a_context.leashed->GetFormID(), acceleration.value, a_state.yankFastFrames, ceiling, sustained ? "sustained" : "single-frame", speed, windowedSpeed, a_state.yankTravel,
                a_state.yankFastTime * 1000.0F, bodySpeed, bodyStep.Length(), frameTime * 1000.0F);
        }

        a_state.yankTravel = 0.0F;
        a_state.yankFastTime = 0.0F;
        a_state.yankFastFrames = 0;
        a_state.yankCooldown = kYankCooldown;
        return yank;
    }

    VRLeashController::Yank VRLeashController::EvaluateYank(const State& a_state, const Context& a_context, const RE::NiPoint3& a_handMotion, const RE::NiPoint3& a_handDirection,
        const RE::NiPoint3& a_previousAnchorWorld, float a_scale) const {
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

        // What lands is the closing speed along the impulse. The legs help at full weight
        // and fight at a fraction of it; the actor own travel is deducted under weight.
        const auto bodyMotion = worldMotion - a_handMotion;
        const auto handSpeed = a_handMotion.Dot(impulseDirection) / a_context.deltaTime;
        const auto bodySpeed = bodyMotion.Dot(impulseDirection) / a_context.deltaTime;
        const auto collarSpeed = CollarVelocityOver(a_state, impulseDirection, _settings.yankCollarWindow);
        const auto bodyContribution = bodySpeed >= 0.0F ? bodySpeed : bodySpeed * _settings.yankOpposingWeight;
        const auto closingSpeed = std::max(handSpeed + bodyContribution - collarSpeed * _settings.yankLeashedWeight, 0.0F);

        // Bent around the pivot rather than taken flat, so a half-hearted tug is softer
        // than its speed and a hard one is harder.
        const auto shapedSpeed = closingSpeed > 0.0F ? std::min(_settings.yankSpeedPivot * std::pow(closingSpeed / _settings.yankSpeedPivot, _settings.yankSpeedCurve), kMaximumYankSpeed) : 0.0F;
        auto finalDirection = impulseDirection;
        auto finalSpeed = shapedSpeed * a_scale;

        // Lift on a yank against an actor already down, applied to the upward part alone.
        if (a_context.leashedDown && finalDirection.z > 0.0F) {
            finalDirection.z *= _settings.yankDownLift;
            finalSpeed *= finalDirection.Unitize();
        }
        // Halfway up they have their own momentum to overcome, so the whole vector gains.
        if (a_context.leashedGettingUp) {
            finalSpeed *= _settings.yankGetUpBoost;
        }
        if (_diagnosticsEnabled) {
            SKSE::log::info("Yank force on {:08X}{}: hand {:.0f} + legs {:.0f} - theirs {:.0f} = closing {:.0f}, shaped {:.0f}, impulse {:.0f} u/s", a_context.leashed->GetFormID(),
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
        if (_diagnosticsEnabled) {
            SKSE::log::info("Holding leash holder {:08X} while the player is out of leash", a_holder.GetFormID());
        }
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
