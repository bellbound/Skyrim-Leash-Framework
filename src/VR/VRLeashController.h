#pragma once

#include <array>
#include <cstddef>

#include "../Leash/LeashDefinition.h"
#include "../PCH.h"

namespace LeashFramework {
    class LeashInstance;
}

namespace LeashFramework::VR {
    struct VRLeashSettings {
        bool clampMovement{true};
        bool holdHolder{true};
        bool yank{true};
        // Distance before maximum length at which the movement cap starts biting.
        float softZone{100.0F};
        // Hand speed relative to the body, in units per second, that counts as a yank.
        // With alignment, the only thing deciding whether one triggers - and so whether
        // the actor goes down at all, however little force the yank turns out to carry.
        // Taken over kHandSpeedWindow of real time, not one frame, so the tracking noise
        // that inflates a single-frame reading at high frame rates never enters it. About
        // 10% below the old single-frame figure of 230, which is roughly what the noise
        // was worth at 60fps - provisional until the logged comparison pins it down.
        float yankSpeed{210.0F};
        // Distance the hand has to cover while above that speed, in game units, before a
        // yank counts - about 15cm at 70 units to the metre. A single spiking frame
        // carries only a couple of units, so this is what separates a gesture from a
        // glitch.
        float yankMinimumTravel{10.5F};
        // Ceiling on how fast the hand can be gaining speed, averaged over a third of a
        // frame at 90Hz. A player position jump reads as the hand crossing the room in one
        // frame; measured yanks stay under 10k while those jumps sit above 23k.
        // Quoted at 60fps and scaled to the frame time it is measured over, because both
        // the jump and the tracking noise it is separating from read as 1/dt.
        float yankMaximumAcceleration{15000.0F};
        // Impulse below which the yank is dropped instead of being delivered. A tug too
        // weak to move them should not floor them either.
        float yankMinimumImpulse{75.0F};
        // A weaker pull that keeps feeding while the hand is still travelling after the
        // hit, so a long sweep drags them along its path instead of one frame deciding
        // the whole thing. Scaled against the same shaped speed as the hit.
        bool yankSustain{true};
        float yankSustainScale{0.22F};
        // Hand speed the drag needs to stay alive. Lower than the bar to start a yank:
        // easier to keep one going than to begin one.
        float yankSustainSpeed{110.0F};
        // Real time, not frames, that the leashed actor own travel is averaged over before
        // being deducted. One frame of a bone position carries ragdoll thrash as well as
        // travel, and 15% of yanks read it with the wrong sign outright.
        float yankCollarWindow{0.05F};
        // How closely the yank has to point away from the leashed actor, as a dot
        // product. 0.866 is 30 degrees.
        float yankAlignment{0.866F};
        // Multiplies the hand speed that the yank hands to the ragdoll.
        float yankImpulseScale{0.43F};
        // Closing speed at which the response curve gives back exactly what it is given,
        // in units per second. Measured yanks run about 400 to 600 here.
        float yankSpeedPivot{500.0F};
        // Shapes the response either side of the pivot. Above one, a slow yank lands
        // softer than its speed and a fast one lands harder.
        float yankSpeedCurve{1.7F};
        // How much of the yank is redirected along the rope rather than following the
        // hand. A taut rope can only pull along itself; one is fully physical.
        float yankRopeBias{0.28F};
        // How much movement fighting the yank counts against it, against one for movement
        // helping it. Below one so a mistimed step cannot cancel a real yank.
        float yankOpposingWeight{0.35F};
        // How much of the leashed actor own movement is deducted, so one keeping pace with
        // the player is not catapulted. Below one so player movement counts for more.
        float yankLeashedWeight{0.75F};
        // Radius around the collar over which the yank falls off, in game units. Zero
        // shoves every ragdoll body alike, which slides the whole actor; a small radius
        // tugs the collar and lets the rest follow on its constraints.
        float yankImpulseRadius{30.0F};
        // Extra lift on a yank against an actor already down, applied to the upward part
        // of the impulse alone so they come up off the floor rather than scraping along it.
        float yankDownLift{1.15F};
        // Extra force on the whole impulse when they are getting up, on top of the lift.
        float yankGetUpBoost{1.10F};
        // 0 auto (the off hand), 1 left, 2 right.
        std::int32_t movementHand{};
    };

    // The VR half of a leash: the leashed player is steered by capping their thumbstick
    // rather than by direct locomotion, and a holding player can yank an NPC over.
    // Every entry point is a no-op outside VR.
    class VRLeashController {
    public:
        // Roughly a third of a second of frames, which is longer than any window the yank
        // start is measured over.
        static constexpr std::size_t kSpeedHistory = 32;

        struct State {
            // The leash end relative to the body, which is what a yank gesture is measured
            // against, and in the world, which is what it actually hits the ragdoll with.
            RE::NiPoint3 lastHolderAnchor;
            RE::NiPoint3 lastHolderAnchorWorld;
            RE::NiPoint3 lastCollarAnchor;
            // Hand speed and frame length for the last few frames, so the run-up to a yank
            // can be measured after the fact.
            std::array<float, kSpeedHistory> speedHistory{};
            std::array<float, kSpeedHistory> frameTimes{};
            // Where the collar went each frame. Kept as displacement rather than speed
            // because the axis it matters along is not known until the yank resolves.
            std::array<RE::NiPoint3, kSpeedHistory> collarMotion{};
            // The hand the same way. Only measured for now, not acted on.
            std::array<RE::NiPoint3, kSpeedHistory> handMotion{};
            std::size_t historyIndex{};
            std::size_t historyCount{};
            float yankTravel{};
            float yankFastTime{};
            float yankSustainTime{};
            float yankSustainElapsed{};
            float yankCooldown{};
            bool hasLastHolderAnchor{};
            bool holdingHolder{};
        };

        struct Context {
            RE::Actor* leashed{};
            RE::Actor* holder{};
            RE::NiPoint3 collarAnchor;
            RE::NiPoint3 holderAnchor;
            float maxLength{};
            float deltaTime{};
            bool holderHandAnchor{};
            bool leashedDown{};
            bool leashedGettingUp{};
        };

        [[nodiscard]] VRLeashSettings GetSettings() const noexcept { return _settings; }
        void SetSettings(VRLeashSettings a_settings) noexcept;

        struct Yank {
            // The hand motion bent towards the rope, and its speed in game units per second.
            RE::NiPoint3 direction;
            float speed{};
            // Set on the drag frames that follow the hit, which must not re-knock them.
            bool sustained{};
            float radius{};
            bool triggered{};
        };

        // Reports the frame on which the player yanked the leash hard enough to shove
        // the actor on the other end.
        [[nodiscard]] Yank UpdateYank(State& a_state, const Context& a_context);
        // Shared by the hit and the drag frames: the same rope bend, alignment gate and
        // closing speed, differing only in what the shaped speed is scaled by.
        [[nodiscard]] Yank EvaluateYank(const State& a_state, const Context& a_context, const RE::NiPoint3& a_handMotion, const RE::NiPoint3& a_handDirection,
            const RE::NiPoint3& a_previousAnchorWorld, float a_scale, bool a_log) const;

        // True when the leashed player is now steered by the movement cap, so the caller
        // must leave direct locomotion alone.
        [[nodiscard]] bool UpdateLeashedPlayer(State& a_state, const Context& a_context);

        void Release(State& a_state, RE::Actor* a_holder);

    private:
        void HoldHolder(State& a_state, RE::Actor& a_holder);

        VRLeashSettings _settings;
    };

    // True for a leash end the player carries on an arm, hand or controller bone.
    [[nodiscard]] bool IsHandHeldAnchor(const LeashAnchorDefinition& a_anchor);
}  // namespace LeashFramework::VR
