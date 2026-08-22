#pragma once

#include "../PCH.h"

namespace LeashFramework {
    class LeashInstance;
}

namespace LeashFramework::Recovery {
    struct ForcedRecoverySettings {
        bool enableNPCs{true};
        bool enablePlayer{};
        float distanceMultiplier{2.0F};
    };

    class ForcedRecoveryController {
    public:
        ForcedRecoveryController() = default;

        [[nodiscard]] ForcedRecoverySettings GetSettings() const noexcept { return _settings; }
        void SetSettings(ForcedRecoverySettings a_settings) noexcept;

    private:
        friend class LeashFramework::LeashInstance;

        enum class Mode { kRequestingRagdoll, kPulling, kRecovering, kCooldown };

        struct State {
            Mode mode{Mode::kRequestingRagdoll};
            float insideDistanceTime{};
            float actionRetryDelay{};
            float modeElapsed{};
            float recoveryElapsed{};
            bool active{};
            bool ownsRagdoll{};
            bool requestIssued{};
            bool knockdownObserved{};
            bool getUpEndQueued{};
            // Set by a leash yank, which ragdolls regardless of distance.
            bool forced{};
            // While the impulse time lasts, a VR yank drives the ragdoll instead of the
            // distance-derived pull: the player's hand direction, at the player's hand speed.
            RE::NiPoint3 yankDirection;
            float yankSpeed{};
            float yankImpulseTime{};
            float yankImpulseRadius{};
            // A second channel, refreshed while the hand keeps travelling after the hit.
            // Kept apart from the one above so the drag never overwrites the initial pull.
            RE::NiPoint3 sustainDirection;
            float sustainSpeed{};
            float sustainRadius{};
            float sustainTime{};
            // What each channel managed to put into the body, summed over its frames.
            float yankDelivered{};
            float sustainDelivered{};
            std::uint32_t yankFrames{};
            std::uint32_t sustainFrames{};
            RE::FormID yankFormID{};
            // Holds off our own get-up request so a yanked actor stays down a moment.
            float yankDownTime{};
        };

        [[nodiscard]] bool Update(State& a_state, RE::Actor& a_actor, const RE::NiPoint3& a_collarAnchor, const RE::NiPoint3& a_anchor, const RE::NiPoint3& a_source, float a_maxLength, float a_deltaTime);
        void RequestYank(State& a_state, RE::Actor& a_actor, const RE::NiPoint3& a_direction, float a_speed, float a_radius);
        void SustainYank(State& a_state, const RE::NiPoint3& a_direction, float a_speed, float a_radius);
        bool Release(State& a_state);
        void BeginRecovery(State& a_state);
        void BeginCooldown(State& a_state);
        [[nodiscard]] bool UpdateRecovery(State& a_state, RE::Actor& a_actor, float a_deltaTime);

        ForcedRecoverySettings _settings;
    };
}  // namespace LeashFramework::Recovery
