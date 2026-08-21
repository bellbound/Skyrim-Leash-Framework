#pragma once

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
        float yankSpeed{180.0F};
        // How closely the yank has to point away from the leashed actor, as a dot product.
        float yankAlignment{0.6F};
        // Rope tension, from minimum to maximum length, below which a yank does nothing.
        float yankMinimumTension{0.25F};
        // 0 auto (the off hand), 1 left, 2 right.
        std::int32_t movementHand{};
    };

    // The VR half of a leash: the leashed player is steered by capping their thumbstick
    // rather than by direct locomotion, and a holding player can yank an NPC over.
    // Every entry point is a no-op outside VR.
    class VRLeashController {
    public:
        struct State {
            RE::NiPoint3 lastHolderAnchor;
            float yankCooldown{};
            bool hasLastHolderAnchor{};
            bool holdingHolder{};
        };

        struct Context {
            RE::Actor* leashed{};
            RE::Actor* holder{};
            RE::NiPoint3 collarAnchor;
            RE::NiPoint3 holderAnchor;
            float minLength{};
            float maxLength{};
            float deltaTime{};
            bool holderHandAnchor{};
        };

        [[nodiscard]] VRLeashSettings GetSettings() const noexcept { return _settings; }
        void SetSettings(VRLeashSettings a_settings) noexcept;

        // True once this frame the player yanked the leash hard enough to floor the
        // actor on the other end.
        [[nodiscard]] bool UpdateYank(State& a_state, const Context& a_context);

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
