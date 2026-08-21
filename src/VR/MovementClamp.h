#pragma once

#include "../PCH.h"

// Caps the movement thumbstick through the SkyrimVRTools controller-state hook so a
// leashed player runs out of leash instead of being dragged by direct locomotion,
// which does not move the VR player and would be unpleasant if it did.
//
// Every entry point is a no-op outside VR.
namespace LeashFramework::VR::MovementClamp {
    [[nodiscard]] bool IsVR();

    void Install();

    // Game thread. slack is 1 for no cap and 0 for a full stop when pushing straight
    // away; awayStick is the unit thumbstick direction that walks away from the leash.
    void Publish(bool a_useLeftHand, float a_slack, float a_awayStickX, float a_awayStickY);

    // Game thread, once per frame after every leash has had its say. Drops the cap if
    // nothing published this frame.
    void EndFrame();

    void Clear();
}  // namespace LeashFramework::VR::MovementClamp
