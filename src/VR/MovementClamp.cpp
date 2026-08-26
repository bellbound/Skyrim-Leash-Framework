#include "MovementClamp.h"

#include <algorithm>
#include <atomic>
#include <cmath>

#include "../PCH.h"
#include "VRHookAPI.h"

namespace LeashFramework::VR::MovementClamp {
    namespace {
        constexpr std::uint32_t kThumbstickAxis = 0;
        constexpr float kMinimumInput = 0.0001F;

        std::atomic<bool> gActive{};
        std::atomic<bool> gUseLeftHand{true};
        std::atomic<float> gSlack{1.0F};
        std::atomic<float> gAwayX{};
        std::atomic<float> gAwayY{};

        OpenVRHookManagerAPI* gHookManager{};
        vr::IVRSystem* gVRSystem{};
        bool gInstalled{};
        bool gPublishedThisFrame{};
        float gFrameSlack{1.0F};

        bool OnControllerState(vr::TrackedDeviceIndex_t a_deviceIndex, const vr::VRControllerState_t*, std::uint32_t, vr::VRControllerState_t* a_outputState) {
            if (!a_outputState || !gVRSystem || !gActive.load(std::memory_order_relaxed)) {
                return false;
            }

            const auto role = gUseLeftHand.load(std::memory_order_relaxed) ? vr::TrackedControllerRole_LeftHand : vr::TrackedControllerRole_RightHand;
            if (a_deviceIndex != gVRSystem->GetTrackedDeviceIndexForControllerRole(role)) {
                return false;
            }

            auto& axis = a_outputState->rAxis[kThumbstickAxis];
            const auto magnitude = std::sqrt(axis.x * axis.x + axis.y * axis.y);
            if (magnitude <= kMinimumInput) {
                return false;
            }

            // Only the component pointing away from the leash is capped, so walking back
            // towards the holder stays at full speed however taut the rope is.
            const auto awayness = std::max((axis.x * gAwayX.load(std::memory_order_relaxed) + axis.y * gAwayY.load(std::memory_order_relaxed)) / magnitude, 0.0F);
            const auto cap = 1.0F - awayness * (1.0F - gSlack.load(std::memory_order_relaxed));
            if (magnitude <= cap) {
                return false;
            }

            const auto scale = cap / magnitude;
            axis.x *= scale;
            axis.y *= scale;
            return true;
        }
    }  // namespace

    bool IsVR() {
        static const bool isVR = REL::Module::IsVR();
        return isVR;
    }

    // Soft dependency: needs the SkyrimVRTools SKSE plugin. Without it only the movement
    // cap is disabled; everything else works.
    void Install() {
        if (gInstalled || !IsVR()) {
            return;
        }

        gHookManager = RequestOpenVRHookManagerObject();
        if (!gHookManager) {
            SKSE::log::warn("SkyrimVRTools is not installed; leashed players will not have their movement capped");
            return;
        }

        gVRSystem = gHookManager->GetVRSystem();
        if (!gVRSystem) {
            SKSE::log::warn("SkyrimVRTools returned no IVRSystem; leashed players will not have their movement capped");
            gHookManager = nullptr;
            return;
        }

        gHookManager->RegisterControllerStateCB(&OnControllerState);
        gInstalled = true;
        SKSE::log::info("Installed VR movement clamp");
    }

    void Publish(bool a_useLeftHand, float a_slack, float a_awayStickX, float a_awayStickY) {
        if (!gInstalled) {
            return;
        }

        const auto slack = std::isfinite(a_slack) ? std::clamp(a_slack, 0.0F, 1.0F) : 1.0F;
        // Several leashes can hold the same player; the shortest one wins.
        if (!gPublishedThisFrame || slack < gFrameSlack) {
            gFrameSlack = slack;
            gUseLeftHand.store(a_useLeftHand, std::memory_order_relaxed);
            gAwayX.store(a_awayStickX, std::memory_order_relaxed);
            gAwayY.store(a_awayStickY, std::memory_order_relaxed);
            gSlack.store(slack, std::memory_order_relaxed);
            gActive.store(true, std::memory_order_relaxed);
        }
        gPublishedThisFrame = true;
    }

    void EndFrame() {
        if (!gInstalled) {
            return;
        }
        if (!gPublishedThisFrame) {
            gActive.store(false, std::memory_order_relaxed);
        }
        gPublishedThisFrame = false;
        gFrameSlack = 1.0F;
    }

    void Clear() {
        if (!gInstalled) {
            return;
        }
        gActive.store(false, std::memory_order_relaxed);
        gPublishedThisFrame = false;
        gFrameSlack = 1.0F;
    }
}  // namespace LeashFramework::VR::MovementClamp
