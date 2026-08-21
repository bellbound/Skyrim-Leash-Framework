#pragma once

// Vendored from SkyrimVRTools (https://github.com/max-su-2019/SkyrimVRTools). Its
// GetControllerState hook is the only supported way to edit VR controller input
// before the game reads it.

#include <windows.h>

#include <spdlog/spdlog.h>

#include "openvr.h"

typedef bool (*GetControllerState_CB)(vr::TrackedDeviceIndex_t unControllerDeviceIndex, const vr::VRControllerState_t* pControllerState, uint32_t unControllerStateSize,
    vr::VRControllerState_t* pOutputControllerState);
typedef vr::EVRCompositorError (*WaitGetPoses_CB)(VR_ARRAY_COUNT(unRenderPoseArrayCount) vr::TrackedDevicePose_t* pRenderPoseArray, uint32_t unRenderPoseArrayCount,
    VR_ARRAY_COUNT(unGamePoseArrayCount) vr::TrackedDevicePose_t* pGamePoseArray, uint32_t unGamePoseArrayCount);

class OpenVRHookManagerAPI {
public:
    virtual bool IsInitialized() = 0;

    virtual void RegisterControllerStateCB(GetControllerState_CB cbfunc) = 0;
    virtual void RegisterGetPosesCB(WaitGetPoses_CB cbfunc) = 0;
    virtual void UnregisterControllerStateCB(GetControllerState_CB cbfunc) = 0;
    virtual void UnregisterGetPosesCB(WaitGetPoses_CB cbfunc) = 0;

    virtual vr::IVRSystem* GetVRSystem() const = 0;
    virtual vr::IVRCompositor* GetVRCompositor() const = 0;
};

inline OpenVRHookManagerAPI* RequestOpenVRHookManagerObject() {
    typedef OpenVRHookManagerAPI* (*GetVRHookMgrFuncPtr_t)();
    HMODULE skyrimVRToolsModule = LoadLibraryA("skyrimvrtools.dll");
    if (skyrimVRToolsModule != nullptr) {
        GetVRHookMgrFuncPtr_t vrHookGetFunc = (GetVRHookMgrFuncPtr_t)GetProcAddress(skyrimVRToolsModule, "GetVRHookManager");
        if (vrHookGetFunc) {
            return vrHookGetFunc();
        }
    }
    return nullptr;
}
