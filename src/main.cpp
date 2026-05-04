#include <algorithm>
#include <format>
#include <string>
#include "XPLMPlugin.h"
#include "XPLMUtilities.h"
#include "XPLMDataAccess.h"
#include "XPLMProcessing.h"
#include "PID.h"
#include "RateLimiter.h"

XPLMDataRef dr_elevation = nullptr;
XPLMDataRef dr_theta = nullptr;
XPLMDataRef dr_vs = nullptr;
XPLMDataRef dr_yoke_roll = nullptr;
XPLMDataRef dr_yoke_pitch = nullptr;
XPLMDataRef dr_override_joystick_roll = nullptr;
XPLMDataRef dr_override_joystick_pitch = nullptr;
XPLMDataRef dr_trim = nullptr;
XPLMDataRef dr_elevator = nullptr;

XPLMDataRef pRef = nullptr;
XPLMDataRef iRef = nullptr;
XPLMDataRef dRef = nullptr;
XPLMCommandRef ap_toggle = nullptr;

bool gApEngaged = false;

XPLMFlightLoopID gFlightLoop = nullptr;

#if IBM
#include <windows.h>

BOOL APIENTRY DllMain(HMODULE hModule, DWORD reason, LPVOID lpReserved) {
    switch (reason) {
        case DLL_PROCESS_ATTACH:
        case DLL_THREAD_ATTACH:
        case DLL_THREAD_DETACH:
        case DLL_PROCESS_DETACH:
            break;
    }

    return TRUE;
}
#endif
//PID pitchPid{0.03f, 0.f, 0.004f, -1.f, 1.f};
//PID pitchPid{0.1f, 0.f, 0.015f, -1.f, 1.f};

PID vsPid{0.01f, 0.0075f, 0.00006f, -10.0f, 10.0f};
PID pitchPid{0.15f, 0.f, 0.005f, -1.f, 1.f};
RateLimiter vsLimiter{150.f};

int targetVs = 500;
float target_pitch = 0.3;

float apLoop(float elapsedTime, float, int, void *) {
    constexpr float INTERVAL_S = 0.05f;

    const auto currentVs = XPLMGetDataf(dr_vs);
    const auto limitedVs = vsLimiter.update(targetVs, elapsedTime);
    const auto targetPitch = vsPid.update(limitedVs, currentVs, elapsedTime);

    const auto currentPitch = XPLMGetDataf(dr_theta);
    const auto pitchOutput = pitchPid.update(targetPitch, currentPitch, elapsedTime);

    XPLMSetDataf(dr_elevator, pitchOutput);

    return INTERVAL_S;
}

PLUGIN_API int XPluginStart(char *name, char *signature, char *description) {
    const std::string pluginName("Plugin Example");
    const std::string pluginSignature("com.colinm.plugin_example");
    const std::string pluginDescription("An example plugin for X-Plane 12 with CMake");

    std::strcpy(name, pluginName.c_str());
    std::strcpy(signature, pluginSignature.c_str());
    std::strcpy(description, pluginDescription.c_str());

    dr_elevation = XPLMFindDataRef("sim/flightmodel/position/elevation");
    dr_theta = XPLMFindDataRef("sim/flightmodel/position/theta");
    dr_vs = XPLMFindDataRef("sim/flightmodel/position/vh_ind_fpm");
    dr_yoke_roll = XPLMFindDataRef("sim/joystick/yoke_roll_ratio");
    dr_yoke_pitch = XPLMFindDataRef("sim/joystick/yoke_pitch_ratio");
    dr_trim = XPLMFindDataRef("sim/cockpit2/controls/elevator_trim");
    dr_elevator = XPLMFindDataRef("sim/cockpit2/controls/elevator_trim");

    dr_override_joystick_roll = XPLMFindDataRef("sim/operation/override/override_joystick_roll");
    dr_override_joystick_pitch = XPLMFindDataRef("sim/operation/override/override_joystick_pitch");

    XPLMRegisterDataAccessor("myname/data/pitch_p_factor", xplmType_Float, 1,
                             nullptr, nullptr,
                             [](void *) { return pitchPid.getProportional(); },
                             [](void *, float value) { pitchPid.setProportional(value); },
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr);

    XPLMRegisterDataAccessor("myname/data/pitch_i_factor", xplmType_Float, 1,
                             nullptr, nullptr,
                             [](void *) { return pitchPid.getIntegral(); },
                             [](void *, float value) { pitchPid.setIntegral(value); },
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr);

    XPLMRegisterDataAccessor("myname/data/pitch_d_factor", xplmType_Float, 1,
                             nullptr, nullptr,
                             [](void *) { return pitchPid.getDerivative(); },
                             [](void *, float value) { pitchPid.setDerivative(value); },
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr);

    XPLMRegisterDataAccessor("myname/data/vs_p_factor", xplmType_Float, 1,
                             nullptr, nullptr,
                             [](void *) { return vsPid.getProportional(); },
                             [](void *, float value) { vsPid.setProportional(value); },
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr);

    XPLMRegisterDataAccessor("myname/data/vs_i_factor", xplmType_Float, 1,
                             nullptr, nullptr,
                             [](void *) { return vsPid.getIntegral(); },
                             [](void *, float value) { vsPid.setIntegral(value); },
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr);

    XPLMRegisterDataAccessor("myname/data/vs_d_factor", xplmType_Float, 1,
                             nullptr, nullptr,
                             [](void *) { return vsPid.getDerivative(); },
                             [](void *, float value) { vsPid.setDerivative(value); },
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr);

    XPLMRegisterDataAccessor("myname/data/vspeed", xplmType_Int, 1,
                             [](void *) { return targetVs; },
                             [](void *, int value) { targetVs = value; },
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr);

    XPLMRegisterDataAccessor("myname/data/target_pitch", xplmType_Float, 1,
                             nullptr, nullptr,
                             [](void *) { return target_pitch; },
                             [](void *, float value) { target_pitch = value; },
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr,
                             nullptr, nullptr);


    ap_toggle = XPLMCreateCommand("myname/command/ap_toggle", "Toggle simple autopilot system");
    auto ap_reset = XPLMCreateCommand("myname/command/ap_reset", "Reset simple autopilot system");

    XPLMRegisterCommandHandler(ap_reset, [](XPLMCommandRef, XPLMCommandPhase phase, void *) {
        if (phase != xplm_CommandBegin) return 1;
        vsPid.reset();
        pitchPid.reset();
        vsLimiter.reset();
        return 0;
    }, -1, nullptr);

    XPLMRegisterCommandHandler(ap_toggle, [](XPLMCommandRef inCommandRef, XPLMCommandPhase phase, void *) {
        if (phase != xplm_CommandBegin) return 1;

        if (!gApEngaged) {
            vsPid.reset();
            pitchPid.reset();

            XPLMSetDataf(dr_override_joystick_roll, 1);
            XPLMSetDataf(dr_override_joystick_pitch, 1);

            gApEngaged = true;
            XPLMScheduleFlightLoop(gFlightLoop, -1.0f, 1);
        } else {
            XPLMSetDataf(dr_override_joystick_roll, 0);
            gApEngaged = false;
            XPLMScheduleFlightLoop(gFlightLoop, 0.0f, 0);
        }

        return 1;
    }, -1, nullptr);

    XPLMCreateFlightLoop_t fl{};
    fl.structSize = sizeof(fl);
    fl.phase = xplm_FlightLoop_Phase_AfterFlightModel;
    fl.callbackFunc = apLoop;

    gFlightLoop = XPLMCreateFlightLoop(&fl);

    return 1;
}

PLUGIN_API void XPluginStop() {
}

PLUGIN_API int XPluginEnable() {
    return 1;
}

PLUGIN_API void XPluginDisable() {
}

PLUGIN_API void XPluginReceiveMessage(XPLMPluginID, const int inMsg, void *inParam) {
    switch (inMsg) {
        case XPLM_MSG_PLANE_LOADED:
        case XPLM_MSG_PLANE_UNLOADED:
        default:
            break;
    }
}
