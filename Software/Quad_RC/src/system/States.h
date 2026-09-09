#pragma once
// =============================================================================
//  States.h — top-level system states (see docs/software_architecture_plan.md §3.3)
// =============================================================================
#include <Arduino.h>

enum class SysState : uint8_t {
    BOOT = 0,           // NVM restore, driver bring-up, fault collection
    HOME,               // homing motors configured with homeOnStart
    ONLINE_REMOTE_OP,   // AnimCom master online, remote run/stop/intensity
    OFFLINE_LOCAL_OP,   // master silent -> run station animation at default
    MANUAL_LOCAL_OP,    // operator jogging channels from the local UI
    FAULT,              // critical fault latched: all motion stopped, E-stop LOW
    COUNT
};

// Short display names, indexed by SysState — sized for the UI state banner.
inline const char* sysStateName(SysState s) {
    static const char* kNames[] = {
        "BOOT", "HOMING", "REMOTE", "LOCAL", "MANUAL", "FAULT",
    };
    return (s < SysState::COUNT) ? kNames[static_cast<uint8_t>(s)] : "?";
}
