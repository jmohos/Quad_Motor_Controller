#pragma once
// =============================================================================
//  Faults.h - central fault register (see docs/software_architecture_plan.md 3.2)
//
//  Any module that detects a problem raises a bit here; nobody else decides
//  severity or reaction. StateMachine watches anyCritical() and enters FAULT.
//  Bits latch until acknowledged in FAULT state (or reboot).
// =============================================================================
#include <Arduino.h>

enum FaultBit : uint8_t {
    FAULT_NVM_INVALID     = 0,   // warn: settings restored to defaults
    FAULT_RC_COMM         = 1,   // Roboclaw packet serial lost
    FAULT_RC_STATUS       = 2,   // Roboclaw over-current / temp / driver / battery
    FAULT_RC_ESTOP        = 3,   // Roboclaw reports its own E-stop active
    FAULT_AS5600_M1       = 4,   // encoder offline or magnet fault
    FAULT_AS5600_M2       = 5,
    FAULT_HOME_TIMEOUT_M1 = 6,
    FAULT_HOME_TIMEOUT_M2 = 7,
    FAULT_HOME_DIST_M1    = 8,
    FAULT_HOME_DIST_M2    = 9,
    FAULT_ENDSTOP_HIT_M1  = 10,  // endstop during normal motion
    FAULT_ENDSTOP_HIT_M2  = 11,
    FAULT_POS_RUNAWAY     = 12,  // commanded vs measured diverging
    FAULT_ANIMCOM_ERRORS  = 13,  // warn: CRC/framing error burst
    FAULT_LOOP_OVERRUN    = 14,  // warn: control loop missed its period
    FAULT_COUNT
};

class Faults {
public:
    static constexpr uint32_t kCriticalMask =
        (1u << FAULT_RC_COMM)   | (1u << FAULT_RC_STATUS)      |
        (1u << FAULT_RC_ESTOP)  |
        (1u << FAULT_AS5600_M1) | (1u << FAULT_AS5600_M2)      |
        (1u << FAULT_HOME_TIMEOUT_M1) | (1u << FAULT_HOME_TIMEOUT_M2) |
        (1u << FAULT_HOME_DIST_M1)    | (1u << FAULT_HOME_DIST_M2)    |
        (1u << FAULT_ENDSTOP_HIT_M1)  | (1u << FAULT_ENDSTOP_HIT_M2)  |
        (1u << FAULT_POS_RUNAWAY);

    static void raise(FaultBit b)      { _active |= mask(b); _latched |= mask(b); }
    static void clear(FaultBit b)      { _active &= ~mask(b); }  // latched copy stays
    static bool isActive(FaultBit b)   { return _active & mask(b); }
    static uint32_t active()           { return _active; }
    static uint32_t latched()          { return _latched; }
    static bool anyCritical()          { return _active & kCriticalMask; }

    // Operator acknowledge from the FAULT screen: succeeds (returns true) only
    // if every critical cause has cleared; latched history resets with it.
    static bool acknowledge() {
        if (_active & kCriticalMask) return false;
        _latched = _active;
        return true;
    }

    static const char* name(FaultBit b);   // UI strings - never show hex codes

private:
    // Named mask() because the Arduino core claims bit() as a macro.
    static constexpr uint32_t mask(FaultBit b) { return 1u << b; }
    static volatile uint32_t _active;    // raised now (core 1 writes, core 0 reads)
    static volatile uint32_t _latched;   // everything seen since last acknowledge
};
