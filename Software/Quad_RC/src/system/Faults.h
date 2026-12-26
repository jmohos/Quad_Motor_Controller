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
    FAULT_SHOW_STALLED    = 15,  // should be performing but is not getting anywhere
    FAULT_COUNT
};

class Faults {
public:
    // Faults come in two kinds, and acknowledge() must treat them differently:
    //
    //   CONDITION faults describe a state that is either present or not right
    //   now - comms down, a status error, an encoder offline. Whoever detects
    //   them also clears them when they go away, so a stale one cannot block
    //   recovery, and acknowledging while one is still present must fail.
    //
    //   EVENT faults record something that HAPPENED - a homing abort, an
    //   endstop struck during normal motion, a motor that ran away. There is
    //   nothing to "go away", so nothing would ever clear them; without this
    //   distinction the first such fault locks the machine out permanently
    //   (fault ack refuses forever). Acknowledging clears them, and if the
    //   underlying problem persists the next attempt simply raises them again.
    static constexpr uint32_t kEventMask =
        (1u << FAULT_HOME_TIMEOUT_M1) | (1u << FAULT_HOME_TIMEOUT_M2) |
        (1u << FAULT_HOME_DIST_M1)    | (1u << FAULT_HOME_DIST_M2)    |
        (1u << FAULT_ENDSTOP_HIT_M1)  | (1u << FAULT_ENDSTOP_HIT_M2)  |
        (1u << FAULT_POS_RUNAWAY)     | (1u << FAULT_SHOW_STALLED);

    static constexpr uint32_t kCriticalMask =
        (1u << FAULT_RC_COMM)   | (1u << FAULT_RC_STATUS)      |
        (1u << FAULT_RC_ESTOP)  |
        (1u << FAULT_AS5600_M1) | (1u << FAULT_AS5600_M2)      |
        (1u << FAULT_HOME_TIMEOUT_M1) | (1u << FAULT_HOME_TIMEOUT_M2) |
        (1u << FAULT_HOME_DIST_M1)    | (1u << FAULT_HOME_DIST_M2)    |
        (1u << FAULT_ENDSTOP_HIT_M1)  | (1u << FAULT_ENDSTOP_HIT_M2)  |
        (1u << FAULT_POS_RUNAWAY)     | (1u << FAULT_SHOW_STALLED);

    static void raise(FaultBit b)      { _active |= mask(b); _latched |= mask(b); }
    static void clear(FaultBit b)      { _active &= ~mask(b); }  // latched copy stays
    static bool isActive(FaultBit b)   { return _active & mask(b); }
    static uint32_t active()           { return _active; }
    static uint32_t latched()          { return _latched; }
    static bool anyCritical()          { return _active & kCriticalMask; }

    // True when acknowledge() would succeed: only condition faults can block
    // it, since events are cleared by the acknowledgement itself.
    static bool canAcknowledge() {
        return !((_active & ~kEventMask) & kCriticalMask);
    }

    // Operator acknowledge from the FAULT screen. Event faults are cleared by
    // the acknowledgement itself; condition faults must have gone away on
    // their own, otherwise the acknowledgement is refused. Latched history
    // resets on success.
    static bool acknowledge() {
        _active &= ~kEventMask;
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
