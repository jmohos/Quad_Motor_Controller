#include "Faults.h"

volatile uint32_t Faults::_active  = 0;
volatile uint32_t Faults::_latched = 0;

const char* Faults::name(FaultBit b) {
    static const char* kNames[FAULT_COUNT] = {
        "NVM DEFAULTS",     // FAULT_NVM_INVALID
        "RCLAW COMM",       // FAULT_RC_COMM
        "RCLAW STATUS",     // FAULT_RC_STATUS
        "RCLAW ESTOP",      // FAULT_RC_ESTOP
        "ENCODER M1",       // FAULT_AS5600_M1
        "ENCODER M2",       // FAULT_AS5600_M2
        "HOME TIME M1",     // FAULT_HOME_TIMEOUT_M1
        "HOME TIME M2",     // FAULT_HOME_TIMEOUT_M2
        "HOME DIST M1",     // FAULT_HOME_DIST_M1
        "HOME DIST M2",     // FAULT_HOME_DIST_M2
        "ENDSTOP M1",       // FAULT_ENDSTOP_HIT_M1
        "ENDSTOP M2",       // FAULT_ENDSTOP_HIT_M2
        "MOTOR RUNAWAY",    // FAULT_POS_RUNAWAY - not following its command
        "ANIMCOM ERRS",     // FAULT_ANIMCOM_ERRORS
        "LOOP OVERRUN",     // FAULT_LOOP_OVERRUN
        "SHOW STALLED",     // FAULT_SHOW_STALLED - stuck short of the show
    };
    return (b < FAULT_COUNT) ? kNames[b] : "?";
}
