#include "Stations.h"

// =============================================================================
//  Editing guide
//
//  Each step names its fields, so a table reads as choreography:
//
//      .act      what each motor does this step: POSITION, VELOCITY, STOP,
//                or NONE (leave it alone - it follows its idle policy)
//      .deg      POSITION: absolute output-shaft DEGREES (clamped to the
//                motor's travelmin..travelmax)
//                VELOCITY: deg/s
//      .speed    POSITION only: traverse rate in deg/s at 100 % intensity.
//                0 = use that motor's configured traversevel
//      .servoSet/.servoDeg   servos 3/4, absolute degrees
//      .durationMs  how long this step lasts:
//                     0             = until the motors arrive
//                     n             = hold for n milliseconds
//                     ANIM_FOREVER  = never advance (continuous motion)
//
//  Angles are what a figure actually does; the installer's travel limits act
//  as the safety clamp. Show intensity scales speeds, never targets.
// =============================================================================

// =============================================================================
//  Station 3 - Generator
//  A stationary-bike prop: both wheels turn continuously at show speed.
//  Velocity only, so this works with encoder = none as well.
// =============================================================================
static const AnimStep kGeneratorSteps[] = {
    {   .act      = {AnimAct::VELOCITY, AnimAct::VELOCITY},
        .deg      = {60.0f, 60.0f},          // deg/s at 100 % intensity
        .speed    = {0.0f, 0.0f},
        .servoSet = {false, false},
        .servoDeg = {0.0f, 0.0f},
        .durationMs = ANIM_FOREVER },
};

// =============================================================================
//  Station 6 - Robot
//  Head (M1) and arms (M2) sweep 0 -> 180 deg together, pausing at each end.
//  Servos mirror the swing around centre.
// =============================================================================
static const AnimStep kRobotSteps[] = {
    {   .act      = {AnimAct::POSITION, AnimAct::POSITION},
        .deg      = {180.0f, 180.0f},        // sweep out to 180 deg
        .speed    = {45.0f, 45.0f},          // deg/s at 100 % intensity
        .servoSet = {true, true},
        .servoDeg = {135.0f, 135.0f},
        .durationMs = 0 },                   // until both arrive

    {   .act      = {AnimAct::STOP, AnimAct::STOP},
        .deg      = {0.0f, 0.0f},
        .speed    = {0.0f, 0.0f},
        .servoSet = {false, false},
        .servoDeg = {0.0f, 0.0f},
        .durationMs = 1000 },                // hold 1 s

    {   .act      = {AnimAct::POSITION, AnimAct::POSITION},
        .deg      = {0.0f, 0.0f},            // sweep home to 0 deg
        .speed    = {45.0f, 45.0f},
        .servoSet = {true, true},
        .servoDeg = {45.0f, 45.0f},
        .durationMs = 0 },

    {   .act      = {AnimAct::STOP, AnimAct::STOP},
        .deg      = {0.0f, 0.0f},
        .speed    = {0.0f, 0.0f},
        .servoSet = {false, false},
        .servoDeg = {0.0f, 0.0f},
        .durationMs = 1000 },
};

// =============================================================================
//  Station 7 - Meter
//  A large analogue gauge: the needle (M1) sweeps up, holds, and falls back.
//  M2 is unused and follows its idle policy.
// =============================================================================
static const AnimStep kMeterSteps[] = {
    {   .act      = {AnimAct::POSITION, AnimAct::NONE},
        .deg      = {180.0f, 0.0f},          // needle to full scale
        .speed    = {90.0f, 0.0f},           // fast deflection
        .servoSet = {false, false},
        .servoDeg = {0.0f, 0.0f},
        .durationMs = 0 },

    {   .act      = {AnimAct::STOP, AnimAct::NONE},
        .deg      = {0.0f, 0.0f},
        .speed    = {0.0f, 0.0f},
        .servoSet = {false, false},
        .servoDeg = {0.0f, 0.0f},
        .durationMs = 2000 },                // hold at full scale

    {   .act      = {AnimAct::POSITION, AnimAct::NONE},
        .deg      = {0.0f, 0.0f},            // fall back to zero
        .speed    = {45.0f, 0.0f},           // slower return
        .servoSet = {false, false},
        .servoDeg = {0.0f, 0.0f},
        .durationMs = 0 },

    {   .act      = {AnimAct::STOP, AnimAct::NONE},
        .deg      = {0.0f, 0.0f},
        .speed    = {0.0f, 0.0f},
        .servoSet = {false, false},
        .servoDeg = {0.0f, 0.0f},
        .durationMs = 1500 },
};

// =============================================================================
//  Registry - add a station by adding a row here.
// =============================================================================
static const StationProgram kPrograms[] = {
    {3, "Generator", 100, kGeneratorSteps, (uint8_t)(sizeof(kGeneratorSteps) / sizeof(AnimStep))},
    {6, "Robot",     100, kRobotSteps,     (uint8_t)(sizeof(kRobotSteps)     / sizeof(AnimStep))},
    {7, "Meter",     100, kMeterSteps,     (uint8_t)(sizeof(kMeterSteps)     / sizeof(AnimStep))},
};

const StationProgram* stations_find(uint8_t stationId) {
    for (const StationProgram& p : kPrograms) {
        if (p.stationId == stationId) return &p;
    }
    return nullptr;
}

uint8_t stations_count() {
    return (uint8_t)(sizeof(kPrograms) / sizeof(kPrograms[0]));
}

const StationProgram* stations_at(uint8_t index) {
    return (index < stations_count()) ? &kPrograms[index] : nullptr;
}
