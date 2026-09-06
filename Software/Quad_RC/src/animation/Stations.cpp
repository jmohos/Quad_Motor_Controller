#include "Stations.h"

// =============================================================================
//  Editing guide
//
//  Each step names its fields, so a table reads as choreography. All four
//  channels appear in every step, and each array is indexed by channel:
//  [0] and [1] are motors 1/2, servo arrays are servos 3/4.
//
//      .act        motor 1/2: POSITION, VELOCITY, STOP, or NONE (leave it
//                  alone - it follows its idle policy and goes limp)
//      .deg        POSITION: absolute output-shaft DEGREES (clamped to the
//                  motor's travelmin..travelmax)
//                  VELOCITY: deg/s
//      .speed      POSITION only: traverse rate in deg/s at 100 % intensity.
//                  0 = use that motor's configured traversevel
//      .servoAct   servo 3/4: MOVE, or NONE to leave it holding its angle
//      .servoDeg   absolute degrees, clamped to that servo's min/max
//      .servoSpeed slew rate in deg/s at 100 % intensity; 0 = configured slew
//      .durationMs how long this step lasts:
//                     0             = until every commanded channel arrives,
//                                     servos included
//                     n             = hold for n milliseconds
//                     ANIM_FOREVER  = never advance (continuous motion)
//
//  Channels are independent WITHIN a step and synchronised BY the step: the
//  program does not move to the next beat until this one's end condition is
//  met, so writing different targets per channel gives counter-motion that
//  still lands together.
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
    {   .act        = {AnimAct::VELOCITY, AnimAct::VELOCITY},
        .deg        = {180.0f, 180.0f},        // deg/s at 100 % intensity
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = ANIM_FOREVER },
};

// =============================================================================
//  Station 6 - Robot
//  Head (M1) and arms (M2) counter-rotate: one sweeps out while the other
//  returns, and each servo follows its own motor. Every channel is
//  independent within a beat, and the beat waits for all four.
// =============================================================================
static const AnimStep kRobotSteps[] = {
    // Beat 1: arms out, head home; servos follow their own motor.
    {   .act        = {AnimAct::POSITION, AnimAct::POSITION},
        .deg        = {0.0f,   120.0f},      // head home, arms out
        .speed      = {45.0f,  45.0f},       // deg/s at 100 % intensity
        .servoAct   = {ServoAct::MOVE, ServoAct::MOVE},
        .servoDeg   = {45.0f,  135.0f},      // servo 3 with head, 4 with arms
        .servoSpeed = {60.0f,  60.0f},       // deg/s at 100 % intensity
        .durationMs = 0 },                   // until all four arrive

    {   .act        = {AnimAct::STOP, AnimAct::STOP},
        .deg        = {0.0f, 0.0f},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},   // hold where they are
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = 1000 },                // hold 1 s

    // Beat 3: the mirror image.
    {   .act        = {AnimAct::POSITION, AnimAct::POSITION},
        .deg        = {120.0f, 0.0f},        // head out, arms home
        .speed      = {45.0f,  45.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::MOVE},
        .servoDeg   = {135.0f, 45.0f},
        .servoSpeed = {60.0f,  60.0f},
        .durationMs = 0 },

    {   .act        = {AnimAct::STOP, AnimAct::STOP},
        .deg        = {0.0f, 0.0f},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = 1000 },
};

// =============================================================================
//  Station 7 - Meter
//  A large analogue gauge: the needle (M1) sweeps up, holds, and falls back.
//  M2 is unused and follows its idle policy.
// =============================================================================
static const AnimStep kMeterSteps[] = {
    {   .act        = {AnimAct::POSITION, AnimAct::NONE},
        .deg        = {180.0f, 0.0f},        // needle to full scale
        .speed      = {90.0f, 0.0f},         // fast deflection
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = 0 },

    {   .act        = {AnimAct::STOP, AnimAct::NONE},
        .deg        = {0.0f, 0.0f},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = 2000 },                // hold at full scale

    {   .act        = {AnimAct::POSITION, AnimAct::NONE},
        .deg        = {0.0f, 0.0f},          // fall back to zero
        .speed      = {45.0f, 0.0f},         // slower return
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = 0 },

    {   .act        = {AnimAct::STOP, AnimAct::NONE},
        .deg        = {0.0f, 0.0f},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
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
