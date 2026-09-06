#pragma once
// =============================================================================
//  Stations.h - per-station animation programs, expressed as DATA
//
//  A program is a looping list of steps. Adding a station is a table entry,
//  never a new code branch (architecture plan, animation/).
//
//  Units are what they say they are - everything is on the OUTPUT SHAFT:
//
//   * POSITION steps give an absolute angle in DEGREES. It is clamped to the
//     motor's travelMinDeg..travelMaxDeg for safety, so a program can never
//     drive a figure past its configured limits.
//   * VELOCITY steps give deg/s.
//   * speed[] is the traverse rate in deg/s for a POSITION move; 0 means
//     use that motor's configured traversevel.
//   * Servos work the same way: an absolute angle clamped to their min/max,
//     with a per-step slew rate (0 = their configured slew). A step that
//     waits for arrival waits for the servos too, so all four channels stay
//     on the same beat.
//
//  Show intensity (0-200 %, from the animation controller) scales SPEED only:
//  targets are always reached, the figure just moves slower or faster. Dwell
//  durations are deliberately unscaled so a show can slow the motion without
//  stretching the pauses.
// =============================================================================
#include <Arduino.h>
#include "../board/Board.h"

enum class AnimAct : uint8_t {
    NONE = 0,    // leave this motor alone (idle policy applies)
    POSITION,    // move to an absolute angle
    VELOCITY,    // spin at deg/s
    STOP,        // actively hold zero speed
};

// Servos (motors 3/4) are position-only by nature and hold whatever they
// were last told, so they need just two cases.
enum class ServoAct : uint8_t {
    NONE = 0,    // leave the servo where it is (it holds its last angle)
    MOVE,        // slew to an absolute angle
};

struct AnimStep {
    // High-power motors 1/2
    AnimAct  act[Board::NUM_MOTORS];
    float    deg[Board::NUM_MOTORS];        // POSITION: absolute degrees
                                            // VELOCITY: deg/s
    float    speed[Board::NUM_MOTORS];      // POSITION traverse deg/s @100%;
                                            // 0 = use the motor's traversevel

    // Servos 3/4 - same shape, so a step reads uniformly across all four
    ServoAct servoAct[Board::NUM_SERVOS];
    float    servoDeg[Board::NUM_SERVOS];   // absolute degrees
    float    servoSpeed[Board::NUM_SERVOS]; // deg/s @100%; 0 = configured slew

    uint32_t durationMs;                    // 0 = advance when ALL commanded
                                            // channels have arrived, servos
                                            // included
};

// Sentinel for a step that never advances on its own (continuous motion).
static constexpr uint32_t ANIM_FOREVER = 0xFFFFFFFFu;

struct StationProgram {
    uint8_t         stationId;
    const char*     name;
    uint8_t         defaultIntensity;       // used in OFFLINE_LOCAL_OP
    const AnimStep* steps;
    uint8_t         stepCount;
};

// Returns nullptr when this station ID has no program defined.
const StationProgram* stations_find(uint8_t stationId);

// Human-readable list for the console.
uint8_t stations_count();
const StationProgram* stations_at(uint8_t index);
