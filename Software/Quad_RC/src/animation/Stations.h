#pragma once
// =============================================================================
//  Stations.h - per-station animation programs, expressed as DATA
//
//  A program is a looping list of steps. Adding a station is a table entry,
//  never a new code branch (architecture plan, animation/).
//
//  Two conventions make a program portable across mechanisms:
//
//   * POSITION values are a FRACTION of the motor's configured travel
//     (0.0 = travelMinDeg, 1.0 = travelMaxDeg). The same robot program then
//     works whether the figure turns 90 deg or 340 deg - the installer sets
//     the travel limits, the program describes the choreography.
//   * VELOCITY values are absolute deg/s on the output shaft.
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
    POSITION,    // move to a fraction of travel
    VELOCITY,    // spin at deg/s
    STOP,        // actively hold zero speed
};

struct AnimStep {
    AnimAct  act[Board::NUM_MOTORS];
    float    val[Board::NUM_MOTORS];        // travel fraction, or deg/s
    float    speed[Board::NUM_MOTORS];      // POSITION traverse deg/s @100%;
                                            // 0 = use the motor's traversevel
    bool     servoSet[Board::NUM_SERVOS];
    float    servoDeg[Board::NUM_SERVOS];   // absolute degrees
    uint32_t durationMs;                    // 0 = advance when motors arrive
};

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
