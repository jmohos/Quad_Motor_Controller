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
//  stretching the pauses. A motor marked fixedSpeed opts out of the scaling.
//
//  The one exception is GAUGE: there intensity is the VALUE being shown, not
//  a speed. A gauge motor points to deg[] x intensity/100 (0-100 %, clamped),
//  moving at its unscaled .speed, so the master's value sets the needle.
// =============================================================================
#include <Arduino.h>
#include "../board/Board.h"

enum class AnimAct : uint8_t {
    NONE = 0,    // leave this motor alone (idle policy applies)
    POSITION,    // move to an absolute angle
    VELOCITY,    // spin at deg/s
    STOP,        // actively hold zero speed
    DUTY,        // open-loop drive at deg[] percent, -100..+100 - needs no
                 // encoder, e.g. an actuator that stops on its own limits
    GAUGE,       // point to deg[] (full scale) x show intensity 0-100 %,
                 // plus the optional wobble - a needle reading the master's
                 // value. Needs an encoder; never waited on, so use it in an
                 // ANIM_FOREVER (or timed) step
};

// Servos (motors 3/4) are position-only by nature and hold whatever they
// were last told, so they need just two cases.
enum class ServoAct : uint8_t {
    NONE = 0,    // leave the servo where it is (it holds its last angle)
    MOVE,        // slew to an absolute angle
};

struct AnimStep {
    // Optional short name, shown by the 'anim' console command, the step
    // trace and the Home screen, so a debug session reads as choreography.
    // Keep it under ~14 characters to fit the screen.
    const char* label;

    // High-power motors 1/2
    AnimAct  act[Board::NUM_MOTORS];
    float    deg[Board::NUM_MOTORS];        // POSITION: absolute degrees
                                            // VELOCITY: deg/s
                                            // DUTY: percent, -100..+100
                                            // GAUGE: degrees at 100 %
    float    speed[Board::NUM_MOTORS];      // POSITION traverse deg/s @100%;
                                            // GAUGE: needle deg/s (unscaled);
                                            // 0 = use the motor's traversevel

    // Servos 3/4 - same shape, so a step reads uniformly across all four
    ServoAct servoAct[Board::NUM_SERVOS];
    float    servoDeg[Board::NUM_SERVOS];   // absolute degrees
    float    servoSpeed[Board::NUM_SERVOS]; // deg/s @100%; 0 = configured slew

    uint32_t durationMs;                    // 0 = advance when ALL commanded
                                            // channels have arrived, servos
                                            // included

    // ---- optional: omit from a step to get the usual behaviour ----------

    // true = this motor's speed ignores show intensity (runs at .speed as
    // written), for a channel whose pace is fixed by the mechanism rather
    // than the show.
    bool     fixedSpeed[Board::NUM_MOTORS];

    // Pass-point trigger, for an arrival step (durationMs = 0). When
    // passMotor is 1 or 2, the step advances as soon as that motor passes
    // passDeg on its way to its target, instead of waiting for every
    // channel to arrive. The next step can keep it heading to the same
    // target, so it never stops - this is how one axis's progress cues
    // another mid-move. 0 = no trigger.
    uint8_t  passMotor;
    float    passDeg;

    // GAUGE only: live wobble, so the needle reads like a live measurement.
    // About every wobbleMs (jittered +-30 %) the needle eases to a fresh
    // random offset within +-wobbleDeg of the reading and rests there. Near
    // a stop the window is cut at the stop, never past it, so the needle
    // keeps moving even at 0 % / 100 % (100 %: full scale down to
    // full - wobbleDeg). 0 = steady needle.
    float    wobbleDeg[Board::NUM_MOTORS];
    uint32_t wobbleMs;

    // GAUGE only: the shortest time any needle move takes. Every change of
    // reading is one planned S-curve move (eased start and landing, a
    // definite finish); longer moves are paced by .speed and the motor's
    // accel. Longer = lazier, heavier-looking needle.
    uint32_t smoothMs;

    // Event the animation controller is told about when this step begins
    // (ANIMCOM_EVENT_*, AnimComProtocol.h), e.g. to start or stop a sound. 0 = none.
    // A program that stops part-way reports ANIMCOM_EVENT_HALTED by itself.
    uint8_t  reportEvent;

    // GAUGE only: the value that puts the needle at the bottom of the scale.
    // gaugeFromPct..100 % spans the whole scale (0..deg[]); anything lower
    // reads as the bottom. 0 = the plain 0..100 % scale.
    uint8_t  gaugeFromPct;
};

// Sentinel for a step that never advances on its own (continuous motion).
static constexpr uint32_t ANIM_FOREVER = 0xFFFFFFFFu;

// One beat of an offline intensity cycle: play at `intensity` for `ms`.
struct OfflineBeat {
    uint8_t  intensity;                     // percent, 0-200
    uint32_t ms;                            // how long this beat lasts
};

// A stand-alone station run from its own knob instead of the master: the
// knob click toggles run/stop and turning it sets the speed. The program's
// VELOCITY steps are written at maxRpm (deg/s = 6 x rpm); the knob speed
// plays them at rpm/maxRpm, i.e. as the show intensity. Speed changes and
// stops ramp at the motor's accel; m.idle hold makes the stop a gentle
// ramp down rather than a coast.
struct LocalSpeed {
    float minRpm, maxRpm, defaultRpm;
    float stepRpm;                          // per knob detent
};

struct StationProgram {
    uint8_t         stationId;
    const char*     name;
    uint8_t         defaultIntensity;       // used in OFFLINE_LOCAL_OP
    const AnimStep* steps;
    uint8_t         stepCount;

    // Optional: with the master silent (OFFLINE_LOCAL_OP + autorun), cycle
    // the show intensity through these beats, looping, instead of holding
    // defaultIntensity. For a GAUGE this is the demo the needle plays when
    // no controller is talking. The cycle restarts at its first beat each
    // time the link drops. nullptr = use defaultIntensity.
    const OfflineBeat* offline;
    uint8_t            offlineCount;

    // Optional: run from the local knob, ignoring the master entirely, with
    // a single dedicated screen (see LocalSpeed). Boots running when autorun
    // is on, stopped when off. nullptr = a normal show station.
    const LocalSpeed*  local;

    // Optional: the step the program loops back to after its last step.
    // Steps before it run once each time the show starts (power-up, show
    // restart, recovery from a fault) - e.g. homing an actuator that has no
    // encoder. 0 = loop the whole program.
    uint8_t            loopStep;

    // Optional: the slowest the master can make this station run. The
    // master's 0..100 % is spread over minIntensity..100 % (above 100 % it
    // passes through), so a show turned right down still moves the figure
    // briskly enough not to stall. Only the master's value is remapped: a
    // bench 'sim anim run' and local play are taken as given. 0 = no floor.
    // Not for a GAUGE station, where the intensity is the reading.
    uint8_t            minIntensity;

    // Optional: restart the station when this many program loops in a row
    // each had a step end on its arrival timeout - the show is running but a
    // figure is not getting where it is sent (a slipping belt, a light that
    // never reaches its end, a servo that cannot land). The fault restarts
    // and re-homes it. Only for a program whose steps never time out in a
    // healthy show. 0 = off.
    uint8_t            stallLoops;
};

// Returns nullptr when this station ID has no program defined.
const StationProgram* stations_find(uint8_t stationId);

// Human-readable list for the console.
uint8_t stations_count();
const StationProgram* stations_at(uint8_t index);
