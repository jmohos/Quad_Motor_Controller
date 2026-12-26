#pragma once
// =============================================================================
//  AnimationEngine.h - plays this station's program (core 1)
//
//  Driven by the show state from the animation controller (ONLINE_REMOTE_OP)
//  or by the station's own default intensity when the master is silent
//  (OFFLINE_LOCAL_OP) - the engine itself does not care which, it just gets a
//  state + intensity.
//
//  ANIMCOM_STATE_MANUAL hands per-channel control to the master; the program
//  is paused and resumes from step 0 the next time RUN_AUTO arrives.
// =============================================================================
#include <Arduino.h>
#include "Stations.h"
#include "../motion/MotorChannel.h"
#include "../motion/ServoChannel.h"
#include "../system/AnimBus.h"

// Why a step ended - or, for START/STOPPED, why the program began or halted.
enum class StepEnd : uint8_t {
    NONE = 0,    // still running
    START,       // show began (RUN_AUTO), program entered step 1
    TIMER,       // durationMs elapsed
    ARRIVED,     // every commanded channel reached its target
    PASSED,      // the pass-point motor crossed passDeg
    TIMEOUT,     // arrival deadline hit: something never got there
    STOPPED,     // show left RUN_AUTO mid-step
};
const char* stepEndName(StepEnd e);

// One program transition, kept in a small history for debugging. Recorded on
// core 1 by the engine; it reaches core 0 inside the Snapshot.
struct AnimEvent {
    uint32_t atMs;       // millis() when it happened
    uint32_t heldMs;     // how long the step that ended had run
    uint8_t  fromStep;   // step that ended (0-based); unused for START
    uint8_t  toStep;     // step now running (0-based); unused for STOPPED
    StepEnd  cause;
};
static constexpr uint8_t ANIM_LOG_LEN = 8;   // power of two

class AnimationEngine {
public:
    static constexpr float kArriveTolDeg = 2.0f;   // POSITION arrival band

    static void begin();
    static void reset();                       // restart at step 0

    // One control tick. motorDriven[m] is set true when the engine actually
    // commanded that motor, so the caller can apply the idle policy to the
    // motors the program leaves alone.
    static void update(float dt, uint32_t nowMs,
                       const AnimShowState& show,
                       MotorChannel* const* motors,
                       ServoChannel* servos,
                       bool* motorDriven);

    static bool        hasProgram()   { return _prog != nullptr; }
    static const char* programName()  { return _prog ? _prog->name : "none"; }
    static uint8_t     stepIndex()    { return _step; }
    static uint8_t     stepCount()    { return _prog ? _prog->stepCount : 0; }
    static uint8_t     defaultIntensity();
    // Intensity to play msOffline into a master-silent spell: the program's
    // offline cycle if it has one, else defaultIntensity().
    static uint8_t     offlineIntensity(uint32_t msOffline);

    // GAUGE: where motor m's needle is told to point right now - full scale
    // x intensity (0-100 %) plus the wobble, clamped to travel. Pure, so the
    // console can show the same number the engine commands.
    static float gaugeTargetDeg(const AnimStep& s, uint8_t m, uint8_t intensity,
                                uint32_t nowMs);

    // Program table, for describing a step (const data, safe from any core).
    static const StationProgram* program() { return _prog; }

    // Core 1 only - main.cpp copies these into the Snapshot.
    static bool     stepRunning()    { return _stepEntered; }
    static uint32_t stepStartMs()    { return _stepStartMs; }
    static uint32_t stepDeadlineMs() { return _stepDeadlineMs; }
    static uint32_t eventSeq()       { return _logSeq; }   // events ever logged
    static const AnimEvent& event(uint32_t seq) { return _log[seq % ANIM_LOG_LEN]; }
    // Events for the animation controller (AnimStep::reportEvent).
    static uint32_t reportCount()    { return _reportCount; }   // since power-up
    static uint8_t  reportId()       { return _reportId; }      // the latest
    static uint32_t reportMs()       { return _reportMs; }      // when it began

private:
    static void applyStep(const AnimStep& s, uint8_t intensity, uint32_t nowMs,
                          float dt, MotorChannel* const* motors,
                          ServoChannel* servos, bool* motorDriven);
    static void driveGauge(const AnimStep& s, uint8_t m, uint8_t intensity,
                           uint32_t nowMs, float dt, MotorChannel* ch);
    static uint32_t arrivalTimeoutMs(const AnimStep& s, uint8_t intensity,
                                     MotorChannel* const* motors,
                                     ServoChannel* servos);
    static StepEnd stepComplete(const AnimStep& s, uint32_t nowMs,
                                MotorChannel* const* motors,
                                ServoChannel* servos);
    static void advance(uint32_t nowMs, StepEnd why);
    static void halt(uint32_t nowMs);
    static void logEvent(uint32_t nowMs, StepEnd cause, uint8_t from, uint8_t to);
    static void report(uint32_t nowMs, uint8_t event);
    static void reportHalted(uint32_t nowMs);

    static const StationProgram* _prog;
    static uint8_t  _step;
    static uint32_t _stepStartMs;
    static uint32_t _stepDeadlineMs;   // arrival-wait safety timeout
    static bool     _stepEntered;
    static StepEnd  _pendingCause;     // why the step about to be entered began
    static uint8_t  _loopTimeouts;     // arrival timeouts in this program loop
    static uint8_t  _badLoops;         // loops in a row with a timeout (stallLoops)
    static AnimEvent _log[ANIM_LOG_LEN];

    // GAUGE path planner state, per motor: the eased reference the needle
    // follows (value part only - the wobble rides on top).
    struct GaugeTrack {
        bool     live;
        float    p, v, a;          // planned position / speed / accel now
        float    c[6];             // current move: quintic coefficients
        float    dest;             // where the current move ends
        float    durS;             // its duration
        uint32_t startMs;
        float    offset;           // live-wobble offset from the reading
        uint32_t nextWobbleMs;
        bool     resting;          // move done and close enough: braked
    };
    static GaugeTrack _gauge[Board::NUM_MOTORS];
    static void gaugePlan(GaugeTrack& g, float dest, float vmax, float amax,
                          float minS, uint32_t nowMs);
    static uint32_t  _logSeq;
    static uint32_t  _reportCount, _reportMs;
    static uint8_t   _reportId;
};
