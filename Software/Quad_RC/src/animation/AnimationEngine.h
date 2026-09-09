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

class AnimationEngine {
public:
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

private:
    static void applyStep(const AnimStep& s, uint8_t intensity,
                          MotorChannel* const* motors, ServoChannel* servos,
                          bool* motorDriven);
    static uint32_t arrivalTimeoutMs(const AnimStep& s, uint8_t intensity,
                                     MotorChannel* const* motors,
                                     ServoChannel* servos);
    static bool stepComplete(const AnimStep& s, uint32_t nowMs,
                             MotorChannel* const* motors,
                             ServoChannel* servos);
    static void advance(uint32_t nowMs);

    static const StationProgram* _prog;
    static uint8_t  _step;
    static uint32_t _stepStartMs;
    static uint32_t _stepDeadlineMs;   // arrival-wait safety timeout
    static bool     _stepEntered;
};
