#pragma once
// =============================================================================
//  SharedState.h - the one crossing point between cores
//
//  Core 1 (control loop) fills a Snapshot each tick and publishes it; core 0
//  (UI/console/comms) reads a coherent copy whenever it wants. No other
//  cross-core globals are allowed - if a value must cross, it rides here.
//  Commands in the other direction (core 0 -> core 1) will get their own
//  small mailbox in Phase 2.
// =============================================================================
#include <Arduino.h>
#include <pico/mutex.h>
#include "../board/Board.h"
#include "States.h"
#include "../animation/AnimationEngine.h"   // AnimEvent

enum : uint8_t { BACKEND_NONE = 0, BACKEND_ROBOCLAW = 1, BACKEND_BTS7960 = 2 };

struct MotorSnap {
    uint8_t backend;               // BACKEND_* - which driver owns this motor
    uint8_t mode;                  // ChannelMode
    float   posDeg;
    float   velDps;
    float   target;
    int32_t encCounts;
    int32_t cmdQpps;               // Roboclaw backend
    float   outDutyPct;            // BTS backend
    bool    encHealthy;            // BTS backend: AS5600 responding
    // AS5600 failure detail, so "ENCODER M1" can say which job to go and do.
    uint8_t encError;              // EncError - why the last sample failed
    uint8_t encStatus;             // raw AS5600 STATUS register
    bool    encStatusValid;        // STATUS was read: the chip is talking
    bool    encLinesSampled;       // idle line levels below are meaningful
    bool    encSdaHigh;            // idle SDA level (pull-up applied)
    bool    encSclHigh;            // idle SCL level
    uint32_t encOkCount;           // successful samples since boot
    uint32_t encFailCount;         // failed samples since boot
    uint8_t  encFailRun;           // consecutive failures right now
    uint16_t encRaw;               // AS5600 angle 0..4095 (for 'zero')
    bool     encPrimed;            // encRaw is a real sample
    uint8_t followTrip;            // FollowTrip - why MOTOR RUNAWAY fired
    float   followCmdDps;          // command and measurement at that moment
    float   followMeasDps;
};

struct Snapshot {
    uint32_t tick;                 // control-loop tick counter
    uint32_t loopMaxUs;            // worst-case loop body time since boot
    uint32_t loopOverruns;         // ticks that missed their deadline
    SysState state;

    uint32_t faultsActive;
    uint32_t faultsLatched;

    bool     endstopTripped[Board::NUM_MOTORS];   // debounced
    uint8_t  homePhase[Board::NUM_MOTORS];        // HomePhase
    bool     homed[Board::NUM_MOTORS];            // reference established
    bool     homeEligible[Board::NUM_MOTORS];     // configured to home at boot
    uint16_t endstopHits[Board::NUM_MOTORS];      // unexpected strikes since boot
    bool     estopHalted;          // true = E-stop line at halt level
    bool     linkOnline;           // AnimCom master present (simulated until Phase 6)

    MotorSnap motor[Board::NUM_MOTORS];
    float    servoTarget[Board::NUM_SERVOS];
    float    servoActual[Board::NUM_SERVOS];
    bool     servoFitted[Board::NUM_SERVOS];
    bool     homingRunning;        // any axis mid-sequence right now

    uint8_t  animState;            // ANIMCOM_STATE_*
    uint8_t  animIntensity;        // percent, as the master sent it
    uint8_t  animEffIntensity;     // percent the program actually plays at
                                   // (the station default when performing
                                   // locally with the master silent)
    uint8_t  animStep, animSteps;  // program position
    bool     animStepRunning;      // a step is in progress (show running)
    uint32_t animStepElapsedMs;    // time in the current step
    int32_t  animStepTimeoutMs;    // arrival steps: ms left before the deadline
    uint32_t animEventSeq;         // transitions ever logged
    AnimEvent animEvents[ANIM_LOG_LEN];   // last few, indexed seq % ANIM_LOG_LEN
    uint32_t reportCount;          // events for the animation controller since boot
    uint32_t reportMs;             // when the latest happened
    uint8_t  reportId;             // ANIMCOM_EVENT_* of the latest
    uint32_t animRxFrames, animCrcErrors, animSeqGaps;

    bool     rcBusOnline;          // Roboclaw answering on packet serial
    uint32_t rcStatusReg;          // 32-bit unit status (fw 4.x)
    uint32_t rcLastErrStatus;      // status value at the last RC_STATUS fault raise
    bool     rcStatusValid;
    uint16_t rcBattMv;
    bool     rcBattValid;
    uint32_t rcErrCount;
};

class SharedState {
public:
    static void begin();
    static void publish(const Snapshot& s);   // core 1 only
    static Snapshot read();                   // core 0 (or anyone)

private:
    static mutex_t  _mtx;
    static Snapshot _snap;
};
