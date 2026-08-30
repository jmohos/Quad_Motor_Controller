#pragma once
// =============================================================================
//  Homing.h - per-motor homing sequencer (runs during the HOME state, core 1)
//
//  Scheme (per the bench-confirmed spec): the home switch sits at one end of
//  travel; the motor seeks toward it in homeDir at homeSpeedDps, the encoder
//  is ZEROED AT THE TRIP POINT, then the motor backs off until the switch
//  releases (plus a small margin). Valid motion afterwards is
//  travelMinDeg..travelMaxDeg. The Roboclaw S4/S5 Limit(Rev) provisioning is
//  the hardware backstop for the seek move.
//
//  Per-motor phases:
//    RELEASE  - switch already pressed at start: move away until it opens
//    SEEK     - creep toward the switch until it trips
//    SETTLE   - hold still briefly, then zero the encoder here
//    BACKOFF  - move away until the switch opens + margin
//    DONE / FAILED
//
//  Aborts (raise the motor's named critical fault, stop the motor):
//    homeTimeoutS elapsed over the whole sequence -> HOME TIME fault
//    more than homeDistanceLimitDeg traveled while seeking -> HOME DIST fault
// =============================================================================
#include <Arduino.h>
#include "MotorChannel.h"
#include "../board/Board.h"
#include "../drivers/Endstop.h"

enum class HomePhase : uint8_t {
    IDLE = 0, RELEASE, SEEK, SETTLE, BACKOFF, DONE, FAILED
};

class Homing {
public:
    static void init(MotorChannel* const* motors, Endstop* endstops);

    // Arm the sequencers. includeManual=false: only homeOnStart motors (BOOT
    // path). true: every motor with an endstop switch (operator 'home' cmd).
    static void start(bool includeManual);

    static void update(float dt);          // call once per tick while in HOME

    static bool allDone();                 // no sequencer still active
    static bool driving(uint8_t m);        // Homing currently commands motor m
    static bool homed(uint8_t m) { return m < Board::NUM_MOTORS && _homed[m]; }
    static HomePhase phase(uint8_t m) {
        return m < Board::NUM_MOTORS ? _phase[m] : HomePhase::IDLE;
    }

private:
    static void fail(uint8_t m, uint8_t faultBit);
    static float seekDir(uint8_t m);       // +1/-1 in output-shaft sign

    static MotorChannel* const* _motors;
    static Endstop*  _endstops;
    static HomePhase _phase[Board::NUM_MOTORS];
    static bool      _homed[Board::NUM_MOTORS];
    static float     _elapsedS[Board::NUM_MOTORS];
    static float     _startPos[Board::NUM_MOTORS];
    static float     _settleS[Board::NUM_MOTORS];

    static constexpr float kSettleTimeS    = 0.3f;   // rest before zeroing
    static constexpr float kBackoffExtraDeg = 2.0f;  // past switch release
};
