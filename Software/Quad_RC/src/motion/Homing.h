#pragma once
// =============================================================================
//  Homing.h - per-motor homing sequencer (runs during the HOME state, core 1)
//
//  Scheme: the home switch sits at one end of travel; the motor seeks toward
//  it in homeDir at homeSpeedDps, then advances back off it by homeOffsetDeg
//  and ZEROES THERE. Zero is therefore a safe standoff position, never the
//  switch itself - so an animation commanding 0 deg cannot re-trigger the
//  switch. Valid motion afterwards is travelMinDeg..travelMaxDeg, and the
//  Roboclaw S4/S5 Limit(Rev) provisioning is the hardware backstop.
//
//  homeOffsetDeg = 0 skips the back-off: zero is where the axis settled ON
//  the switch, for a mechanism whose home is resting against its sensor.
//  Pair it with endstophit rest, or the first tick on the switch counts as
//  an unexpected strike.
//
//  Per-motor phases:
//    RELEASE  - switch already pressed at start: move away until it opens
//    SEEK     - creep toward the switch until it trips
//    SETTLE   - hold still briefly to let the mechanism stop
//    OFFSET   - advance homeOffsetDeg off the switch, then zero here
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
    IDLE = 0, RELEASE, SEEK, SETTLE, OFFSET, DONE, FAILED
};

class Homing {
public:
    static void init(MotorChannel* const* motors, Endstop* endstops);

    // Arm the sequencers. includeManual=false: only homeOnStart motors (BOOT
    // path). true: every motor with an endstop switch (operator 'home' cmd).
    static void start(bool includeManual);

    static void update(float dt);          // call once per tick while in HOME

    // Operator abort. Stops the motors and leaves the axes unhomed - a
    // deliberate decision, so deliberately NOT a fault. The state machine
    // then leaves HOME for the normal operating state.
    static void halt();
    static bool running();                 // any sequencer still driving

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
    static float     _tripPos[Board::NUM_MOTORS];    // position when the switch made

    static constexpr float kSettleTimeS = 0.3f;      // rest before measuring
};
