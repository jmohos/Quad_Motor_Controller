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

struct Snapshot {
    uint32_t tick;                 // control-loop tick counter
    uint32_t loopMaxUs;            // worst-case loop body time since boot
    SysState state;

    uint32_t faultsActive;
    uint32_t faultsLatched;

    bool     endstopTripped[Board::NUM_MOTORS];   // debounce comes in Phase 3
    bool     estopHalted;          // true = E-stop line at halt level
    bool     linkOnline;           // AnimCom master present (simulated until Phase 6)

    // Motion fields (positions, velocities, targets) join in Phase 3.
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
