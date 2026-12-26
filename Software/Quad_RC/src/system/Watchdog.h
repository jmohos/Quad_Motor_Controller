#pragma once
// =============================================================================
//  Watchdog.h - hardware watchdog covering BOTH cores
//
//  The danger this exists for: the control loop on core 1 stops running while
//  the Roboclaw holds its last speed command. Nothing else in the system
//  notices - the Roboclaw keeps driving exactly as told, the E-stop line stays
//  high because the state machine that would lower it is the thing that
//  stopped, and a figure keeps moving with no one in control.
//
//  One watchdog covers both cores by splitting the job: core 1 records a
//  heartbeat every control tick, and core 0 feeds the hardware watchdog only
//  while that heartbeat is advancing. A hang on either core therefore stops
//  the feeding and the RP2040 resets, which drives the E-stop line low again
//  within a few milliseconds of boot.
//
//  Deliberate stalls (a flash write parks core 1 for tens of milliseconds)
//  call pause() first so they start with a full budget rather than being
//  mistaken for a hang.
// =============================================================================
#include <Arduino.h>

class Watchdog {
public:
    static void begin(uint32_t timeoutMs = 2000);

    static void controlTick();   // core 1: once per control-loop tick
    static void service();       // core 0: every loop pass
    static void pause();         // before a known-long operation

    static bool  armed()      { return _armed; }
    static uint32_t stalls()  { return _stalls; }

private:
    // Core 1 ticks at 200 Hz, so a quarter second of silence is far beyond
    // any legitimate pause and still well inside the hardware timeout.
    static constexpr uint32_t kStallLimitMs = 250;
    // Core 1 waits for core 0's bring-up, then runs setup1(). If it has not
    // ticked this long after the watchdog was (re)armed, it is stuck in
    // setup1() - stop feeding so the board resets and tries again, rather
    // than treating "not started yet" as healthy forever.
    static constexpr uint32_t kCore1StartLimitMs = 5000;

    static volatile uint32_t _tick;
    static uint32_t _lastTick;
    static uint32_t _lastTickMs;
    static uint32_t _stalls;
    static uint32_t _armedMs;
    static bool     _armed;
};
