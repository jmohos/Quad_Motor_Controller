#pragma once
// =============================================================================
//  FaultRestart.h - reboot the board a few seconds after a fault stops it
//
//  A figure on the float has no operator standing at it, and a fault leaves
//  it stopped until someone acknowledges. Most faults on the show are
//  transient - a load that stalled once, a Roboclaw that dropped a few
//  packets - and a clean reboot (home, then resume the show) recovers them.
//  So once the state machine has sat in FAULT for kDelayMs, the board
//  reboots. An acknowledgement inside that window cancels it.
//
//  Runs on core 0, like the console's 'reboot', so the Roboclaw bus can be
//  quiesced first (core 1 finishes its packet; the reset never lands
//  mid-transaction).
//
//  The faults that caused it are kept across the reboot in the watchdog
//  scratch registers (they survive a watchdog reboot, not a power cycle), so
//  'status' and 'faults' can still say why the board restarted. A run of
//  restarts with no healthy operation between them is counted, and the count
//  clears after kHealthyMs of normal running.
// =============================================================================
#include <Arduino.h>

class FaultRestart {
public:
    static void begin();     // core 0, early in setup(): read + clear the record
    static void poll();      // core 0, every loop pass

    // What the previous boot left behind, if it ended in an auto-restart.
    static bool     restarted()    { return _restarted; }
    static uint32_t causeFaults()  { return _causeFaults; }  // FaultBit mask
    static uint32_t runCount()     { return _bootRunCount; } // consecutive, as of this boot

    // While in FAULT: milliseconds until the reboot, else -1.
    static int32_t  msUntilRestart();

    static constexpr uint32_t kDelayMs   = 3000;
    static constexpr uint32_t kHealthyMs = 60000;

private:
    static bool     _restarted;
    static uint32_t _causeFaults;
    static uint32_t _bootRunCount;   // what this boot started with, for display
    static uint32_t _runCount;       // carried into the next restart; clears when healthy
    static bool     _inFault;
    static uint32_t _faultSinceMs;
    static uint32_t _healthySinceMs;
};
