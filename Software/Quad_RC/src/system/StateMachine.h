#pragma once
// =============================================================================
//  StateMachine.h - top-level coordinator (docs/software_architecture_plan.md 3.3)
//
//  Runs on core 1, stepped once per control tick. Sole owner of the Roboclaw
//  E-stop line: motion is permitted only in HOME / ONLINE_REMOTE_OP /
//  OFFLINE_LOCAL_OP / MANUAL_LOCAL_OP with no critical fault; halted in BOOT,
//  FAULT, and the instant a critical fault appears.
//
//  Core 0 (console/UI) talks to it only through the request methods below -
//  simple volatile flags acting as a one-way mailbox.
//
//  Phase 2 stubs, replaced later:
//    HOME       - dwells briefly then completes (real sequencer in Phase 4)
//    link state - console-simulated until AnimCom lands in Phase 6
// =============================================================================
#include <Arduino.h>
#include "States.h"

class StateMachine {
public:
    static void begin();                    // core 1: enter BOOT
    static void update(uint32_t nowMs);     // core 1: one step per control tick

    static SysState state()      { return _state; }
    static bool     linkOnline() { return _linkOnline; }
    static bool     manualRequested() { return _manualReq; }

    // --- core 0 requests (console now, UI screens later) ---
    // Manual takes the board from anything but FAULT: it stops the show,
    // halts homing (axes left unhomed, no fault), and at boot skips the
    // auto-home. Returns false (and changes nothing) in FAULT, which needs
    // 'fault ack' first, so callers can tell the user.
    static bool requestManual(bool enter) {
        if (enter) {
            SysState s = _state;
            if (s == SysState::FAULT) return false;
            if (s == SysState::HOME) _homeHaltReq = true;
        }
        _manualReq = enter;
        return true;
    }
    static bool requestFaultAck();          // false if a critical cause is still active
    static bool requestHome();              // re-home from an operating state
    static void requestHomeHalt() { _homeHaltReq = true; }   // operator abort

    // Fed from AnimBus every control tick (includes the console's bench
    // override). Silence is a state change, never a fault - see plan D4.
    static void setLink(bool online)      { _linkOnline = online; }

private:
    static void enter(SysState s, uint32_t nowMs);
    static SysState opState();              // ONLINE or OFFLINE per link

    static volatile SysState _state;
    static uint32_t          _stateEnteredMs;
    static volatile bool     _manualReq;
    static volatile bool     _ackReq;
    static volatile bool     _homeReq;      // operator asked to re-home
    static volatile bool     _homeHaltReq;  // operator asked to stop homing
    static volatile bool     _linkOnline;
    static bool              _homeAll;      // next HOME entry homes all switch motors
};
