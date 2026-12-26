#include "StateMachine.h"
#include "../board/Board.h"
#include "../drivers/EstopOutput.h"
#include "../motion/Homing.h"
#include "../motion/RoboclawChannel.h"
#include "Faults.h"
#include "JogBus.h"
#include "Settings.h"

volatile SysState StateMachine::_state = SysState::BOOT;
uint32_t          StateMachine::_stateEnteredMs = 0;
volatile bool     StateMachine::_manualReq  = false;
volatile bool     StateMachine::_ackReq     = false;
volatile bool     StateMachine::_homeReq    = false;
volatile bool     StateMachine::_homeHaltReq = false;
volatile bool     StateMachine::_linkOnline = false;
bool              StateMachine::_homeAll    = false;

// Let bring-up faults surface, and let the motor supply settle before the
// homing inrush: on the float every station's breaker comes up at once, and
// a BTS7960 station has no Roboclaw answer to wait on (was 500 ms).
static constexpr uint32_t kBootDwellMs = 2000;

// The show must start within this of power-up or a restart. BOOT and HOME
// already end on their own (bus grace, per-axis homing timeouts); this is
// the backstop for anything that keeps them from ending, so the station
// faults and FaultRestart tries again instead of sitting still.
static constexpr uint32_t kBootLimitMs      = 30000;
static constexpr uint32_t kHomeLimitMarginMs = 30000;   // past the longest hometimeout

// MANUAL with nothing jogged for this long hands the board back to the show.
// A master-driven manual (AnimCom MANUAL) is the controller's and untouched.
static constexpr uint32_t kManualIdleMs = 10UL * 60UL * 1000UL;

static uint32_t homeLimitMs() {
    float worstS = 0.0f;
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        if (Settings::d.motor[m].homeTimeoutS > worstS) worstS = Settings::d.motor[m].homeTimeoutS;
    }
    return (uint32_t)(worstS * 1000.0f) + kHomeLimitMarginMs;
}

void StateMachine::begin() {
    enter(SysState::BOOT, millis());
}

bool StateMachine::requestFaultAck() {
    // Only an unresolved CONDITION fault can refuse an acknowledgement;
    // event faults are cleared by acknowledging them.
    if (!Faults::canAcknowledge()) return false;
    _ackReq = true;
    return true;
}

bool StateMachine::requestHome() {
    SysState s = _state;
    if (s != SysState::ONLINE_REMOTE_OP && s != SysState::OFFLINE_LOCAL_OP &&
        s != SysState::MANUAL_LOCAL_OP) {
        return false;   // only from a healthy operating state
    }
    _homeReq = true;
    return true;
}

SysState StateMachine::opState() {
    return _linkOnline ? SysState::ONLINE_REMOTE_OP : SysState::OFFLINE_LOCAL_OP;
}

void StateMachine::enter(SysState s, uint32_t nowMs) {
    _state = s;
    _stateEnteredMs = nowMs;
    if (s == SysState::FAULT) _manualReq = false;   // ack lands in BOOT, not MANUAL
    if (s == SysState::HOME) {
        _homeHaltReq = false;      // a halt meant for an earlier run is stale
        Homing::start(_homeAll);
        _homeAll = false;
    }
}

void StateMachine::update(uint32_t nowMs) {
    // A critical fault preempts every state.
    if (_state != SysState::FAULT && Faults::anyCritical()) {
        enter(SysState::FAULT, nowMs);
    }

    // Backstop: stuck short of the show is a fault, and a fault restarts.
    if ((_state == SysState::BOOT && nowMs - _stateEnteredMs > kBootLimitMs) ||
        (_state == SysState::HOME && nowMs - _stateEnteredMs > homeLimitMs())) {
        Faults::raise(FAULT_SHOW_STALLED);
        enter(SysState::FAULT, nowMs);
    }

    switch (_state) {

    case SysState::BOOT:
        // Hold BOOT until the Roboclaw has answered or its power-up grace
        // has expired (uncontrolled power sequencing on the float) - homing
        // must not start against a bus that is still waking up.
        if (nowMs - _stateEnteredMs >= kBootDwellMs &&
            RoboclawChannel::busResolved()) {
            bool anyHome = false;
            for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
                const MotorSettings& ms = Settings::d.motor[m];
                if (ms.homeOnStart &&
                    ms.endstopType == (uint8_t)EndstopType::LIMIT_SWITCH) {
                    anyHome = true;
                }
            }
            // A manual request made during bring-up skips the auto-home.
            if      (_manualReq) enter(SysState::MANUAL_LOCAL_OP, nowMs);
            else if (anyHome)    enter(SysState::HOME, nowMs);
            else                 enter(opState(), nowMs);
        }
        break;

    case SysState::HOME:
        // Homing::update() drives the motors (called from the control loop);
        // leave when every sequencer has finished. Failures raise critical
        // faults, which the preemption check above turns into FAULT.
        if (_homeHaltReq) {
            _homeHaltReq = false;
            Homing::halt();        // operator abort: no fault, axes unhomed
        }
        // Straight into MANUAL when that is what halted it - never via an
        // operating state, which would start the show for a tick.
        if (Homing::allDone()) {
            enter(_manualReq ? SysState::MANUAL_LOCAL_OP : opState(), nowMs);
        }
        break;

    case SysState::ONLINE_REMOTE_OP:
        if      (_homeReq)     { _homeReq = false; _homeAll = true; enter(SysState::HOME, nowMs); }
        else if (_manualReq)   enter(SysState::MANUAL_LOCAL_OP, nowMs);
        else if (!_linkOnline) enter(SysState::OFFLINE_LOCAL_OP, nowMs);
        break;

    case SysState::OFFLINE_LOCAL_OP:
        if      (_homeReq)    { _homeReq = false; _homeAll = true; enter(SysState::HOME, nowMs); }
        else if (_manualReq)  enter(SysState::MANUAL_LOCAL_OP, nowMs);
        else if (_linkOnline) enter(SysState::ONLINE_REMOTE_OP, nowMs);
        break;

    case SysState::MANUAL_LOCAL_OP: {
        // Left in manual and forgotten: release it so the show carries on.
        uint32_t lastUse = JogBus::lastActivityMs();
        uint32_t since = (int32_t)(lastUse - _stateEnteredMs) > 0 ? lastUse : _stateEnteredMs;
        if (_manualReq && nowMs - since > kManualIdleMs) _manualReq = false;
        if (_homeReq) { _homeReq = false; _homeAll = true; _manualReq = false; enter(SysState::HOME, nowMs); }
        else if (!_manualReq) enter(opState(), nowMs);
        break;
    }

    case SysState::FAULT:
        if (_ackReq) {
            _ackReq = false;
            if (Faults::acknowledge()) enter(SysState::BOOT, nowMs);
        }
        break;

    default:
        enter(SysState::FAULT, nowMs);   // unreachable state = defect
        break;
    }

    // --- E-stop line ownership (the ONLY place it changes after boot) ------
    bool permit = !Faults::anyCritical() &&
                  (_state == SysState::HOME ||
                   _state == SysState::ONLINE_REMOTE_OP ||
                   _state == SysState::OFFLINE_LOCAL_OP ||
                   _state == SysState::MANUAL_LOCAL_OP);
    if (permit) EstopOutput::permitMotion();
    else        EstopOutput::haltMotion();
}
