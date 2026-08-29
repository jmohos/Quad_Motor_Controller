#include "StateMachine.h"
#include "../board/Board.h"
#include "../drivers/EstopOutput.h"
#include "Faults.h"
#include "Settings.h"

volatile SysState StateMachine::_state = SysState::BOOT;
uint32_t          StateMachine::_stateEnteredMs = 0;
volatile bool     StateMachine::_manualReq  = false;
volatile bool     StateMachine::_ackReq     = false;
volatile bool     StateMachine::_linkOnline = false;
uint8_t           StateMachine::_homePending = 0;

static constexpr uint32_t kBootDwellMs     = 500;    // let bring-up faults surface
static constexpr uint32_t kHomeStubDwellMs = 1500;   // placeholder until Phase 4

void StateMachine::begin() {
    enter(SysState::BOOT, millis());
}

bool StateMachine::requestFaultAck() {
    if (Faults::anyCritical()) return false;   // cause still present - refuse
    _ackReq = true;
    return true;
}

SysState StateMachine::opState() {
    return _linkOnline ? SysState::ONLINE_REMOTE_OP : SysState::OFFLINE_LOCAL_OP;
}

void StateMachine::enter(SysState s, uint32_t nowMs) {
    _state = s;
    _stateEnteredMs = nowMs;
    if (s == SysState::FAULT) _manualReq = false;   // ack lands in BOOT, not MANUAL
}

void StateMachine::update(uint32_t nowMs) {
    // A critical fault preempts every state.
    if (_state != SysState::FAULT && Faults::anyCritical()) {
        enter(SysState::FAULT, nowMs);
    }

    switch (_state) {

    case SysState::BOOT:
        if (nowMs - _stateEnteredMs >= kBootDwellMs) {
            _homePending = 0;
            for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
                const MotorSettings& ms = Settings::d.motor[m];
                if (ms.homeOnStart &&
                    ms.endstopType == (uint8_t)EndstopType::LIMIT_SWITCH) {
                    _homePending |= (1u << m);
                }
            }
            enter(_homePending ? SysState::HOME : opState(), nowMs);
        }
        break;

    case SysState::HOME:
        // Phase 2 stub: dwell, then declare homed. The Phase 4 sequencer
        // drives motors here and raises HOME_TIMEOUT/HOME_DIST faults.
        if (nowMs - _stateEnteredMs >= kHomeStubDwellMs) {
            _homePending = 0;
            enter(opState(), nowMs);
        }
        break;

    case SysState::ONLINE_REMOTE_OP:
        if      (_manualReq)   enter(SysState::MANUAL_LOCAL_OP, nowMs);
        else if (!_linkOnline) enter(SysState::OFFLINE_LOCAL_OP, nowMs);
        break;

    case SysState::OFFLINE_LOCAL_OP:
        if      (_manualReq)  enter(SysState::MANUAL_LOCAL_OP, nowMs);
        else if (_linkOnline) enter(SysState::ONLINE_REMOTE_OP, nowMs);
        break;

    case SysState::MANUAL_LOCAL_OP:
        if (!_manualReq) enter(opState(), nowMs);
        break;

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
