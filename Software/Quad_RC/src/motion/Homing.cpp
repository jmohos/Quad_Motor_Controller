#include "Homing.h"
#include "../system/Faults.h"
#include "../system/Settings.h"

MotorChannel* const* Homing::_motors = nullptr;
Endstop*  Homing::_endstops = nullptr;
HomePhase Homing::_phase[Board::NUM_MOTORS]    = {HomePhase::IDLE, HomePhase::IDLE};
bool      Homing::_homed[Board::NUM_MOTORS]    = {false, false};
float     Homing::_elapsedS[Board::NUM_MOTORS] = {0, 0};
float     Homing::_startPos[Board::NUM_MOTORS] = {0, 0};
float     Homing::_settleS[Board::NUM_MOTORS]  = {0, 0};

void Homing::init(MotorChannel* const* motors, Endstop* endstops) {
    _motors = motors;
    _endstops = endstops;
}

float Homing::seekDir(uint8_t m) {
    // homeDir is the SEEK direction: cw = positive (counts up), ccw = negative.
    return (Settings::d.motor[m].homeDir == (uint8_t)HomeDir::CCW) ? -1.0f : 1.0f;
}

void Homing::start(bool includeManual) {
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        const MotorSettings& ms = Settings::d.motor[m];
        bool eligible = _motors[m] != nullptr &&
                        ms.endstopType == (uint8_t)EndstopType::LIMIT_SWITCH &&
                        (includeManual || ms.homeOnStart);
        if (!eligible) { _phase[m] = HomePhase::IDLE; continue; }

        _homed[m]    = false;
        _elapsedS[m] = 0;
        _settleS[m]  = 0;
        _startPos[m] = _motors[m]->positionDeg();
        _phase[m] = _endstops[m].tripped() ? HomePhase::RELEASE : HomePhase::SEEK;
    }
}

void Homing::fail(uint8_t m, uint8_t faultBit) {
    _motors[m]->stop();
    _phase[m] = HomePhase::FAILED;
    Faults::raise((FaultBit)faultBit);
}

bool Homing::driving(uint8_t m) {
    if (m >= Board::NUM_MOTORS) return false;
    HomePhase p = _phase[m];
    return p == HomePhase::RELEASE || p == HomePhase::SEEK ||
           p == HomePhase::SETTLE  || p == HomePhase::BACKOFF;
}

bool Homing::allDone() {
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        if (driving(m)) return false;
    }
    return true;
}

void Homing::update(float dt) {
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        if (!driving(m)) continue;
        const MotorSettings& ms = Settings::d.motor[m];
        MotorChannel* ch = _motors[m];
        const bool tripped = _endstops[m].tripped();
        const float dir = seekDir(m);

        _elapsedS[m] += dt;
        if (_elapsedS[m] > ms.homeTimeoutS) {
            fail(m, FAULT_HOME_TIMEOUT_M1 + m);
            continue;
        }

        switch (_phase[m]) {

        case HomePhase::RELEASE:
            // Switch pressed at start: move away until it opens, then seek.
            ch->setVelocity(-dir * ms.homeSpeedDps);
            if (!tripped) _phase[m] = HomePhase::SEEK;
            break;

        case HomePhase::SEEK:
            ch->setVelocity(dir * ms.homeSpeedDps);
            if (tripped) {
                ch->stop();
                _settleS[m] = 0;
                _phase[m] = HomePhase::SETTLE;
            } else if (fabsf(ch->positionDeg() - _startPos[m]) >
                       ms.homeDistanceLimitDeg) {
                fail(m, FAULT_HOME_DIST_M1 + m);
            }
            break;

        case HomePhase::SETTLE:
            ch->stop();
            _settleS[m] += dt;
            if (_settleS[m] >= kSettleTimeS) {
                ch->zeroHere(0.0f);        // the trip point defines zero
                _phase[m] = HomePhase::BACKOFF;
            }
            break;

        case HomePhase::BACKOFF:
            ch->setVelocity(-dir * ms.homeSpeedDps);
            if (!tripped && fabsf(ch->positionDeg()) >= kBackoffExtraDeg) {
                ch->stop();
                _homed[m] = true;
                _phase[m] = HomePhase::DONE;
            }
            break;

        default:
            break;
        }
    }
}
