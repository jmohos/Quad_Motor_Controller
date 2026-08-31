#include "AnimationEngine.h"
#include "../comms/AnimComProtocol.h"
#include "../system/Settings.h"

const StationProgram* AnimationEngine::_prog = nullptr;
uint8_t  AnimationEngine::_step = 0;
uint32_t AnimationEngine::_stepStartMs = 0;
uint32_t AnimationEngine::_stepDeadlineMs = 0;
bool     AnimationEngine::_stepEntered = false;

static constexpr float    kArriveTolDeg   = 2.0f;
static constexpr float    kMinSpeedDps    = 5.0f;    // intensity floor
static constexpr uint32_t kArriveMarginMs = 1500;    // added to arrival timeout

void AnimationEngine::begin() {
    _prog = stations_find(Settings::d.stationId);
    reset();
}

void AnimationEngine::reset() {
    _step = 0;
    _stepStartMs = millis();
    _stepEntered = false;
}

uint8_t AnimationEngine::defaultIntensity() {
    return _prog ? _prog->defaultIntensity : 100;
}

// Travel fraction (0..1) -> absolute output-shaft degrees for this motor.
static float fractionToDeg(uint8_t m, float frac) {
    const MotorSettings& ms = Settings::d.motor[m];
    frac = constrain(frac, 0.0f, 1.0f);
    return ms.travelMinDeg + frac * (ms.travelMaxDeg - ms.travelMinDeg);
}

void AnimationEngine::applyStep(const AnimStep& s, uint8_t intensity,
                                uint32_t nowMs,
                                MotorChannel* const* motors,
                                ServoChannel* servos, bool* motorDriven) {
    float scale = (float)intensity * 0.01f;

    uint32_t worstArrivalMs = 0;

    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        MotorChannel* ch = motors[m];
        if (!ch) continue;
        const MotorSettings& ms = Settings::d.motor[m];

        switch (s.act[m]) {
        case AnimAct::VELOCITY:
            ch->setVelocity(s.val[m] * scale);
            motorDriven[m] = true;
            break;

        case AnimAct::POSITION: {
            float targetDeg = fractionToDeg(m, s.val[m]);
            // Intensity scales the traverse speed, not the destination.
            float base = (s.speed[m] > 0.0f) ? s.speed[m] : ms.traverseVelDps;
            float vel  = max(kMinSpeedDps, base * scale);
            ch->setTraverseSpeed(vel);       // transient; never touches NVM
            ch->setPosition(targetDeg);
            motorDriven[m] = true;

            float dist = fabsf(targetDeg - ch->positionDeg());
            uint32_t est = (uint32_t)((dist / max(vel, 1.0f)) * 1000.0f * 2.0f)
                           + kArriveMarginMs;
            if (est > worstArrivalMs) worstArrivalMs = est;
            break;
        }

        case AnimAct::STOP:
            ch->stop();
            motorDriven[m] = true;
            break;

        case AnimAct::NONE:
        default:
            break;   // caller applies the idle policy
        }
    }

    for (uint8_t v = 0; v < Board::NUM_SERVOS; v++) {
        if (s.servoSet[v]) servos[v].setTarget(s.servoDeg[v]);
    }

    if (s.durationMs == 0) {
        _stepDeadlineMs = nowMs + worstArrivalMs;
    }
}

bool AnimationEngine::stepComplete(const AnimStep& s, uint32_t nowMs,
                                   MotorChannel* const* motors) {
    if (s.durationMs == 0xFFFFFFFF) return false;          // holds forever
    if (s.durationMs > 0) return (nowMs - _stepStartMs) >= s.durationMs;

    // Arrival-driven step: every commanded position motor must be in
    // tolerance. The deadline keeps a stalled or unhomed axis from freezing
    // the whole show.
    if ((int32_t)(nowMs - _stepDeadlineMs) >= 0) return true;

    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        if (s.act[m] != AnimAct::POSITION || !motors[m]) continue;
        float targetDeg = fractionToDeg(m, s.val[m]);
        if (fabsf(motors[m]->positionDeg() - targetDeg) > kArriveTolDeg) return false;
    }
    return true;
}

void AnimationEngine::advance(uint32_t nowMs) {
    _step = (uint8_t)((_step + 1) % (_prog->stepCount ? _prog->stepCount : 1));
    _stepStartMs = nowMs;
    _stepEntered = false;
}

void AnimationEngine::update(float dt, uint32_t nowMs,
                             const AnimShowState& show,
                             MotorChannel* const* motors,
                             ServoChannel* servos, bool* motorDriven) {
    (void)dt;

    // --- master-driven manual: program paused, master owns the channels ----
    if (show.state == ANIMCOM_STATE_MANUAL) {
        for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
            MotorChannel* ch = motors[m];
            if (!ch) continue;
            switch (show.motorCmd[m]) {
                case RemoteCmd::VELOCITY: ch->setVelocity(show.motorVal[m]); motorDriven[m] = true; break;
                case RemoteCmd::POSITION: ch->setPosition(show.motorVal[m]); motorDriven[m] = true; break;
                case RemoteCmd::DUTY:     ch->setDutyPct(show.motorVal[m]);  motorDriven[m] = true; break;
                default: break;
            }
        }
        for (uint8_t v = 0; v < Board::NUM_SERVOS; v++) {
            if (show.servoSet[v]) servos[v].setTarget(show.servoDeg[v]);
        }
        _stepEntered = false;      // restart the program on the next RUN_AUTO
        _step = 0;
        return;
    }

    // --- stopped, or nothing defined for this station ----------------------
    if (show.state != ANIMCOM_STATE_RUN_AUTO || !_prog || _prog->stepCount == 0) {
        if (show.state != ANIMCOM_STATE_RUN_AUTO) {
            _step = 0;
            _stepEntered = false;
        }
        for (uint8_t v = 0; v < Board::NUM_SERVOS; v++) servos[v].goStartup();
        return;                    // motors left to the idle policy
    }

    // --- running -----------------------------------------------------------
    const AnimStep& s = _prog->steps[_step];

    if (!_stepEntered) {
        _stepStartMs = nowMs;
        _stepEntered = true;
        applyStep(s, show.intensity, nowMs, motors, servos, motorDriven);
    } else {
        // Re-assert continuously: channels are level-driven, and intensity
        // changes from the master take effect mid-step.
        applyStep(s, show.intensity, nowMs, motors, servos, motorDriven);
        if (stepComplete(s, nowMs, motors)) advance(nowMs);
    }
}
