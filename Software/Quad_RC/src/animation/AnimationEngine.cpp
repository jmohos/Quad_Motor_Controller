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

// Programs give absolute degrees; the installer's travel limits are the
// safety clamp, so a program can never drive a figure past them.
static float clampToTravel(uint8_t m, float deg) {
    const MotorSettings& ms = Settings::d.motor[m];
    return constrain(deg, ms.travelMinDeg, ms.travelMaxDeg);
}

// Worst-case time for this step's moves, computed ONCE on entry. Computing
// it every tick (as this did originally) slides the deadline forward
// forever, so a motor that can never arrive - one with no mechanism fitted,
// or a stalled axis - hangs the whole program instead of timing out.
uint32_t AnimationEngine::arrivalTimeoutMs(const AnimStep& s, uint8_t intensity,
                                           MotorChannel* const* motors,
                                           ServoChannel* servos) {
    float scale = (float)intensity * 0.01f;
    uint32_t worst = 0;
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        if (s.act[m] != AnimAct::POSITION || !motors[m]) continue;
        const MotorSettings& ms = Settings::d.motor[m];
        float base = (s.speed[m] > 0.0f) ? s.speed[m] : ms.traverseVelDps;
        float vel  = max(kMinSpeedDps, base * scale);
        float dist = fabsf(clampToTravel(m, s.deg[m]) - motors[m]->positionDeg());
        uint32_t est = (uint32_t)((dist / max(vel, 1.0f)) * 1000.0f * 2.0f)
                       + kArriveMarginMs;
        if (est > worst) worst = est;
    }
    for (uint8_t v = 0; v < Board::NUM_SERVOS; v++) {
        if (s.servoAct[v] != ServoAct::MOVE) continue;
        const ServoSettings& sv = Settings::d.servo[v];
        float base = (s.servoSpeed[v] > 0.0f) ? s.servoSpeed[v] : sv.slewDpsMax;
        float vel  = max(kMinSpeedDps, base * scale);
        float dist = fabsf(s.servoDeg[v] - servos[v].actual());
        uint32_t est = (uint32_t)((dist / max(vel, 1.0f)) * 1000.0f * 2.0f)
                       + kArriveMarginMs;
        if (est > worst) worst = est;
    }
    return worst ? worst : kArriveMarginMs;
}

void AnimationEngine::applyStep(const AnimStep& s, uint8_t intensity,
                                MotorChannel* const* motors,
                                ServoChannel* servos, bool* motorDriven) {
    float scale = (float)intensity * 0.01f;

    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        MotorChannel* ch = motors[m];
        if (!ch) continue;
        const MotorSettings& ms = Settings::d.motor[m];

        switch (s.act[m]) {
        case AnimAct::VELOCITY:
            ch->setVelocity(s.deg[m] * scale);
            motorDriven[m] = true;
            break;

        case AnimAct::POSITION: {
            float targetDeg = clampToTravel(m, s.deg[m]);
            // Intensity scales the traverse speed, not the destination.
            float base = (s.speed[m] > 0.0f) ? s.speed[m] : ms.traverseVelDps;
            float vel  = max(kMinSpeedDps, base * scale);
            ch->setTraverseSpeed(vel);       // transient; never touches NVM
            ch->setPosition(targetDeg);
            motorDriven[m] = true;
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
        if (s.servoAct[v] != ServoAct::MOVE) continue;
        // Intensity scales servo speed exactly as it scales motor speed, so
        // a slowed show keeps all four channels in proportion.
        float slew = (s.servoSpeed[v] > 0.0f) ? s.servoSpeed[v] * scale : 0.0f;
        if (slew > 0.0f) slew = max(slew, kMinSpeedDps);
        servos[v].setSlewOverride(slew);
        servos[v].setTarget(s.servoDeg[v]);
    }
}

bool AnimationEngine::stepComplete(const AnimStep& s, uint32_t nowMs,
                                   MotorChannel* const* motors,
                                   ServoChannel* servos) {
    if (s.durationMs == ANIM_FOREVER) return false;        // continuous motion
    if (s.durationMs > 0) return (nowMs - _stepStartMs) >= s.durationMs;

    // Arrival-driven step: every commanded position motor must be in
    // tolerance. The deadline keeps a stalled or unhomed axis from freezing
    // the whole show.
    if ((int32_t)(nowMs - _stepDeadlineMs) >= 0) return true;

    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        if (s.act[m] != AnimAct::POSITION || !motors[m]) continue;
        // A motor with no feedback cannot report arrival - it runs on the
        // deadline alone rather than blocking the step forever.
        if (Settings::d.motor[m].encoderType == (uint8_t)EncoderType::NONE) continue;
        float targetDeg = clampToTravel(m, s.deg[m]);
        if (fabsf(motors[m]->positionDeg() - targetDeg) > kArriveTolDeg) return false;
    }
    // Servos share the beat: a step does not advance until they land either.
    for (uint8_t v = 0; v < Board::NUM_SERVOS; v++) {
        if (s.servoAct[v] != ServoAct::MOVE) continue;
        if (!servos[v].atTarget()) return false;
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
            if (show.servoSet[v]) {
                servos[v].setSlewOverride(0.0f);   // master manual: configured slew
                servos[v].setTarget(show.servoDeg[v]);
            }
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
        for (uint8_t v = 0; v < Board::NUM_SERVOS; v++) {
            servos[v].setSlewOverride(0.0f);   // drop any per-step rate
            servos[v].goStartup();
        }
        return;                    // motors left to the idle policy
    }

    // --- running -----------------------------------------------------------
    const AnimStep& s = _prog->steps[_step];

    if (!_stepEntered) {
        _stepStartMs = nowMs;
        _stepEntered = true;
        // Deadline is fixed on entry - see arrivalTimeoutMs().
        _stepDeadlineMs = nowMs + arrivalTimeoutMs(s, show.intensity, motors, servos);
        applyStep(s, show.intensity, motors, servos, motorDriven);
    } else {
        // Re-assert continuously: channels are level-driven, and intensity
        // changes from the master take effect mid-step.
        applyStep(s, show.intensity, motors, servos, motorDriven);
        if (stepComplete(s, nowMs, motors, servos)) advance(nowMs);
    }
}
