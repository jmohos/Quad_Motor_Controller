#include "AnimationEngine.h"
#include "../comms/AnimComProtocol.h"
#include "../system/Settings.h"

const StationProgram* AnimationEngine::_prog = nullptr;
uint8_t  AnimationEngine::_step = 0;
uint32_t AnimationEngine::_stepStartMs = 0;
uint32_t AnimationEngine::_stepDeadlineMs = 0;
bool     AnimationEngine::_stepEntered = false;
StepEnd  AnimationEngine::_pendingCause = StepEnd::START;
AnimEvent AnimationEngine::_log[ANIM_LOG_LEN] = {};
uint32_t  AnimationEngine::_logSeq = 0;

static constexpr float    kMinSpeedDps    = 5.0f;    // intensity floor

const char* stepEndName(StepEnd e) {
    switch (e) {
        case StepEnd::START:   return "show started";
        case StepEnd::TIMER:   return "timer";
        case StepEnd::ARRIVED: return "arrived";
        case StepEnd::PASSED:  return "passed cue";
        case StepEnd::TIMEOUT: return "TIMED OUT";
        case StepEnd::STOPPED: return "show stopped";
        default:               return "-";
    }
}

void AnimationEngine::logEvent(uint32_t nowMs, StepEnd cause, uint8_t from, uint8_t to) {
    AnimEvent& e = _log[_logSeq % ANIM_LOG_LEN];
    e.atMs     = nowMs;
    e.heldMs   = (cause == StepEnd::START) ? 0 : nowMs - _stepStartMs;
    e.fromStep = from;
    e.toStep   = to;
    e.cause    = cause;
    _logSeq++;
}
static constexpr uint32_t kArriveMarginMs = 1500;    // added to arrival timeout

void AnimationEngine::begin() {
    _prog = stations_find(Settings::activeStationId());
    reset();
}

void AnimationEngine::reset() {
    // Called on re-entering an operating state, e.g. after a fault took the
    // machine out mid-step: log the interruption so the trace shows it.
    if (_stepEntered) logEvent(millis(), StepEnd::STOPPED, _step, 0);
    _step = 0;
    _stepStartMs = millis();
    _stepEntered = false;
    _pendingCause = StepEnd::START;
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

// Intensity factor for one motor in this step: 1.0 when the step pins its
// speed, so the timeout estimate and the commanded speed always agree.
static float motorScale(const AnimStep& s, uint8_t m, uint8_t intensity) {
    return s.fixedSpeed[m] ? 1.0f : (float)intensity * 0.01f;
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
        float vel  = max(kMinSpeedDps, base * motorScale(s, m, intensity));
        // The channel clamps to maxvel, so a step asking for more than that
        // still moves at maxvel - estimate from the speed it will really get,
        // or a long move times out before it can arrive.
        if (ms.maxVelDps > 0.0f) vel = min(vel, ms.maxVelDps);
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
            ch->setVelocity(s.deg[m] * motorScale(s, m, intensity));
            motorDriven[m] = true;
            break;

        case AnimAct::POSITION: {
            float targetDeg = clampToTravel(m, s.deg[m]);
            // Intensity scales the traverse speed, not the destination.
            float base = (s.speed[m] > 0.0f) ? s.speed[m] : ms.traverseVelDps;
            float vel  = max(kMinSpeedDps, base * motorScale(s, m, intensity));
            ch->setTraverseSpeed(vel);       // transient; never touches NVM
            ch->setPosition(targetDeg);
            motorDriven[m] = true;
            break;
        }

        case AnimAct::DUTY:
            // Open loop: no feedback, so arrival steps never wait on it -
            // time the step to cover the travel instead.
            ch->setDutyPct(s.deg[m] * motorScale(s, m, intensity));
            motorDriven[m] = true;
            break;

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

StepEnd AnimationEngine::stepComplete(const AnimStep& s, uint32_t nowMs,
                                      MotorChannel* const* motors,
                                      ServoChannel* servos) {
    if (s.durationMs == ANIM_FOREVER) return StepEnd::NONE;   // continuous motion
    if (s.durationMs > 0)
        return ((nowMs - _stepStartMs) >= s.durationMs) ? StepEnd::TIMER : StepEnd::NONE;

    // Arrival-driven step: every commanded position motor must be in
    // tolerance. The deadline keeps a stalled or unhomed axis from freezing
    // the whole show.
    if ((int32_t)(nowMs - _stepDeadlineMs) >= 0) return StepEnd::TIMEOUT;

    // Pass-point step: done once the trigger motor is at or beyond passDeg,
    // judged in the direction of its target. Nothing else is waited on.
    if (s.passMotor >= 1 && s.passMotor <= Board::NUM_MOTORS) {
        uint8_t m = s.passMotor - 1;
        if (!motors[m]) return StepEnd::PASSED;  // no channel: don't hang
        float pos    = motors[m]->positionDeg();
        float target = clampToTravel(m, s.deg[m]);
        bool passed  = (target >= s.passDeg) ? (pos >= s.passDeg) : (pos <= s.passDeg);
        return passed ? StepEnd::PASSED : StepEnd::NONE;
    }

    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        if (s.act[m] != AnimAct::POSITION || !motors[m]) continue;
        // A motor with no feedback cannot report arrival - it runs on the
        // deadline alone rather than blocking the step forever.
        if (Settings::d.motor[m].encoderType == (uint8_t)EncoderType::NONE) continue;
        float targetDeg = clampToTravel(m, s.deg[m]);
        if (fabsf(motors[m]->positionDeg() - targetDeg) > kArriveTolDeg) return StepEnd::NONE;
    }
    // Servos share the beat: a step does not advance until they land either.
    for (uint8_t v = 0; v < Board::NUM_SERVOS; v++) {
        if (s.servoAct[v] != ServoAct::MOVE) continue;
        if (!servos[v].atTarget()) return StepEnd::NONE;
    }
    return StepEnd::ARRIVED;
}

void AnimationEngine::advance(uint32_t nowMs, StepEnd why) {
    uint8_t from = _step;
    _step = (uint8_t)((_step + 1) % (_prog->stepCount ? _prog->stepCount : 1));
    logEvent(nowMs, why, from, _step);
    _stepStartMs = nowMs;
    _stepEntered = false;
}

// The program halts (stop, master manual): log it if a step was actually
// running, rewind to step 1, and make the next entry log a fresh start.
void AnimationEngine::halt(uint32_t nowMs) {
    if (_stepEntered) logEvent(nowMs, StepEnd::STOPPED, _step, 0);
    _step = 0;
    _stepEntered = false;
    _pendingCause = StepEnd::START;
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
        halt(nowMs);               // restart the program on the next RUN_AUTO
        return;
    }

    // --- stopped, or nothing defined for this station ----------------------
    if (show.state != ANIMCOM_STATE_RUN_AUTO || !_prog || _prog->stepCount == 0) {
        if (show.state != ANIMCOM_STATE_RUN_AUTO) halt(nowMs);
        for (uint8_t v = 0; v < Board::NUM_SERVOS; v++) {
            servos[v].setSlewOverride(0.0f);   // drop any per-step rate
            servos[v].goStartup();
        }
        return;                    // motors left to the idle policy
    }

    // --- running -----------------------------------------------------------
    const AnimStep& s = _prog->steps[_step];

    if (!_stepEntered) {
        if (_pendingCause == StepEnd::START) {
            logEvent(nowMs, StepEnd::START, _step, _step);
            _pendingCause = StepEnd::NONE;
        }
        _stepStartMs = nowMs;
        _stepEntered = true;
        // Deadline is fixed on entry - see arrivalTimeoutMs().
        _stepDeadlineMs = nowMs + arrivalTimeoutMs(s, show.intensity, motors, servos);
        applyStep(s, show.intensity, motors, servos, motorDriven);
    } else {
        // Re-assert continuously: channels are level-driven, and intensity
        // changes from the master take effect mid-step.
        applyStep(s, show.intensity, motors, servos, motorDriven);
        StepEnd why = stepComplete(s, nowMs, motors, servos);
        if (why != StepEnd::NONE) advance(nowMs, why);
    }
}
