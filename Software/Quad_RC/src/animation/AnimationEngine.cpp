#include "AnimationEngine.h"
#include "../comms/AnimComProtocol.h"
#include "../system/Faults.h"
#include "../system/Settings.h"

const StationProgram* AnimationEngine::_prog = nullptr;
uint8_t  AnimationEngine::_step = 0;
uint32_t AnimationEngine::_stepStartMs = 0;
uint32_t AnimationEngine::_stepDeadlineMs = 0;
bool     AnimationEngine::_stepEntered = false;
StepEnd  AnimationEngine::_pendingCause = StepEnd::START;
uint8_t  AnimationEngine::_loopTimeouts = 0;
uint8_t  AnimationEngine::_badLoops = 0;
AnimEvent AnimationEngine::_log[ANIM_LOG_LEN] = {};
AnimationEngine::GaugeTrack AnimationEngine::_gauge[Board::NUM_MOTORS] = {};
uint32_t  AnimationEngine::_logSeq = 0;
uint32_t  AnimationEngine::_reportCount = 0;
uint32_t  AnimationEngine::_reportMs = 0;
uint8_t   AnimationEngine::_reportId = 0;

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

void AnimationEngine::report(uint32_t nowMs, uint8_t event) {
    _reportCount++;
    _reportId = event;
    _reportMs = nowMs;
}

// The step that would have ended a sound is not coming: say so instead. Only
// for a program that reports events at all.
void AnimationEngine::reportHalted(uint32_t nowMs) {
    if (_reportCount && _reportId != ANIMCOM_EVENT_HALTED) report(nowMs, ANIMCOM_EVENT_HALTED);
}

static constexpr uint32_t kArriveMarginMs = 1500;    // added to arrival timeout

void AnimationEngine::begin() {
    _prog = stations_find(Settings::activeStationId());
    reset();
}

void AnimationEngine::reset() {
    // Called on re-entering an operating state, e.g. after a fault took the
    // machine out mid-step: log the interruption so the trace shows it.
    if (_stepEntered) {
        logEvent(millis(), StepEnd::STOPPED, _step, 0);
        reportHalted(millis());
    }
    _step = 0;
    _stepStartMs = millis();
    _stepEntered = false;
    _pendingCause = StepEnd::START;
    _loopTimeouts = 0;
    _badLoops = 0;
}

uint8_t AnimationEngine::defaultIntensity() {
    return _prog ? _prog->defaultIntensity : 100;
}

uint8_t AnimationEngine::offlineIntensity(uint32_t msOffline) {
    if (!_prog || !_prog->offline || _prog->offlineCount == 0) return defaultIntensity();
    uint32_t cycle = 0;
    for (uint8_t i = 0; i < _prog->offlineCount; i++) cycle += _prog->offline[i].ms;
    if (cycle == 0) return _prog->offline[0].intensity;
    uint32_t t = msOffline % cycle;
    for (uint8_t i = 0; i < _prog->offlineCount; i++) {
        if (t < _prog->offline[i].ms) return _prog->offline[i].intensity;
        t -= _prog->offline[i].ms;
    }
    return _prog->offline[_prog->offlineCount - 1].intensity;
}

// Programs give absolute degrees; the installer's travel limits are the
// safety clamp, so a program can never drive a figure past them.
static float clampToTravel(uint8_t m, float deg) {
    const MotorSettings& ms = Settings::d.motor[m];
    return constrain(deg, ms.travelMinDeg, ms.travelMaxDeg);
}

// The value is a percentage of the scale: anything past 100 % pins the
// needle at full scale rather than driving it off the dial. With
// gaugeFromPct set, that value is the bottom of the scale and everything
// below it reads as the bottom too.
static float gaugeValueDeg(const AnimStep& s, uint8_t m, uint8_t intensity) {
    const float from = (s.gaugeFromPct < 100) ? (float)s.gaugeFromPct : 0.0f;
    const float frac = ((float)intensity - from) / (100.0f - from);
    return s.deg[m] * constrain(frac, 0.0f, 1.0f);
}

float AnimationEngine::gaugeTargetDeg(const AnimStep& s, uint8_t m,
                                      uint8_t intensity, uint32_t nowMs) {
    (void)nowMs;
    return clampToTravel(m, gaugeValueDeg(s, m, intensity));
}

// A move is re-planned only when its destination shifts by more than this,
// so a jittery value from the master never sets the needle creeping.
static constexpr float kGaugeDeadbandDeg = 1.0f;

// Close enough: once a move has finished and the needle is within this of
// it, the loop lets go and the motor brakes. Chasing the last degree or two
// through a gearmotor's stiction is what makes a needle hunt and shake, so
// the gauge trades that last bit of pointing accuracy for stillness.
static constexpr float kGaugeRestBandDeg = 2.0f;
// A resting needle wakes for a new move, or if it is pushed this far off.
static constexpr float kGaugeWakeBandDeg = 4.0f;
// Each wobble moves at least this fraction of its window from the last rest
// point (30 % of 15 deg = 4.5 deg at a stop, 9 deg mid-scale), so it always
// shows as movement - well clear of the 2 deg rest band.
static constexpr float kGaugeMinWobbleFrac = 0.3f;

// Small, fast PRNG for the live wobble - looks random, costs nothing.
static uint32_t s_gaugeRng = 0x9E3779B9u;
static float gaugeRand() {                       // uniform -1..1
    s_gaugeRng = s_gaugeRng * 1664525u + 1013904223u;
    return (float)(s_gaugeRng >> 8) * (2.0f / 16777216.0f) - 1.0f;
}

// Start a minimum-jerk move from the planned state (p, v, a) to dest.
// Quintic with zero speed and acceleration at the end: an S-curve that eases
// in and out but FINISHES, so the needle passes through the slow speeds a
// gearmotor cannot do smoothly only briefly, then simply holds.
void AnimationEngine::gaugePlan(GaugeTrack& g, float dest, float vmax, float amax,
                                float minS, uint32_t nowMs) {
    float d   = dest - g.p;
    float ad  = fabsf(d);
    // Long enough that the peak speed (1.875 d/T) and peak acceleration
    // (5.77 d/T^2) stay inside the needle's limits.
    float T = max(minS, max(1.875f * ad / vmax, sqrtf(5.77f * ad / amax)));
    float v0 = g.v, a0 = g.a;
    g.c[0] = g.p;
    g.c[1] = v0;
    g.c[2] = 0.5f * a0;
    g.c[3] = (20.0f * d - 12.0f * v0 * T - 3.0f * a0 * T * T) / (2.0f * T * T * T);
    g.c[4] = (-30.0f * d + 16.0f * v0 * T + 3.0f * a0 * T * T) / (2.0f * T * T * T * T);
    g.c[5] = (12.0f * d - 6.0f * v0 * T - a0 * T * T) / (2.0f * T * T * T * T * T);
    g.dest    = dest;
    g.startMs = nowMs;
    g.durS    = T;
}

// Plan and command one GAUGE motor for this tick.
//
// Each new value becomes one planned move (see gaugePlan), re-planned from
// the current speed if the value changes mid-move. The live wobble is the
// same kind of move: every ~wobbleMs the needle eases to a fresh random
// offset within +-wobbleDeg of the reading and rests there, so it reads as
// a live measurement without ever crawling. Near either stop the window is
// cut at the stop rather than shrunk, so the needle keeps moving even at
// 0 % / 100 % - at 100 % it wobbles from full scale down by wobbleDeg - and
// each pick is a visible step from the last. The motor gets the planned position plus the planned speed as
// feedforward, so it rides the curve rather than chasing it.
void AnimationEngine::driveGauge(const AnimStep& s, uint8_t m, uint8_t intensity,
                                 uint32_t nowMs, float dt, MotorChannel* ch) {
    (void)dt;
    const MotorSettings& ms = Settings::d.motor[m];
    GaugeTrack& g = _gauge[m];
    const float lo = ms.travelMinDeg, hi = ms.travelMaxDeg;
    float vmax = (s.speed[m] > 0.0f) ? s.speed[m] : ms.traverseVelDps;
    if (ms.maxVelDps > 0.0f) vmax = min(vmax, ms.maxVelDps);
    vmax = max(vmax, kMinSpeedDps);
    // Keep the path's acceleration well inside the motor's, so the channel's
    // accel ramp never has to clip it - clipping is a jerk.
    float amax = (ms.accelDps2 > 0.0f) ? 0.7f * ms.accelDps2 : 500.0f;
    float minS = (float)s.smoothMs * 0.001f;
    float value = clampToTravel(m, gaugeValueDeg(s, m, intensity));
    const float amp = fabsf(s.wobbleDeg[m]);

    if (!g.live) {
        // Start from where the needle really is, so entering the show (or
        // recovering from a fault) never snaps it.
        g.p = constrain(ch->positionDeg(), lo, hi);
        g.v = g.a = 0.0f;
        g.offset = 0.0f;
        g.nextWobbleMs = nowMs + s.wobbleMs;
        g.durS = 0.0f;
        g.dest = g.p;
        g.resting = false;
        g.live = true;
        gaugePlan(g, value, vmax, amax, minS, nowMs);
    }

    // Live wobble: pick a new offset now and then (interval jittered +-30 %).
    // The window is +-amp around the reading, cut off at the gauge's stops,
    // so at a stop it is one-sided (100 %: full scale down to full - amp).
    bool wobbleDue = false;
    if (amp > 0.0f && s.wobbleMs > 0 && (int32_t)(nowMs - g.nextWobbleMs) >= 0) {
        const float offLo = max(lo - value, -amp);
        const float offHi = min(hi - value, amp);
        const float span  = offHi - offLo;
        if (span > 0.0f) {
            // A pick too close to where the needle already rests would read as
            // no movement at all: ask again, a few times, for a visible step.
            const float minStep = kGaugeMinWobbleFrac * span;
            float off = offLo;
            for (uint8_t i = 0; i < 4; i++) {
                off = offLo + span * 0.5f * (gaugeRand() + 1.0f);
                if (fabsf(value + off - g.dest) >= minStep) break;
            }
            g.offset = off;
        } else {
            g.offset = 0.0f;
        }
        g.nextWobbleMs = nowMs + (uint32_t)((float)s.wobbleMs * (1.0f + 0.3f * gaugeRand()));
        wobbleDue = true;
    }
    // Clipping at the stops here too: the reading may have moved since the
    // offset was picked.
    float dest = constrain(value + g.offset, lo, hi);

    float pos = ch->positionDeg();
    bool replan = fabsf(dest - g.dest) > kGaugeDeadbandDeg || (wobbleDue && dest != g.dest);
    if (g.resting && !replan && fabsf(pos - g.dest) > kGaugeWakeBandDeg) replan = true;
    if (replan) {
        if (g.resting) {
            // Leave rest from where the needle actually is, at standstill.
            g.p = constrain(pos, lo, hi);
            g.v = g.a = 0.0f;
            g.resting = false;
        }
        gaugePlan(g, dest, vmax, amax, minS, nowMs);
    }
    if (g.resting) {
        ch->coast();   // BTS7960: both low = brake - holds the needle still
        return;
    }

    // Evaluate the plan.
    float t = (float)(nowMs - g.startMs) * 0.001f;
    if (t >= g.durS) {
        g.p = g.dest;
        g.v = g.a = 0.0f;
        if (fabsf(pos - g.dest) <= kGaugeRestBandDeg) {
            g.resting = true;
            ch->coast();
            return;
        }
    } else {
        const float* c = g.c;
        g.p = c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * (c[4] + t * c[5]))));
        g.v = c[1] + t * (2.0f * c[2] + t * (3.0f * c[3] + t * (4.0f * c[4] + t * 5.0f * c[5])));
        g.a = 2.0f * c[2] + t * (6.0f * c[3] + t * (12.0f * c[4] + t * 20.0f * c[5]));
    }

    float target = constrain(g.p, lo, hi);
    float ff = (target == g.p) ? g.v : 0.0f;

    // The position loop only trims around the planned path; give it head
    // room above the path speed to catch up after a disturbance.
    ch->setTraverseSpeed(vmax + 30.0f);
    ch->setPositionTrack(target, ff);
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
                                uint32_t nowMs, float dt, MotorChannel* const* motors,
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

        case AnimAct::GAUGE:
            // Intensity is the reading, so the needle speed is NOT scaled by
            // it - a 0 % value must still move the needle home briskly.
            driveGauge(s, m, intensity, nowMs, dt, ch);
            motorDriven[m] = true;
            break;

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
    if (why == StepEnd::TIMEOUT && _loopTimeouts < 255) _loopTimeouts++;
    // Past the last step, wrap to loopStep: steps before it run only once
    // per show start.
    _step++;
    if (_step >= _prog->stepCount) {
        _step = (_prog->loopStep < _prog->stepCount) ? _prog->loopStep : 0;
        // A loop that needed its timeouts to get round is a show that runs
        // without animating. stallLoops of them in a row: restart.
        if (_prog->stallLoops) {
            _badLoops = _loopTimeouts ? (uint8_t)(_badLoops + 1) : 0;
            if (_badLoops >= _prog->stallLoops) {
                _badLoops = 0;
                Faults::raise(FAULT_SHOW_STALLED);
            }
        }
        _loopTimeouts = 0;
    }
    logEvent(nowMs, why, from, _step);
    _stepStartMs = nowMs;
    _stepEntered = false;
}

// The program halts (stop, master manual): log it if a step was actually
// running, rewind to step 1, and make the next entry log a fresh start.
void AnimationEngine::halt(uint32_t nowMs) {
    if (_stepEntered) {
        logEvent(nowMs, StepEnd::STOPPED, _step, 0);
        reportHalted(nowMs);
    }
    for (GaugeTrack& g : _gauge) g.live = false;
    _step = 0;
    _stepEntered = false;
    _pendingCause = StepEnd::START;
    _loopTimeouts = 0;
    _badLoops = 0;
}

void AnimationEngine::update(float dt, uint32_t nowMs,
                             const AnimShowState& show,
                             MotorChannel* const* motors,
                             ServoChannel* servos, bool* motorDriven) {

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
        if (s.reportEvent) report(nowMs, s.reportEvent);
        for (GaugeTrack& g : _gauge) g.live = false;   // re-seed from the needle
        // Deadline is fixed on entry - see arrivalTimeoutMs().
        _stepDeadlineMs = nowMs + arrivalTimeoutMs(s, show.intensity, motors, servos);
        applyStep(s, show.intensity, nowMs, dt, motors, servos, motorDriven);
    } else {
        // Re-assert continuously: channels are level-driven, and intensity
        // changes from the master take effect mid-step.
        applyStep(s, show.intensity, nowMs, dt, motors, servos, motorDriven);
        StepEnd why = stepComplete(s, nowMs, motors, servos);
        if (why != StepEnd::NONE) advance(nowMs, why);
    }
}
