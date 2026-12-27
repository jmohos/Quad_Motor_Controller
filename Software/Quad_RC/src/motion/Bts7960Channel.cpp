#include "Bts7960Channel.h"
#include "Homing.h"
#include "../board/Board.h"
#include "../system/Faults.h"
#include "../system/Settings.h"

// Consecutive I2C/magnet failures before the encoder is declared faulty -
// same noise-tolerance reasoning as the Roboclaw bus supervision.
static constexpr uint8_t kEncFailThreshold = 20;   // 0.1 s at 200 Hz

// Once the encoder is declared faulty, stop asking every tick. A dead sensor
// costs a full bus timeout per attempt (As5600::kBusTimeoutMs, twice), and at
// 200 Hz that is a standing tax on the control loop for a reading nobody can
// use - the axis is already faulted and refusing motion. Retrying at 10 Hz
// still picks a reconnected encoder up within a tick or two of an operator
// seating the plug.
static constexpr uint32_t kEncRetryMs = 100;

// Measured velocity low-pass. One AS5600 count at 200 Hz is a coarse
// quantum, so differentiating raw position is noisy; this smooths it
// without adding meaningful lag at show speeds.
static constexpr float kVelFilterAlpha = 0.15f;

bool Bts7960Channel::hasEncoder() const {
    return Settings::d.motor[_m].encoderType == (uint8_t)EncoderType::AS5600;
}

float Bts7960Channel::countsPerDeg() const {
    const MotorSettings& ms = Settings::d.motor[_m];
    float cpd = ((float)ms.countsPerRev * ms.gearRatio) / 360.0f;
    return (cpd != 0.0f) ? cpd : 1.0f;
}

float Bts7960Channel::signf() const {
    return Settings::d.motor[_m].invert ? -1.0f : 1.0f;
}

// Feedback carries the command inversion too - 'invert' redefines forward for
// the whole channel - and then encInvert flips the encoder alone, which is how
// a motor wired backwards relative to its AS5600 is corrected. The AS5600 is
// I2C, so unlike a quadrature encoder there are no A/B leads to swap: without
// this the only remedy would be rewiring the motor.
float Bts7960Channel::fbSignf() const {
    float s = signf();
    return Settings::d.motor[_m].encInvert ? -s : s;
}

bool Bts7960Channel::begin() {
    const MotorSettings& ms = Settings::d.motor[_m];

    _drv.begin(Board::BTS_PWM_FWD[_m], Board::BTS_PWM_REV[_m]);
    _drv.setDutyPct(0.0f);

    _velPid.setGains(ms.velKp, ms.velKi, ms.velKd);
    _velPid.setOutputLimit(100.0f);          // duty percent
    _posPid.setGains(ms.posKp, ms.posKi, ms.posKd);
    _posPid.setOutputLimit(ms.traverseVelDps);

    if (hasEncoder()) {
        _encOk = _enc.begin(_m == 0 ? Wire : Wire1,
                            Board::AS5600_SDA[_m], Board::AS5600_SCL[_m],
                            Board::AS5600_I2C_HZ);
        if (!_encOk) Faults::raise((FaultBit)(FAULT_AS5600_M1 + _m));
        _zeroCounts = _enc.counts();
        _bootZeroPending = Settings::d.zeroSet[_m] != 0;
    } else {
        _encOk = true;   // nothing to be unhealthy about
    }

    _begun = true;
    _mode = ChannelMode::COAST;
    return _encOk;
}

void Bts7960Channel::setVelocity(float dps) {
    _mode = ChannelMode::VELOCITY;
    _target = dps;
}

void Bts7960Channel::setPosition(float deg) {
    if (!hasEncoder()) return;   // no reference to servo to - refuse
    const MotorSettings& ms = Settings::d.motor[_m];
    if (_mode != ChannelMode::POSITION) _posPid.reset();
    _mode = ChannelMode::POSITION;
    _target = constrain(deg, ms.travelMinDeg, ms.travelMaxDeg);
    _ffDps = 0.0f;
}

void Bts7960Channel::setPositionTrack(float deg, float ffDps) {
    setPosition(deg);
    if (_mode == ChannelMode::POSITION) _ffDps = ffDps;
}

void Bts7960Channel::setDutyPct(float pct) {
    _mode = ChannelMode::DUTY;
    _target = constrain(pct, -100.0f, 100.0f);
}

void Bts7960Channel::stop() {
    if (_mode == ChannelMode::STOP) return;
    _mode = ChannelMode::STOP;
    _target = 0.0f;
}

void Bts7960Channel::coast() {
    if (_mode == ChannelMode::COAST) return;
    _mode = ChannelMode::COAST;
    _target = 0.0f;
}

void Bts7960Channel::zeroHere(float deg) {
    _zeroCounts = _enc.counts() - (int32_t)(deg * countsPerDeg() * fbSignf());
    _posDeg = deg;
    _posPid.reset();
    _velPid.reset();
}

// The AS5600 repeats every encoder turn, so the angle alone fixes position
// only to within one turn of output travel (360 / gearratio deg). Of the
// positions it could be, take the one nearest the middle of travelmin..max -
// right for any axis whose travel is under a turn, which is the case this is
// for. An axis that runs many turns (a belt track) must home instead.
bool Bts7960Channel::applyStoredZero() {
    if (!hasEncoder() || !_enc.primed() || !Settings::d.zeroSet[_m]) return false;
    const MotorSettings& ms = Settings::d.motor[_m];
    const int32_t rev = As5600::kCountsPerRev;

    int32_t delta = ((int32_t)_enc.rawAngle() - Settings::d.zeroRaw[_m]) % rev;
    if (delta < 0) delta += rev;
    float cpd    = countsPerDeg();
    float period = (float)rev / cpd;            // output deg per encoder turn
    float deg    = (float)delta * fbSignf() / cpd;
    float mid    = 0.5f * (ms.travelMinDeg + ms.travelMaxDeg);
    deg -= roundf((deg - mid) / period) * period;

    zeroHere(deg);
    _encResync = true;   // the reference jumped: not a velocity
    return true;
}

void Bts7960Channel::update(float dt) {
    if (!_begun) return;
    const MotorSettings& ms = Settings::d.motor[_m];

    // --- feedback -----------------------------------------------------------
    // A fault bit must not outlive the configuration that raised it. The block
    // below is the ONLY place FAULT_AS5600_Mx is ever cleared, and it does not
    // run without an encoder - so turning the encoder off while the fault was
    // active (cfg set mN.enc none, to limp along open loop) used to strand the
    // bit ACTIVE forever: nothing polls, nothing clears, canAcknowledge()
    // refuses, and the board sits locked out of FAULT until a reboot happens to
    // wash it out. An unconfigured encoder has nothing to be unhealthy about.
    if (!hasEncoder()) {
        if (!_encOk) {
            _encOk = true;
            _encFails = 0;
            _encResync = true;   // start clean if an encoder is configured again
            Faults::clear((FaultBit)(FAULT_AS5600_M1 + _m));
        }
    }
    // While the encoder is healthy (and through the failure run that declares
    // it faulty) this samples every tick, so a real fault is caught inside
    // kEncFailThreshold. Only once faulty does it back off to kEncRetryMs.
    else if (_encOk || millis() - _encLastTryMs >= kEncRetryMs) {
        _encLastTryMs = millis();
        float prevPos = _posDeg;
        if (_enc.update()) {
            _encFails = 0;
            if (!_encOk) {
                _encOk = true;
                Faults::clear((FaultBit)(FAULT_AS5600_M1 + _m));
            }
            _posDeg = ((float)(_enc.counts() - _zeroCounts) / countsPerDeg()) * fbSignf();
            if (_bootZeroPending) {
                _bootZeroPending = false;
                applyStoredZero();
            }
            // After a backed-off gap the previous sample is many ticks old, so
            // differentiating against dt would invent a huge velocity (and a
            // matching PID kick) on the recovery tick. Re-prime instead.
            if (_encResync) {
                _encResync = false;
            } else {
                float raw = (dt > 0.0f) ? (_posDeg - prevPos) / dt : 0.0f;
                _velDps += kVelFilterAlpha * (raw - _velDps);
            }
        } else {
            _encResync = true;
            if (_encFails < 255 && ++_encFails >= kEncFailThreshold && _encOk) {
                _encOk = false;
                Faults::raise((FaultBit)(FAULT_AS5600_M1 + _m));
            }
        }
    }

    // --- control ------------------------------------------------------------
    float duty = 0.0f;
    float cmdDps = 0.0f;
    bool  closedLoop = hasEncoder();

    switch (_mode) {
        case ChannelMode::DUTY: {
            float d = _target;
            if (_blockSign != 0.0f && d * _blockSign > 0.0f) d = 0.0f;
            _drv.setDutyPct(d * signf());
            _outDuty = d;
            _rampVel = _velDps;          // ramp rejoins from actual speed
            _velPid.reset();
            return;
        }

        case ChannelMode::COAST:
            // NOTE: both PWM lines low is a BRAKE on this wiring (the module
            // enables are not routed to the MCU) - true freewheeling is not
            // achievable with the BTS7960 backend.
            _drv.setDutyPct(0.0f);
            _outDuty = 0.0f;
            _rampVel = _velDps;
            _velPid.reset();
            return;

        case ChannelMode::VELOCITY:
            cmdDps = _target;
            break;

        case ChannelMode::POSITION: {
            float trav = (_traverseOverride > 0.0f) ? _traverseOverride : ms.traverseVelDps;
            // The clamp below caps at maxvel; the PID must know its true
            // ceiling or its anti-windup thinks it has headroom it hasn't.
            if (ms.maxVelDps > 0.0f) trav = min(trav, ms.maxVelDps);
            _posPid.setGains(ms.posKp, ms.posKi, ms.posKd);
            _posPid.setOutputLimit(trav);
            cmdDps = _posPid.update(_target - _posDeg, dt) + _ffDps;
            break;
        }

        case ChannelMode::STOP:
        default:
            cmdDps = 0.0f;
            break;
    }

    // Shared shaping: clamp then accel-ramp, same semantics as the Roboclaw
    // backend so tuning language is identical across personalities.
    if (ms.maxVelDps > 0.0f) cmdDps = constrain(cmdDps, -ms.maxVelDps, ms.maxVelDps);
    if (ms.accelDps2 > 0.0f) {
        float dv = ms.accelDps2 * dt;
        if      (_rampVel < cmdDps) _rampVel = min(_rampVel + dv, cmdDps);
        else                        _rampVel = max(_rampVel - dv, cmdDps);
    } else {
        _rampVel = cmdDps;
    }

    // Endstop interlock: never drive further into a switch that is made.
    if (_blockSign != 0.0f && _rampVel * _blockSign > 0.0f) _rampVel = 0.0f;

    // Runaway / lost-feedback supervision (see RoboclawChannel for why).
    // A position move passes its error so a settling or overshooting axis
    // gets the monitor's position-move grading (FollowMonitor.h).
    float posErr = (_mode == ChannelMode::POSITION) ? fabsf(_target - _posDeg) : -1.0f;
    // Homing ends each phase in a stop from the homing speed: OVERSPEED is
    // judged against that speed meanwhile (FollowMonitor.h).
    float homeDps = Homing::driving(_m) ? ms.homeSpeedDps : 0.0f;
    if (closedLoop) {
        if (_follow.update(_rampVel, _velDps, dt, ms.maxVelDps, posErr, homeDps)) {
            Faults::raise(FAULT_POS_RUNAWAY);
        }
    } else {
        _follow.reset();
    }

    if (closedLoop) {
        _velPid.setGains(ms.velKp, ms.velKi, ms.velKd);
        _velPid.setOutputLimit(100.0f);
        duty = _velPid.update(_rampVel - _velDps, dt);
        // Friction compensation: a fixed push along the commanded motion
        // carries the motor through its breakaway friction, so the PI only
        // trims. Blended in over the first few deg/s so a hold at zero
        // speed does not chatter between +f and -f.
        if (Settings::d.frictionPct[_m] > 0) {
            static constexpr float kFricBlendDps = 4.0f;
            duty += (float)Settings::d.frictionPct[_m] *
                    constrain(_rampVel / kFricBlendDps, -1.0f, 1.0f);
            duty = constrain(duty, -100.0f, 100.0f);
        }
    } else {
        // Open loop: best-effort mapping of the ramped speed request to duty.
        float span = (ms.maxVelDps > 0.0f) ? ms.maxVelDps : 1.0f;
        duty = constrain((_rampVel / span) * 100.0f, -100.0f, 100.0f);
    }

    _outDuty = duty;
    _drv.setDutyPct(duty * signf());
}
