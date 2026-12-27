#include "RoboclawChannel.h"
#include "Homing.h"
#include "../drivers/EstopOutput.h"
#include "../system/Faults.h"
#include "../system/Settings.h"
#include <string.h>

RoboClawDriver   RoboclawChannel::_rc;
RoboclawChannel* RoboclawChannel::_ch[Board::NUM_MOTORS] = {nullptr, nullptr};
bool     RoboclawChannel::_busBegun = false;
uint8_t  RoboclawChannel::_provStep = RoboclawChannel::PROV_VERSION;
uint8_t  RoboclawChannel::_provMotor = 0;
uint8_t  RoboclawChannel::_pidWrites[Board::NUM_MOTORS] = {0, 0};
uint8_t  RoboclawChannel::_pidState[Board::NUM_MOTORS] = {0, 0};
bool     RoboclawChannel::_hold = false;
uint32_t RoboclawChannel::_holdUntilMs = 0;
volatile bool RoboclawChannel::_quietReq = false;
volatile bool RoboclawChannel::_quietAck = false;
bool     RoboclawChannel::_everOnline = false;
bool     RoboclawChannel::_provisioned = false;
bool     RoboclawChannel::_graceRaised = false;
uint32_t RoboclawChannel::_busStartMs = 0;
uint8_t  RoboclawChannel::_consecFails = 0;
bool     RoboclawChannel::_backoff = false;
uint32_t RoboclawChannel::_status = 0;
uint32_t RoboclawChannel::_lastErrStatus = 0;
bool     RoboclawChannel::_statusValid = false;
uint16_t RoboclawChannel::_batt = 0;
bool     RoboclawChannel::_battValid = false;
char     RoboclawChannel::_version[48] = "";

// ~0.3 s of continuous loss (one transaction per tick) before the show
// stops: rides through motor-noise / USB-polling bursts, still faults fast
// on a real cable pull. During a burst the Roboclaw simply continues its
// last speed command, with the hardware limit and E-stop line still armed.
static constexpr uint8_t  kCommFailThreshold = 50;
static constexpr uint32_t kBackoffProbeTicks = 100;   // 0.5 s at 200 Hz
static constexpr uint32_t kBootGraceMs       = 3000;  // Roboclaw power-up window
// Bus silence after a velocity-PID write. Measured on fw 4.4.9: deaf for
// ~130 ms, then a second burst of bad replies ~350-470 ms after the write.
// Writes only happen after someone changes a velocity gain, so be generous.
static constexpr uint32_t kPidWriteHoldMs    = 1000;
static constexpr uint8_t  kPidMaxWrites      = 3;     // per motor per boot

// Roboclaw status bits that mean "stop the show" (FAULT_RC_STATUS).
// Speed/position error bits are deliberately excluded - the Pico runs its
// own POS_RUNAWAY supervision, and those bits nuisance-trip during tuning.
// Warnings (upper bits) never enter this mask: the Roboclaw self-manages
// those and they clear on read.
static constexpr uint32_t kStatusErrMask =
    RoboClawDriver::STATUS_TEMP_ERR       | RoboClawDriver::STATUS_TEMP2_ERR      |
    RoboClawDriver::STATUS_LBATT_HIGH     | RoboClawDriver::STATUS_LBATT_LOW      |
    RoboClawDriver::STATUS_M1_FAULT       | RoboClawDriver::STATUS_M2_FAULT       |
    RoboClawDriver::STATUS_M1_CURRENT_ERR | RoboClawDriver::STATUS_M2_CURRENT_ERR;

// ---------------------------------------------------------------------------
// Per-channel
// ---------------------------------------------------------------------------
RoboclawChannel::RoboclawChannel(uint8_t motorIdx) : _m(motorIdx) {
    _ch[motorIdx] = this;
}

bool RoboclawChannel::motorIsRoboclaw(uint8_t m) {
    return _ch[m] != nullptr &&
           Settings::d.motor[m].motorType == (uint8_t)MotorType::ROBOCLAW;
}

float RoboclawChannel::countsPerDeg() const {
    const MotorSettings& ms = Settings::d.motor[_m];
    float cpd = ((float)ms.countsPerRev * ms.gearRatio) / 360.0f;
    return (cpd != 0.0f) ? cpd : 1.0f;
}

float RoboclawChannel::signf() const {
    return Settings::d.motor[_m].invert ? -1.0f : 1.0f;
}

bool RoboclawChannel::begin() {
    const MotorSettings& ms = Settings::d.motor[_m];
    _posPid.setGains(ms.posKp, ms.posKi, ms.posKd);
    _posPid.setOutputLimit(ms.traverseVelDps);
    _mode = ChannelMode::COAST;
    return true;
}

bool RoboclawChannel::closedLoopOk() const {
    return Settings::d.motor[_m].encoderType != (uint8_t)EncoderType::NONE;
}

void RoboclawChannel::setVelocity(float dps) {
    if (!closedLoopOk()) return;   // would wind the Roboclaw up to full output
    _mode = ChannelMode::VELOCITY;
    _target = dps;
}

void RoboclawChannel::setPosition(float deg) {
    if (!closedLoopOk()) return;   // no reference to servo to
    const MotorSettings& ms = Settings::d.motor[_m];
    if (_mode != ChannelMode::POSITION) _posPid.reset();
    _mode = ChannelMode::POSITION;
    _target = constrain(deg, ms.travelMinDeg, ms.travelMaxDeg);
}

void RoboclawChannel::setDutyPct(float pct) {
    _mode = ChannelMode::DUTY;
    _target = constrain(pct, -100.0f, 100.0f);
}

void RoboclawChannel::stop() {
    if (_mode == ChannelMode::STOP) return;
    _mode = ChannelMode::STOP;
    _target = 0.0f;
}

void RoboclawChannel::coast() {
    if (_mode == ChannelMode::COAST) return;
    _mode = ChannelMode::COAST;
    _target = 0.0f;
}

void RoboclawChannel::zeroHere(float deg) {
    int32_t counts = (int32_t)(deg * countsPerDeg() * signf());
    _rc.setEncoder(_m, counts);
    _counts = counts;
    _posDeg = deg;
    _posPid.reset();
}

void RoboclawChannel::update(float dt) {
    const MotorSettings& ms = Settings::d.motor[_m];

    float cmdDps = 0.0f;
    switch (_mode) {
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
            cmdDps = _posPid.update(_target - _posDeg, dt);
            break;
        }
        case ChannelMode::DUTY: {
            float duty = _target;
            if (_blockSign != 0.0f && duty * _blockSign > 0.0f) duty = 0.0f;
            _outDuty = (int16_t)(duty * 327.67f * signf());
            _outQpps = 0;
            _rampVel = _velDps;   // rejoin ramp from actual speed later
            return;
        }
        case ChannelMode::COAST:
            _outQpps = 0;
            _outDuty = 0;
            _rampVel = _velDps;
            return;
        case ChannelMode::STOP:
        default:
            cmdDps = 0.0f;        // ramp decelerates to zero below
            break;
    }

    // Speed clamp + accel/decel ramp (output-shaft units, both backends).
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

    // Runaway / lost-feedback supervision. The Roboclaw closes the velocity
    // loop from its own encoder, so a missing or reversed encoder makes it
    // wind up to full output on a slow command - this is what stops that.
    //
    // Graded for a position move (FollowMonitor.h): suspended while it is
    // settling, since near the target the loop legitimately commands a creep
    // too small to move the mechanism and holding still there is success,
    // not a stall; and patient further out, where a load that overshot is
    // being worked back. A genuinely stuck axis is still caught, because a
    // large position error produces a large command.
    float posErr = (_mode == ChannelMode::POSITION) ? fabsf(_target - _posDeg) : -1.0f;
    // Homing ends each phase in a stop from the homing speed: OVERSPEED is
    // judged against that speed meanwhile (FollowMonitor.h).
    float homeDps = Homing::driving(_m) ? ms.homeSpeedDps : 0.0f;
    if (ms.encoderType != (uint8_t)EncoderType::NONE) {
        if (_follow.update(_rampVel, _velDps, dt, ms.maxVelDps, posErr, homeDps)) {
            Faults::raise(FAULT_POS_RUNAWAY);
        }
    } else {
        _follow.reset();
    }

    float qpps = _rampVel * countsPerDeg() * signf();
    float lim  = (float)ms.velMaxQpps;
    _outQpps = (int32_t)constrain(qpps, -lim, lim);
    _outDuty = 0;
}

// ---------------------------------------------------------------------------
// Shared bus
// ---------------------------------------------------------------------------
// Bus provisioning, one transaction per control tick: read the firmware
// version, then make sure each Roboclaw motor holds the stored velocity PID.
// Skipping the PID push (the old behavior when the Roboclaw powered up late)
// left the motor running whatever tune the Roboclaw happened to hold.
//
// Gently: a PID write leaves the Roboclaw deaf for ~130 ms and garbled for a
// while after. The old boot wrote both PIDs back to back on every boot, so
// the second write and the next ~20 packets went unanswered (M2's PID was
// never actually pushed), and repeated writes have left the Roboclaw missing
// a packet a second until power-cycled. So the stored values are READ first
// and written only on a mismatch (normally never), the bus stays quiet for
// kPidWriteHoldMs after a write, and the write is then verified by reading
// it back. A value that will not stick is given up on after kPidMaxWrites
// rather than rewritten on every tick.
void RoboclawChannel::provisionStep() {
    if (_provStep == PROV_VERSION) {
        bool ok = _rc.readVersion(_version, sizeof(_version));
        txResult(ok);
        if (ok) { _provStep = PROV_PID; _provMotor = 0; }
        return;
    }

    while (_provMotor < Board::NUM_MOTORS && !motorIsRoboclaw(_provMotor)) _provMotor++;
    if (_provMotor >= Board::NUM_MOTORS) {
        _provStep = PROV_DONE;
        _provisioned = true;
        return;
    }

    const uint8_t m = _provMotor;
    const MotorSettings& ms = Settings::d.motor[m];
    const RoboClawDriver::VelPid want =
        RoboClawDriver::velPidRaw(ms.velKp, ms.velKi, ms.velKd, ms.velMaxQpps);
    RoboClawDriver::VelPid have;
    bool ok = _rc.readVelocityPID(m, have);
    txResult(ok);
    if (!ok) return;                 // ask again next tick

    if (have.p == want.p && have.i == want.i && have.d == want.d && have.qpps == want.qpps) {
        if (_pidState[m] != PID_WRITTEN) _pidState[m] = PID_MATCHED;
        _provMotor++;
        return;
    }
    if (_pidWrites[m] >= kPidMaxWrites) {
        _pidState[m] = PID_WONT_STICK;   // run on what it holds; 'mot' says so
        _provMotor++;
        return;
    }
    _pidWrites[m]++;
    _pidState[m] = PID_WRITTEN;          // provisional until the read-back matches
    txResult(_rc.setVelocityPID(m, ms.velKp, ms.velKi, ms.velKd, ms.velMaxQpps));
    _holdUntilMs = millis() + kPidWriteHoldMs;
    _hold = true;
}

const char* RoboclawChannel::pidStateName(uint8_t m) {
    switch (_pidState[m]) {
        case PID_MATCHED:    return "already set";
        case PID_WRITTEN:    return "written + verified";
        case PID_WONT_STICK: return "WRITE DID NOT STICK";
        default:             return "not checked yet";
    }
}

void RoboclawChannel::beginBus() {
    if (!(motorIsRoboclaw(0) || motorIsRoboclaw(1))) return;   // BTS-only board
    if (!Board::hasRoboclaw()) return;   // no Roboclaw on this board: GPIO8/9 are endstops

    _rc.begin(Serial2, Board::ROBOCLAW_TX, Board::ROBOCLAW_RX,
              Board::ROBOCLAW_BAUD, Settings::d.rcAddr);
    _busBegun = true;
    _busStartMs = millis();

    // One probe now; the PID check runs from serviceBus() a tick at a time.
    if (_rc.readVersion(_version, sizeof(_version))) {
        _everOnline = true;
        _provStep = PROV_PID;
        _provMotor = 0;
    } else {
        // Not answering yet - probably still powering up. No fault yet: the
        // backoff prober keeps looking and the BOOT state waits on
        // busResolved(); the fault raises only if the grace window expires.
        _version[0] = '\0';
        _consecFails = kCommFailThreshold;
        _backoff = true;
    }
}

bool RoboclawChannel::busResolved() {
    if (!_busBegun) return true;   // no Roboclaw configured
    // Answered AND holding the right PIDs - BOOT must not hand a motor to
    // the show on the Roboclaw's leftover tune.
    return (_everOnline && _provisioned) || (millis() - _busStartMs > kBootGraceMs);
}

void RoboclawChannel::txResult(bool ok) {
    if (ok) {
        _consecFails = 0;
        _everOnline = true;
        if (_backoff) {
            _backoff = false;
            Faults::clear(FAULT_RC_COMM);   // latched history stays until ack
            // It may have been power-cycled while silent: re-check the PIDs
            // (reads only, unless one has changed).
            if (_provStep == PROV_DONE) {
                _provStep = PROV_PID;
                _provMotor = 0;
                _provisioned = false;
            }
        }
        return;
    }
    if (_consecFails < 255) _consecFails++;
    if (_consecFails >= kCommFailThreshold && !_backoff) {
        _backoff = true;
        _statusValid = false;
        _battValid = false;
        Faults::raise(FAULT_RC_COMM);
    }
}

void RoboclawChannel::handleStatus(uint32_t status) {
    _status = status;
    _statusValid = true;

    // The Roboclaw reporting E-stop is EXPECTED whenever our own output is
    // holding the line at halt (BOOT, FAULT, stop) - treating that as a fault
    // deadlocks: FAULT holds the line low, which keeps the bit set, which
    // blocks ack. Fault only when we released the line and the Roboclaw
    // still reports E-stop (broken wire, latching config, external source).
    bool estop = (status & RoboClawDriver::STATUS_ESTOP) != 0;
    if (estop && !EstopOutput::halted()) Faults::raise(FAULT_RC_ESTOP);
    else                                 Faults::clear(FAULT_RC_ESTOP);

    // Persistence filter: a single-poll error blip (e.g. a momentary M1
    // driver fault as the hardware limit slams a high-inertia motor to a
    // stop) is recorded for diagnosis but does not stop the show. The
    // critical fault raises only when the same error bit survives two
    // consecutive polls (~1.3 s apart) - a genuine stuck fault always does.
    static uint32_t prevErrBits = 0;
    uint32_t errBits = status & kStatusErrMask;
    if (errBits) _lastErrStatus = status;      // captured even for blips
    if (errBits & prevErrBits) {
        Faults::raise(FAULT_RC_STATUS);
    } else if (!errBits) {
        Faults::clear(FAULT_RC_STATUS);
    }
    prevErrBits = errBits;
}

void RoboclawChannel::serviceBus(uint32_t tick) {
    if (!_busBegun) return;

    // A reboot is coming: this call is between transactions (the last one
    // returned before it), so say so and send nothing more.
    if (_quietReq) { _quietAck = true; return; }

    // Just wrote a PID: the Roboclaw is busy and would not hear us.
    if (_hold) {
        if ((int32_t)(millis() - _holdUntilMs) < 0) return;
        _hold = false;
    }

    // Comm lost: don't burn 3 ms timeouts every tick - probe at 2 Hz until
    // the Roboclaw answers, then resume the normal rotation.
    if (_backoff) {
        // Boot grace expired with no contact yet: now it's a real fault.
        if (!_everOnline && !_graceRaised &&
            millis() - _busStartMs > kBootGraceMs) {
            _graceRaised = true;
            Faults::raise(FAULT_RC_COMM);
        }
        if (tick % kBackoffProbeTicks != 0) return;
        bool valid = false;
        uint32_t st = _rc.readStatus(valid);
        txResult(valid);
        if (valid) handleStatus(st);   // back: provisioning resumes next tick
        return;
    }

    if (!_provisioned) { provisionStep(); return; }

    switch (tick % 8) {
    case 0:   // motor 0 drive
    case 4: { // motor 1 drive
        uint8_t m = (tick % 8 == 0) ? 0 : 1;
        if (!motorIsRoboclaw(m)) break;
        RoboclawChannel* c = _ch[m];
        // Without an encoder the only safe command is duty - a speed command
        // would be regulated against feedback that does not exist.
        if (c->_mode == ChannelMode::COAST || c->_mode == ChannelMode::DUTY ||
            !c->closedLoopOk()) {
            txResult(_rc.setDuty(m, c->_outDuty));
        } else {
            txResult(_rc.setVelocity(m, c->_outQpps));
        }
        break;
    }
    case 2:   // motor 0 encoder
    case 6: { // motor 1 encoder
        uint8_t m = (tick % 8 == 2) ? 0 : 1;
        if (!motorIsRoboclaw(m)) break;
        RoboclawChannel* c = _ch[m];
        int32_t counts = 0;
        bool ok = _rc.readEncoder(m, counts);
        txResult(ok);
        if (ok) {
            c->_counts = counts;
            c->_posDeg = ((float)counts / c->countsPerDeg()) * c->signf();
        }
        break;
    }
    case 3:   // motor 0 speed
    case 7: { // motor 1 speed
        uint8_t m = (tick % 8 == 3) ? 0 : 1;
        if (!motorIsRoboclaw(m)) break;
        RoboclawChannel* c = _ch[m];
        int32_t qpps = 0;
        bool ok = _rc.readSpeed(m, qpps);
        txResult(ok);
        if (ok) c->_velDps = ((float)qpps / c->countsPerDeg()) * c->signf();
        break;
    }
    case 1:   // status register, ~1.5 Hz
        if (tick % 128 == 1) {
            bool valid = false;
            uint32_t st = _rc.readStatus(valid);
            txResult(valid);
            if (valid) handleStatus(st);
        }
        break;
    case 5:   // battery, ~0.4 Hz
        if (tick % 512 == 5) {
            bool valid = false;
            uint16_t mv = _rc.readMainBatteryMv(valid);
            txResult(valid);
            if (valid) { _batt = mv; _battValid = true; }
        }
        break;
    }
}

void RoboclawChannel::quiesceForReboot() {
    if (!_busBegun) return;
    _quietReq = true;
    // Core 1 answers on its next tick (5 ms). If it is wedged, the reboot
    // goes ahead anyway after a short wait - this only makes it gentler.
    const uint32_t t0 = millis();
    while (!_quietAck && millis() - t0 < 25) delay(1);
    // Let the reply to the last packet finish arriving before the reset.
    delay(2);
}

uint32_t RoboclawChannel::errCount() {
    return _rc.errorCount();
}

uint32_t RoboclawChannel::rxBytes() {
    return _rc.rxByteCount();
}

void RoboclawChannel::getVersion(char* buf, uint8_t len) {
    strncpy(buf, _version, len - 1);
    buf[len - 1] = '\0';
}
