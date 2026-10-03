#include "As5600.h"

const char* encErrorName(EncError e) {
    switch (e) {
        case EncError::NONE:          return "ok";
        case EncError::NOT_STARTED:   return "NOT STARTED (reboot needed)";
        case EncError::NACK:          return "NACK (no answer at 0x36)";
        case EncError::TIMEOUT:       return "TIMEOUT (bus held)";
        case EncError::SHORT_READ:    return "SHORT READ";
        case EncError::MAGNET_NONE:   return "NO MAGNET";
        case EncError::MAGNET_WEAK:   return "MAGNET TOO WEAK/FAR";
        case EncError::MAGNET_STRONG: return "MAGNET TOO STRONG/CLOSE";
        default:                      return "?";
    }
}

// What an operator should actually go and do about it.
const char* encErrorHint(EncError e) {
    switch (e) {
        case EncError::NONE:
            return "encoder answering normally";
        case EncError::NOT_STARTED:
            return "the encoder was configured after boot, so its I2C bus was "
                   "never brought up - 'cfg save' then reboot to attach it";
        case EncError::NACK:
            return "bus is idle but nothing replies: check the connector is seated, "
                   "that the board has 3V3, and that SDA/SCL are not swapped";
        case EncError::TIMEOUT:
            return "a line is stuck low: check for a short, an unpowered sensor "
                   "clamping the bus, or SDA/SCL wired to the wrong pins";
        case EncError::SHORT_READ:
            return "the chip acknowledges but truncates the reply: suspect noise, "
                   "cable length, or a wrong clock rate";
        case EncError::MAGNET_NONE:
            return "chip is alive and the wiring is fine - no magnet in range at all; "
                   "check the magnet is fitted to the shaft and facing the die";
        case EncError::MAGNET_WEAK:
            return "chip is alive and the wiring is fine - close the air gap "
                   "between magnet and chip (target ~0.5-3 mm)";
        case EncError::MAGNET_STRONG:
            return "chip is alive and the wiring is fine - open the air gap, "
                   "the magnet is too close";
        default:
            return "";
    }
}

void As5600::startBus() {
    _wire->setSDA(_sda);
    _wire->setSCL(_scl);
    _wire->begin();
    _wire->setClock(_hz);
    // Bounds every blocking Wire call, and asks the core to re-init the
    // peripheral on a timeout - which also bit-bangs SCL to free an SDA line
    // a confused slave is holding low.
    _wire->setTimeout(kBusTimeoutMs, true);
    _wire->clearTimeoutFlag();
}

// Both register reads use a repeated start (endTransmission(false)), so a read
// that gives up part way through leaves the master holding the bus with no
// STOP ever issued - every later transaction then inherits the stuck state and
// burns its full timeout. The Wire API cannot emit a bare STOP, so the
// equivalent is to tear the peripheral down and bring it back: end() deinits
// I2C and parks SDA/SCL as inputs, letting the pull-ups return the bus to idle.
//
// That teardown is also the one moment the lines are ours to look at, so it
// doubles as the sample point for the idle-level diagnostic. Driving them as
// INPUT_PULLUP means a disconnected line reads high and a held one reads low,
// which is the difference between "nothing is there" and "something is wrong".
void As5600::releaseBus() {
    _wire->end();

    pinMode(_sda, INPUT_PULLUP);
    pinMode(_scl, INPUT_PULLUP);
    delayMicroseconds(10);          // let the pull-ups settle
    _sdaHigh = (digitalRead(_sda) == HIGH);
    _sclHigh = (digitalRead(_scl) == HIGH);
    _linesSampled = true;

    startBus();
}

// Classify a failed transaction. 'addressed' is true when the chip had already
// acknowledged its address, which means a later failure is not an absence.
void As5600::noteBusError(bool addressed) {
    if (_wire->getTimeoutFlag()) _err = EncError::TIMEOUT;
    else if (addressed)          _err = EncError::SHORT_READ;
    else                         _err = EncError::NACK;
}

bool As5600::readReg8(uint8_t reg, uint8_t& out) {
    _wire->clearTimeoutFlag();
    _wire->beginTransmission(kAddr);
    _wire->write(reg);
    if (_wire->endTransmission(false) != 0) {
        noteBusError(false);
        releaseBus();
        return false;
    }
    if (_wire->requestFrom((uint8_t)kAddr, (uint8_t)1) != 1) {
        noteBusError(true);
        releaseBus();
        return false;
    }
    out = (uint8_t)_wire->read();
    return true;
}

bool As5600::readReg16(uint8_t reg, uint16_t& out) {
    _wire->clearTimeoutFlag();
    _wire->beginTransmission(kAddr);
    _wire->write(reg);
    if (_wire->endTransmission(false) != 0) {
        noteBusError(false);
        releaseBus();
        return false;
    }
    if (_wire->requestFrom((uint8_t)kAddr, (uint8_t)2) != 2) {
        noteBusError(true);
        releaseBus();
        return false;
    }
    uint8_t hi = (uint8_t)_wire->read();
    uint8_t lo = (uint8_t)_wire->read();
    out = (uint16_t)(((uint16_t)hi << 8) | lo) & 0x0FFF;
    return true;
}

bool As5600::begin(TwoWire& wire, uint8_t sda, uint8_t scl, uint32_t hz) {
    _wire = &wire;
    _sda  = sda;
    _scl  = scl;
    _hz   = hz;
    startBus();

    _counts  = 0;
    _primed  = false;
    _healthy = false;
    _statusValid = false;
    _linesSampled = false;
    _okCount = 0;
    _failCount = 0;
    return update();
}

bool As5600::update() {
    // Configured after boot: setup1() already chose this channel's hardware,
    // so there is no bus to talk on until the board restarts. Say so rather
    // than reporting a bus error that would send someone after the wiring.
    if (!_wire) {
        _err = EncError::NOT_STARTED;
        _healthy = false;
        _statusValid = false;
        _failCount++;
        return false;
    }

    if (!readReg8(REG_STATUS, _status)) {
        _statusValid = false;   // _err already set by readReg8
        _healthy = false;
        _failCount++;
        return false;
    }
    _statusValid = true;        // the chip is alive and talking

    // Magnet must be present and within range for the reading to mean anything.
    if (!(_status & ST_MAGNET_DET)) {
        _err = EncError::MAGNET_NONE;
        _healthy = false;
        _failCount++;
        return false;
    }
    // Report the direction of the error, so the hint can say which way to move
    // the magnet. Both bits at once should not happen; treat it as too weak.
    if (_status & (ST_MAGNET_LOW | ST_MAGNET_HIGH)) {
        _err = (_status & ST_MAGNET_LOW) ? EncError::MAGNET_WEAK
                                         : EncError::MAGNET_STRONG;
        _healthy = false;
        _failCount++;
        return false;
    }

    uint16_t raw = 0;
    if (!readReg16(REG_RAW_ANGLE, raw)) {
        _healthy = false;
        _failCount++;
        return false;
    }

    if (!_primed) {
        _lastRaw = raw;
        _primed = true;
    } else {
        // Shortest-path delta, so a wrap across 0/4095 accumulates correctly.
        int32_t delta = (int32_t)raw - (int32_t)_lastRaw;
        if      (delta >  kCountsPerRev / 2) delta -= kCountsPerRev;
        else if (delta < -kCountsPerRev / 2) delta += kCountsPerRev;
        _counts += delta;
        _lastRaw = raw;
    }

    _err = EncError::NONE;
    _healthy = true;
    _okCount++;
    return true;
}
