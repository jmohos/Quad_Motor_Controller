#include "As5600.h"

bool As5600::readReg8(uint8_t reg, uint8_t& out) {
    _wire->beginTransmission(kAddr);
    _wire->write(reg);
    if (_wire->endTransmission(false) != 0) return false;
    if (_wire->requestFrom((uint8_t)kAddr, (uint8_t)1) != 1) return false;
    out = (uint8_t)_wire->read();
    return true;
}

bool As5600::readReg16(uint8_t reg, uint16_t& out) {
    _wire->beginTransmission(kAddr);
    _wire->write(reg);
    if (_wire->endTransmission(false) != 0) return false;
    if (_wire->requestFrom((uint8_t)kAddr, (uint8_t)2) != 2) return false;
    uint8_t hi = (uint8_t)_wire->read();
    uint8_t lo = (uint8_t)_wire->read();
    out = (uint16_t)(((uint16_t)hi << 8) | lo) & 0x0FFF;
    return true;
}

bool As5600::begin(TwoWire& wire, uint8_t sda, uint8_t scl, uint32_t hz) {
    _wire = &wire;
    _wire->setSDA(sda);
    _wire->setSCL(scl);
    _wire->begin();
    _wire->setClock(hz);

    _counts  = 0;
    _primed  = false;
    _healthy = false;
    return update();
}

bool As5600::update() {
    if (!_wire) return false;

    if (!readReg8(REG_STATUS, _status)) { _healthy = false; return false; }
    // Magnet must be present and within range for the reading to mean anything.
    if (!(_status & ST_MAGNET_DET) || (_status & (ST_MAGNET_LOW | ST_MAGNET_HIGH))) {
        _healthy = false;
        return false;
    }

    uint16_t raw = 0;
    if (!readReg16(REG_RAW_ANGLE, raw)) { _healthy = false; return false; }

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

    _healthy = true;
    return true;
}
