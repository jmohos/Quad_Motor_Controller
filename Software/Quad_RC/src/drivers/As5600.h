#pragma once
// =============================================================================
//  As5600.h - AS5600 magnetic encoder on a dedicated I2C bus
//
//  The AS5600 has a fixed I2C address (0x36), which is why the board gives
//  each motor its own bus (motor 1 -> I2C0, motor 2 -> I2C1).
//
//  The chip is absolute over ONE revolution (12-bit, 4096 counts). update()
//  accumulates wraps into a signed multi-turn count, so callers get
//  continuous position across revolutions. That accumulation is only valid
//  while the shaft moves less than half a revolution between samples -
//  at the 200 Hz control rate that means below ~100 rev/s at the sensor,
//  far above anything this machine does.
// =============================================================================
#include <Arduino.h>
#include <Wire.h>

class As5600 {
public:
    static constexpr uint8_t kAddr = 0x36;
    static constexpr int32_t kCountsPerRev = 4096;

    // Brings up the bus and verifies the magnet is present and in range.
    bool begin(TwoWire& wire, uint8_t sda, uint8_t scl, uint32_t hz);

    // Sample the angle; returns false on I2C failure or magnet fault.
    bool update();

    int32_t counts() const  { return _counts; }   // cumulative, signed
    bool    healthy() const { return _healthy; }
    uint8_t status() const  { return _status; }   // raw STATUS register

    // STATUS register bits
    static constexpr uint8_t ST_MAGNET_HIGH = 0x08;   // magnet too strong
    static constexpr uint8_t ST_MAGNET_LOW  = 0x10;   // magnet too weak
    static constexpr uint8_t ST_MAGNET_DET  = 0x20;   // magnet detected

private:
    bool readReg16(uint8_t reg, uint16_t& out);
    bool readReg8(uint8_t reg, uint8_t& out);

    TwoWire* _wire = nullptr;
    int32_t  _counts = 0;      // cumulative counts (multi-turn)
    uint16_t _lastRaw = 0;
    uint8_t  _status = 0;
    bool     _primed = false;
    bool     _healthy = false;

    static constexpr uint8_t REG_STATUS    = 0x0B;
    static constexpr uint8_t REG_RAW_ANGLE = 0x0C;   // 0x0C hi, 0x0D lo
};
