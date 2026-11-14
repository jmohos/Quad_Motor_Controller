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
//
//  A MISSING OR BROKEN ENCODER MUST NOT STALL THE CONTROL LOOP. Wire's calls
//  are blocking, and the Arduino default is a one-second ceiling (Stream sets
//  _timeout = 1000), so a bus held low by a half-connected sensor would park
//  core 1 for ~2 s per sample - long past the watchdog's 250 ms stall limit,
//  which resets the board, which re-runs bring-up into the same dead bus. The
//  symptom is a controller that looks dead rather than one that faults. begin()
//  therefore pins the timeout to kBusTimeoutMs, and every read releases the bus
//  on the way out so a half-finished transaction cannot latch the fault in.
//
//  "ENCODER M1" on its own does not tell an operator which of the three very
//  different jobs to do (plug the connector in / fix the wiring / move the
//  magnet), so the driver keeps WHY the last sample failed - a NACK, a stuck
//  bus, or a magnet the chip itself is complaining about - plus the idle
//  SDA/SCL levels, which separate "nothing connected" from "line held low"
//  without needing a scope.
// =============================================================================
#include <Arduino.h>
#include <Wire.h>

// Why the last sample failed. Ordered roughly outermost-cause first: a bus
// that never carried the transaction, then one that did but reported a bad
// magnet.
enum class EncError : uint8_t {
    NONE = 0,       // last sample succeeded
    NOT_STARTED,    // begin() never ran: encoder configured after boot
    NACK,           // addressed, nothing acknowledged - bus idle but empty
    TIMEOUT,        // transaction never completed - bus held low
    SHORT_READ,     // acknowledged, then returned fewer bytes than asked
    MAGNET_NONE,    // STATUS: MD clear - chip sees no magnet at all
    MAGNET_WEAK,    // STATUS: ML - magnet too far from the die
    MAGNET_STRONG,  // STATUS: MH - magnet too close
};

const char* encErrorName(EncError e);
const char* encErrorHint(EncError e);

class As5600 {
public:
    static constexpr uint8_t kAddr = 0x36;
    static constexpr int32_t kCountsPerRev = 4096;

    // Per-transaction I2C ceiling. Two reads per update() must stay well
    // inside one 5 ms control tick, so the loop degrades rather than stalls.
    static constexpr uint32_t kBusTimeoutMs = 3;

    // Brings up the bus and verifies the magnet is present and in range.
    bool begin(TwoWire& wire, uint8_t sda, uint8_t scl, uint32_t hz);

    // Sample the angle; returns false on I2C failure or magnet fault.
    bool update();

    int32_t counts() const  { return _counts; }   // cumulative, signed
    // The chip's own angle, 0..4095, as of the last good sample. Unlike
    // counts() it survives a power cycle, which is what a stored zero uses.
    uint16_t rawAngle() const { return _lastRaw; }
    bool    primed() const  { return _primed; }   // rawAngle() is a real sample
    bool    healthy() const { return _healthy; }
    uint8_t status() const  { return _status; }   // raw STATUS register

    // --- diagnostics (read by the console through SharedState) --------------
    EncError lastError() const   { return _err; }
    bool     statusValid() const { return _statusValid; }   // STATUS ever read
    uint32_t okCount() const     { return _okCount; }
    uint32_t failCount() const   { return _failCount; }
    // Idle line levels, sampled with pull-ups while the bus was torn down
    // after a failure. Both high = lines free (so: nothing answering).
    // Either low = something is holding it (unpowered sensor, short, swap).
    bool     sdaHigh() const { return _sdaHigh; }
    bool     sclHigh() const { return _sclHigh; }
    bool     linesSampled() const { return _linesSampled; }

    // STATUS register bits
    static constexpr uint8_t ST_MAGNET_HIGH = 0x08;   // magnet too strong
    static constexpr uint8_t ST_MAGNET_LOW  = 0x10;   // magnet too weak
    static constexpr uint8_t ST_MAGNET_DET  = 0x20;   // magnet detected

private:
    bool readReg16(uint8_t reg, uint16_t& out);
    bool readReg8(uint8_t reg, uint8_t& out);
    void startBus();
    void releaseBus();
    void noteBusError(bool addressed);

    TwoWire* _wire = nullptr;
    uint8_t  _sda = 0;
    uint8_t  _scl = 0;
    uint32_t _hz = 400000;
    int32_t  _counts = 0;      // cumulative counts (multi-turn)
    uint16_t _lastRaw = 0;
    uint8_t  _status = 0;
    bool     _primed = false;
    bool     _healthy = false;

    EncError _err = EncError::NONE;
    bool     _statusValid = false;
    uint32_t _okCount = 0;
    uint32_t _failCount = 0;
    bool     _sdaHigh = true;
    bool     _sclHigh = true;
    bool     _linesSampled = false;

    static constexpr uint8_t REG_STATUS    = 0x0B;
    static constexpr uint8_t REG_RAW_ANGLE = 0x0C;   // 0x0C hi, 0x0D lo
};
