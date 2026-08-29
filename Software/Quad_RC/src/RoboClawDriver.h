#pragma once
// =============================================================================
//  RoboClawDriver.h — RoboClaw 2x30A Packet Serial driver (RP2040)
//
//  Implements the RoboClaw Packet Serial protocol directly — no external
//  library required.
//
//  PACKET SERIAL PROTOCOL:
//    Write command:
//      Send:    [addr] [cmd] [data bytes...] [CRC16_hi] [CRC16_lo]
//      Receive: 0xFF (ACK byte)
//      CRC16 covers ALL sent bytes: addr + cmd + data.
//
//    Read command:
//      Send:    [addr] [cmd]
//      Receive: [data bytes...] [CRC16_hi] [CRC16_lo]
//      CRC16 covers addr + cmd + received data (track from the start of send).
//
//  CRC16: polynomial 0x1021, initial value 0x0000.
//  (Same polynomial as AnimCom but different initial value — AnimCom starts at 0xFFFF.)
//
//  MOTOR INDEX CONVENTION:
//    motorIdx = 0 → RoboClaw M1
//    motorIdx = 1 → RoboClaw M2
//
//  UNITS:
//    velocity: QPPS (Quadrature Pulses Per Second = encoder edges per second)
//    duty:     -32767 to +32767 (signed, raw PWM, bypasses RoboClaw PID)
//    encoder:  cumulative signed count since last resetEncoders()
//
//  STATUS REGISTER BITS (readStatus()):
//    Bit 0  — Normal / E-Stop
//    Bit 1  — M1 Over-current warning
//    Bit 2  — M2 Over-current warning
//    Bit 3  — E-Stop active
//    Bit 4  — Temperature error (>85°C)
//    Bit 5  — Temperature warning (>70°C)
//    Bit 6  — Main battery high error
//    Bit 7  — Logic battery high error
//    Bit 8  — Logic battery low error
//    Bit 9  — M1 driver fault
//    Bit 10 — M2 driver fault
//    Bit 11 — Main battery high warning
//    Bit 12 — Main battery low warning
// =============================================================================
#include <Arduino.h>
#include "Config.h"

class RoboClawDriver {
public:
    // Call once in setup(). uart: the UART1 driver instance for UART1 (Serial2 on RP2040).
    void begin(SerialUART& uart, uint32_t baud, uint8_t addr);

    // ---------------------------------------------------------------------------
    // Motor output — closed-loop velocity (requires RoboClaw velocity PID)
    // ---------------------------------------------------------------------------

    // Drive one motor at signed QPPS.  Positive = forward, negative = reverse.
    bool setVelocity(uint8_t motorIdx, int32_t qpps);

    // Drive both motors simultaneously.
    bool setVelocityBoth(int32_t qpps0, int32_t qpps1);

    // ---------------------------------------------------------------------------
    // Motor output — open-loop PWM (bypasses RoboClaw PID; used for homing/manual)
    // ---------------------------------------------------------------------------

    // Signed duty: -32767 (full reverse) to +32767 (full forward).  0 = stop (braked).
    bool setDuty(uint8_t motorIdx, int16_t duty);

    // Coast (remove drive) from one motor.
    bool coast(uint8_t motorIdx);

    // Coast both motors.
    bool coastBoth();

    // ---------------------------------------------------------------------------
    // Encoder feedback
    // ---------------------------------------------------------------------------

    // Read cumulative signed encoder count.  Negative means reverse rotation.
    bool readEncoder(uint8_t motorIdx, int32_t& count);

    // Read current signed velocity in QPPS.
    bool readSpeed(uint8_t motorIdx, int32_t& qpps);

    // Reset both encoder counters to 0.
    bool resetEncoders();

    // Preset one motor's encoder to a specific count (e.g. after homing).
    bool setEncoder(uint8_t motorIdx, int32_t value);

    // ---------------------------------------------------------------------------
    // RoboClaw configuration (persistent — written to RoboClaw EEPROM)
    // ---------------------------------------------------------------------------

    // Push velocity PID constants to RoboClaw for one motor.
    // kp, ki, kd: PID gains.
    // maxQPPS: motor free-run speed in QPPS — used by RoboClaw to scale duty output.
    // Call after begin() and after any gain change from NVM.
    bool setVelocityPID(uint8_t motorIdx, float kp, float ki, float kd, uint32_t maxQPPS);

    // ---------------------------------------------------------------------------
    // Diagnostics
    // ---------------------------------------------------------------------------

    // Read 16-bit status register.  Returns 0 on comms failure (sets valid=false).
    uint16_t readStatus(bool& valid);

    // Read main battery voltage in millivolts (range ~6 V – 34 V).
    uint16_t readMainBatteryMv(bool& valid);

    // Read firmware version string (null-terminated).
    bool readVersion(char* buf, uint8_t bufLen);

    bool     lastCommandOk() const { return _lastOk; }
    uint32_t errorCount()    const { return _errCount; }
    void     clearErrors()         { _errCount = 0; }

    // Commonly tested status bits.
    static constexpr uint16_t STATUS_NORMAL     = 0x0000;
    static constexpr uint16_t STATUS_M1_OVERCUR = 0x0001;
    static constexpr uint16_t STATUS_M2_OVERCUR = 0x0002;
    static constexpr uint16_t STATUS_ESTOP      = 0x0004;
    static constexpr uint16_t STATUS_TEMP_ERR   = 0x0008;
    static constexpr uint16_t STATUS_TEMP_WARN  = 0x0010;
    static constexpr uint16_t STATUS_M1_FAULT   = 0x0200;
    static constexpr uint16_t STATUS_M2_FAULT   = 0x0400;

private:
    HardwareSerial* _uart     = nullptr;
    uint8_t         _addr     = 0x80;
    bool            _lastOk   = true;
    uint32_t        _errCount = 0;

    // Shared CRC accumulator — reset before each transaction.
    uint16_t _crc = 0;
    void     _crcReset()              { _crc = 0; }
    void     _crcUpdate(uint8_t b);

    // Write one byte through UART and update the running CRC.
    void _writeByte(uint8_t b);

    // Append the current CRC as two bytes (hi then lo).
    void _writeCrc();

    // Read exactly n bytes into buf; returns false on timeout.
    bool _readBytes(uint8_t* buf, uint8_t n);

    // Read one byte; update running CRC; return false on timeout.
    bool _readCrcByte(uint8_t& b);

    // After reading all response data, read and verify the trailing CRC.
    bool _checkCrc();

    // Flush stale receive bytes before issuing a new command.
    void _flush();

    // Read the 0xFF ACK after a write command.  Returns false if not received.
    bool _ack();

    // RoboClaw Packet Serial command codes (from BasicMicro datasheet).
    static constexpr uint8_t CMD_GET_ENC1    = 16;   // Read M1 encoder count
    static constexpr uint8_t CMD_GET_ENC2    = 17;   // Read M2 encoder count
    static constexpr uint8_t CMD_GET_SPD1    = 18;   // Read M1 speed QPPS
    static constexpr uint8_t CMD_GET_SPD2    = 19;   // Read M2 speed QPPS
    static constexpr uint8_t CMD_RESET_ENC   = 20;   // Reset both encoder counters
    static constexpr uint8_t CMD_GET_VER     = 21;   // Read firmware version string
    static constexpr uint8_t CMD_SET_ENC1    = 22;   // Set M1 encoder count
    static constexpr uint8_t CMD_SET_ENC2    = 23;   // Set M2 encoder count
    static constexpr uint8_t CMD_GET_BATT    = 24;   // Read main battery voltage
    static constexpr uint8_t CMD_SET_VEL_PID1= 28;   // Set M1 velocity PID constants
    static constexpr uint8_t CMD_SET_VEL_PID2= 29;   // Set M2 velocity PID constants
    static constexpr uint8_t CMD_M1_DUTY     = 32;   // Drive M1 with signed duty
    static constexpr uint8_t CMD_M2_DUTY     = 33;   // Drive M2 with signed duty
    static constexpr uint8_t CMD_M1_SPEED    = 35;   // Drive M1 with signed speed
    static constexpr uint8_t CMD_M2_SPEED    = 36;   // Drive M2 with signed speed
    static constexpr uint8_t CMD_M1M2_SPEED  = 37;   // Drive M1 and M2 with signed speed
    static constexpr uint8_t CMD_GET_STATUS  = 90;   // Read status register
};
