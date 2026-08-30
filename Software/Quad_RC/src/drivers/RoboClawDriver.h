#pragma once
// =============================================================================
//  RoboClawDriver.h - RoboClaw Packet Serial driver (ported from legacy)
//
//  Protocol: [addr][cmd][data...][CRC16 hi][CRC16 lo] -> 0xFF ack for writes;
//  reads return [data...][CRC16] with the CRC covering addr+cmd+data.
//  CRC16 poly 0x1021, init 0x0000 (AnimCom uses the same poly, init 0xFFFF).
//
//  Changes from the legacy driver, for the 5 ms control tick budget:
//    - _flush() drains stale bytes immediately instead of busy-waiting 5 ms
//    - reply timeout comes from Board::ROBOCLAW_REPLY_TIMEOUT_MS (3 ms)
//    - no Serial logging in the driver; callers decide what a failure means
//
//  motorIdx 0 -> RoboClaw M1, motorIdx 1 -> RoboClaw M2.
//  Units: velocity QPPS (quadrature pulses/s), duty -32767..+32767,
//  encoder cumulative signed counts.
// =============================================================================
#include <Arduino.h>

class RoboClawDriver {
public:
    void begin(SerialUART& uart, uint8_t txPin, uint8_t rxPin,
               uint32_t baud, uint8_t addr);

    // Motor output
    bool setVelocity(uint8_t motorIdx, int32_t qpps);
    bool setVelocityBoth(int32_t qpps0, int32_t qpps1);
    bool setDuty(uint8_t motorIdx, int16_t duty);   // bypasses RoboClaw PID
    bool coast(uint8_t motorIdx) { return setDuty(motorIdx, 0); }

    // Encoder feedback
    bool readEncoder(uint8_t motorIdx, int32_t& count);
    bool readSpeed(uint8_t motorIdx, int32_t& qpps);
    bool resetEncoders();
    bool setEncoder(uint8_t motorIdx, int32_t value);

    // Configuration (persists in RoboClaw EEPROM)
    bool setVelocityPID(uint8_t motorIdx, float kp, float ki, float kd,
                        uint32_t maxQPPS);

    // Diagnostics
    uint16_t readStatus(bool& valid);
    uint16_t readMainBatteryMv(bool& valid);
    bool     readVersion(char* buf, uint8_t bufLen);
    uint32_t errorCount() const { return _errCount; }

    // Status register bits (BasicMicro user manual)
    static constexpr uint16_t STATUS_M1_OVERCUR  = 0x0001;
    static constexpr uint16_t STATUS_M2_OVERCUR  = 0x0002;
    static constexpr uint16_t STATUS_ESTOP       = 0x0004;
    static constexpr uint16_t STATUS_TEMP_ERR    = 0x0008;
    static constexpr uint16_t STATUS_TEMP_WARN   = 0x0010;
    static constexpr uint16_t STATUS_MBATT_HIGH  = 0x0040;
    static constexpr uint16_t STATUS_LBATT_HIGH  = 0x0080;
    static constexpr uint16_t STATUS_LBATT_LOW   = 0x0100;
    static constexpr uint16_t STATUS_M1_FAULT    = 0x0200;
    static constexpr uint16_t STATUS_M2_FAULT    = 0x0400;

private:
    HardwareSerial* _uart = nullptr;
    uint8_t  _addr = 0x80;
    uint32_t _errCount = 0;
    uint16_t _crc = 0;

    void _crcReset() { _crc = 0; }
    void _crcUpdate(uint8_t b);
    void _writeByte(uint8_t b);
    void _writeCrc();
    bool _readBytes(uint8_t* buf, uint8_t n);
    bool _readCrcByte(uint8_t& b);
    bool _checkCrc();
    bool _ack();
    void _flush();

    static constexpr uint8_t CMD_GET_ENC1     = 16;
    static constexpr uint8_t CMD_GET_ENC2     = 17;
    static constexpr uint8_t CMD_GET_SPD1     = 18;
    static constexpr uint8_t CMD_GET_SPD2     = 19;
    static constexpr uint8_t CMD_RESET_ENC    = 20;
    static constexpr uint8_t CMD_GET_VER      = 21;
    static constexpr uint8_t CMD_SET_ENC1     = 22;
    static constexpr uint8_t CMD_SET_ENC2     = 23;
    static constexpr uint8_t CMD_GET_BATT     = 24;
    static constexpr uint8_t CMD_SET_VEL_PID1 = 28;
    static constexpr uint8_t CMD_SET_VEL_PID2 = 29;
    static constexpr uint8_t CMD_M1_DUTY      = 32;
    static constexpr uint8_t CMD_M2_DUTY      = 33;
    static constexpr uint8_t CMD_M1_SPEED     = 35;
    static constexpr uint8_t CMD_M2_SPEED     = 36;
    static constexpr uint8_t CMD_M1M2_SPEED   = 37;
    static constexpr uint8_t CMD_GET_STATUS   = 90;
};
