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

    // Configuration. A write leaves the Roboclaw deaf for ~130 ms and garbled for
    // a while after (fw 4.4.9), and repeated writes have left it missing a
    // packet a second until power-cycled - so callers read first,
    // write only on a mismatch, and stay off the bus for a while after.
    bool setVelocityPID(uint8_t motorIdx, float kp, float ki, float kd,
                        uint32_t maxQPPS);
    struct VelPid { uint32_t p, i, d, qpps; };      // wire fixed point (x65536)
    static VelPid velPidRaw(float kp, float ki, float kd, uint32_t qpps);
    bool readVelocityPID(uint8_t motorIdx, VelPid& out);

    // Diagnostics
    uint32_t readStatus(bool& valid);   // cmd 90: 32-bit unit status (fw 4.x)
    uint16_t readMainBatteryMv(bool& valid);
    bool     readVersion(char* buf, uint8_t bufLen);
    uint32_t errorCount() const { return _errCount; }

    // Bytes seen on RX since boot (reply bytes plus anything drained as
    // stale). Distinguishes a dead/miswired line or wrong Roboclaw mode
    // (stays 0) from a live but garbled link - wrong baud, noise - which
    // still accumulates bytes while transactions fail.
    uint32_t rxByteCount() const { return _rxBytes; }

    // Before begin(): hold the TX pin at the UART idle level (high) so the
    // Roboclaw does not sit in a line break while the rest of boot runs.
    static void holdIdle(uint8_t txPin);

    // The first few failed transactions since begin(), for boot diagnosis.
    enum : uint8_t { FAIL_NONE = 0, FAIL_NO_REPLY, FAIL_SHORT, FAIL_CRC, FAIL_NAK };
    struct FailRecord {
        uint32_t ms;      // since begin()
        uint8_t  cmd;     // Roboclaw command number
        uint8_t  kind;    // FAIL_*
        uint8_t  rx;      // reply bytes received before it failed
        uint8_t  extra;   // FAIL_NAK: the byte received; else stale bytes drained first
    };
    static constexpr uint8_t FAIL_LOG_LEN = 8;
    uint8_t failLog(const FailRecord*& recs) const;   // returns how many
    static const char* failKindName(uint8_t kind);

    // Unit status bits (cmd 90) - transcribed from the user manual p.76
    // table, NOT the generic layout. Semantics from the same page: warning
    // flags AND the E-Stop bit clear automatically when read; other error
    // flags persist (nominally until reset - M1/M2 driver faults have been
    // observed to self-clear when the bridge recovers).
    static constexpr uint32_t STATUS_ESTOP           = 0x00000001;  // clears on read
    static constexpr uint32_t STATUS_TEMP_ERR        = 0x00000002;
    static constexpr uint32_t STATUS_TEMP2_ERR       = 0x00000004;
    static constexpr uint32_t STATUS_LBATT_HIGH      = 0x00000010;
    static constexpr uint32_t STATUS_LBATT_LOW       = 0x00000020;
    static constexpr uint32_t STATUS_M1_FAULT        = 0x00000040;
    static constexpr uint32_t STATUS_M2_FAULT        = 0x00000080;
    static constexpr uint32_t STATUS_M1_SPEED_ERR    = 0x00000100;
    static constexpr uint32_t STATUS_M2_SPEED_ERR    = 0x00000200;
    static constexpr uint32_t STATUS_M1_POS_ERR      = 0x00000400;
    static constexpr uint32_t STATUS_M2_POS_ERR      = 0x00000800;
    static constexpr uint32_t STATUS_M1_CURRENT_ERR  = 0x00001000;
    static constexpr uint32_t STATUS_M2_CURRENT_ERR  = 0x00002000;
    static constexpr uint32_t STATUS_M1_OVERCUR_WARN = 0x00010000;
    static constexpr uint32_t STATUS_M2_OVERCUR_WARN = 0x00020000;
    static constexpr uint32_t STATUS_MBATT_HIGH_WARN = 0x00040000;
    static constexpr uint32_t STATUS_MBATT_LOW_WARN  = 0x00080000;
    static constexpr uint32_t STATUS_TEMP_WARN       = 0x00100000;
    static constexpr uint32_t STATUS_TEMP2_WARN      = 0x00200000;
    static constexpr uint32_t STATUS_S4_LIMIT        = 0x00400000;
    static constexpr uint32_t STATUS_S5_LIMIT        = 0x00800000;
    static constexpr uint32_t STATUS_M1_IDLE         = 0x01000000;
    static constexpr uint32_t STATUS_M2_IDLE         = 0x02000000;
    static constexpr uint32_t STATUS_RESET_WARN      = 0x20000000;
    static constexpr uint32_t STATUS_M1_REGEN_WARN   = 0x40000000;
    static constexpr uint32_t STATUS_M2_REGEN_WARN   = 0x80000000;

private:
    HardwareSerial* _uart = nullptr;
    uint8_t  _addr = 0x80;
    uint32_t _errCount = 0;
    uint16_t _crc = 0;
    uint32_t _txDeadlineUs = 0;   // reply deadline for the current transaction
    uint32_t _rxBytes = 0;        // total bytes received since boot
    uint32_t _beginMs = 0;

    // current transaction, for the failure log
    uint8_t  _txBytes = 0;
    uint8_t  _txCmd = 0;
    uint8_t  _txRx = 0;
    uint8_t  _failKind = FAIL_NONE;
    uint8_t  _failExtra = 0;
    FailRecord _failLog[FAIL_LOG_LEN] = {};
    uint8_t  _failLogN = 0;
    void _fail();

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
    static constexpr uint8_t CMD_GET_VEL_PID1 = 55;
    static constexpr uint8_t CMD_GET_VEL_PID2 = 56;
    static constexpr uint8_t CMD_M1_DUTY      = 32;
    static constexpr uint8_t CMD_M2_DUTY      = 33;
    static constexpr uint8_t CMD_M1_SPEED     = 35;
    static constexpr uint8_t CMD_M2_SPEED     = 36;
    static constexpr uint8_t CMD_M1M2_SPEED   = 37;
    static constexpr uint8_t CMD_GET_STATUS   = 90;
};
