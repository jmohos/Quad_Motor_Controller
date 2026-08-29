#include "RoboClawDriver.h"

// ---------------------------------------------------------------------------
// CRC16 (poly 0x1021, init 0x0000) — RoboClaw Packet Serial variant
// ---------------------------------------------------------------------------
void RoboClawDriver::_crcUpdate(uint8_t b)
{
    _crc ^= ((uint16_t)b << 8);
    for (uint8_t i = 0; i < 8; i++) {
        if (_crc & 0x8000u) _crc = (_crc << 1) ^ 0x1021u;
        else                _crc <<= 1;
    }
}

// ---------------------------------------------------------------------------
// Low-level I/O helpers
// ---------------------------------------------------------------------------
void RoboClawDriver::_writeByte(uint8_t b)
{
    _crcUpdate(b);
    _uart->write(b);
}

void RoboClawDriver::_writeCrc()
{
    _uart->write((uint8_t)(_crc >> 8));
    _uart->write((uint8_t)(_crc & 0xFF));
}

bool RoboClawDriver::_readBytes(uint8_t* buf, uint8_t n)
{
    uint32_t deadline = millis() + ROBOCLAW_TIMEOUT;
    for (uint8_t i = 0; i < n; i++) {
        while (!_uart->available()) {
            if (millis() > deadline) return false;
        }
        buf[i] = (uint8_t)_uart->read();
    }
    return true;
}

bool RoboClawDriver::_readCrcByte(uint8_t& b)
{
    uint8_t buf[1];
    if (!_readBytes(buf, 1)) return false;
    b = buf[0];
    _crcUpdate(b);
    return true;
}

bool RoboClawDriver::_checkCrc()
{
    // CRC state already includes addr + cmd + data bytes received so far.
    // Read the two CRC bytes that RoboClaw appended (NOT included in CRC).
    uint8_t crcBuf[2];
    if (!_readBytes(crcBuf, 2)) return false;
    uint16_t received = ((uint16_t)crcBuf[0] << 8) | crcBuf[1];
    return received == _crc;
}

bool RoboClawDriver::_ack()
{
    uint8_t ack[1];
    if (!_readBytes(ack, 1)) return false;
    return ack[0] == 0xFF;
}

void RoboClawDriver::_flush()
{
    uint32_t deadline = millis() + 5;
    while (millis() < deadline) {
        while (_uart->available()) _uart->read();
    }
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------
void RoboClawDriver::begin(SerialUART& uart, uint32_t baud, uint8_t addr)
{
    _uart = &uart;
    _addr = addr;

    uart.setTX(ROBOCLAW_TX_PIN);
    uart.setRX(ROBOCLAW_RX_PIN);
    uart.begin(baud);

    _flush();

    char ver[48] = {};
    if (readVersion(ver, sizeof(ver))) {
        Serial.print("[RoboClaw] FW: "); Serial.println(ver);
    } else {
        Serial.println("[RoboClaw] WARNING: no response on UART1 — check wiring and baud rate");
    }
}

// ---------------------------------------------------------------------------
// Velocity commands
// ---------------------------------------------------------------------------
bool RoboClawDriver::setVelocity(uint8_t motorIdx, int32_t qpps)
{
    _flush();
    _crcReset();
    uint8_t cmd = (motorIdx == 0) ? CMD_M1_SPEED : CMD_M2_SPEED;
    _writeByte(_addr);
    _writeByte(cmd);
    _writeByte((uint8_t)(qpps >> 24));
    _writeByte((uint8_t)(qpps >> 16));
    _writeByte((uint8_t)(qpps >>  8));
    _writeByte((uint8_t)(qpps      ));
    _writeCrc();
    _lastOk = _ack();
    if (!_lastOk) _errCount++;
    return _lastOk;
}

bool RoboClawDriver::setVelocityBoth(int32_t qpps0, int32_t qpps1)
{
    _flush();
    _crcReset();
    _writeByte(_addr);
    _writeByte(CMD_M1M2_SPEED);
    _writeByte((uint8_t)(qpps0 >> 24));
    _writeByte((uint8_t)(qpps0 >> 16));
    _writeByte((uint8_t)(qpps0 >>  8));
    _writeByte((uint8_t)(qpps0      ));
    _writeByte((uint8_t)(qpps1 >> 24));
    _writeByte((uint8_t)(qpps1 >> 16));
    _writeByte((uint8_t)(qpps1 >>  8));
    _writeByte((uint8_t)(qpps1      ));
    _writeCrc();
    _lastOk = _ack();
    if (!_lastOk) _errCount++;
    return _lastOk;
}

// ---------------------------------------------------------------------------
// Duty / coast commands
// ---------------------------------------------------------------------------
bool RoboClawDriver::setDuty(uint8_t motorIdx, int16_t duty)
{
    _flush();
    _crcReset();
    uint8_t cmd = (motorIdx == 0) ? CMD_M1_DUTY : CMD_M2_DUTY;
    _writeByte(_addr);
    _writeByte(cmd);
    _writeByte((uint8_t)((uint16_t)duty >> 8));
    _writeByte((uint8_t)((uint16_t)duty     ));
    _writeCrc();
    _lastOk = _ack();
    if (!_lastOk) _errCount++;
    return _lastOk;
}

bool RoboClawDriver::coast(uint8_t motorIdx)
{
    return setDuty(motorIdx, 0);
}

bool RoboClawDriver::coastBoth()
{
    // Issue both stops; report true only if both succeeded.
    bool ok0 = setDuty(0, 0);
    bool ok1 = setDuty(1, 0);
    return ok0 && ok1;
}

// ---------------------------------------------------------------------------
// Encoder reads
// ---------------------------------------------------------------------------
bool RoboClawDriver::readEncoder(uint8_t motorIdx, int32_t& count)
{
    _flush();
    _crcReset();
    uint8_t cmd = (motorIdx == 0) ? CMD_GET_ENC1 : CMD_GET_ENC2;

    // Send request (addr + cmd), tracking CRC.
    _writeByte(_addr);
    _writeByte(cmd);

    // Read 4 data bytes + 1 status byte — all contribute to CRC.
    uint8_t b;
    int32_t raw = 0;
    for (uint8_t i = 0; i < 4; i++) {
        if (!_readCrcByte(b)) { _errCount++; return false; }
        raw = (raw << 8) | b;
    }
    // Status byte (encoder direction, underflow/overflow flags) — read but not used.
    if (!_readCrcByte(b)) { _errCount++; return false; }

    if (!_checkCrc()) { _errCount++; return false; }
    count = raw;
    return true;
}

bool RoboClawDriver::readSpeed(uint8_t motorIdx, int32_t& qpps)
{
    _flush();
    _crcReset();
    uint8_t cmd = (motorIdx == 0) ? CMD_GET_SPD1 : CMD_GET_SPD2;

    _writeByte(_addr);
    _writeByte(cmd);

    uint8_t b;
    int32_t raw = 0;
    for (uint8_t i = 0; i < 4; i++) {
        if (!_readCrcByte(b)) { _errCount++; return false; }
        raw = (raw << 8) | b;
    }
    // Direction byte: 0 = forward, 1 = backward.
    // RoboClaw reports magnitude + direction separately; reconstruct signed value.
    if (!_readCrcByte(b)) { _errCount++; return false; }
    if (!_checkCrc()) { _errCount++; return false; }

    qpps = (b == 1) ? -raw : raw;
    return true;
}

// ---------------------------------------------------------------------------
// Encoder management
// ---------------------------------------------------------------------------
bool RoboClawDriver::resetEncoders()
{
    _flush();
    _crcReset();
    _writeByte(_addr);
    _writeByte(CMD_RESET_ENC);
    _writeCrc();
    _lastOk = _ack();
    if (!_lastOk) _errCount++;
    return _lastOk;
}

bool RoboClawDriver::setEncoder(uint8_t motorIdx, int32_t value)
{
    _flush();
    _crcReset();
    uint8_t cmd = (motorIdx == 0) ? CMD_SET_ENC1 : CMD_SET_ENC2;
    _writeByte(_addr);
    _writeByte(cmd);
    _writeByte((uint8_t)(value >> 24));
    _writeByte((uint8_t)(value >> 16));
    _writeByte((uint8_t)(value >>  8));
    _writeByte((uint8_t)(value      ));
    _writeCrc();
    _lastOk = _ack();
    if (!_lastOk) _errCount++;
    return _lastOk;
}

// ---------------------------------------------------------------------------
// Velocity PID configuration
// ---------------------------------------------------------------------------
bool RoboClawDriver::setVelocityPID(uint8_t motorIdx,
                                     float kp, float ki, float kd,
                                     uint32_t maxQPPS)
{
    // RoboClaw encodes P, I, D as uint32_t by multiplying by 65536.
    uint32_t Dp = (uint32_t)(kd * 65536.0f);
    uint32_t Ip = (uint32_t)(ki * 65536.0f);
    uint32_t Pp = (uint32_t)(kp * 65536.0f);

    _flush();
    _crcReset();
    uint8_t cmd = (motorIdx == 0) ? CMD_SET_VEL_PID1 : CMD_SET_VEL_PID2;
    _writeByte(_addr);
    _writeByte(cmd);
    // Order: D, P, I, QPPS (per BasicMicro datasheet)
    _writeByte((uint8_t)(Dp >> 24)); _writeByte((uint8_t)(Dp >> 16));
    _writeByte((uint8_t)(Dp >>  8)); _writeByte((uint8_t)(Dp      ));
    _writeByte((uint8_t)(Pp >> 24)); _writeByte((uint8_t)(Pp >> 16));
    _writeByte((uint8_t)(Pp >>  8)); _writeByte((uint8_t)(Pp      ));
    _writeByte((uint8_t)(Ip >> 24)); _writeByte((uint8_t)(Ip >> 16));
    _writeByte((uint8_t)(Ip >>  8)); _writeByte((uint8_t)(Ip      ));
    _writeByte((uint8_t)(maxQPPS >> 24)); _writeByte((uint8_t)(maxQPPS >> 16));
    _writeByte((uint8_t)(maxQPPS >>  8)); _writeByte((uint8_t)(maxQPPS      ));
    _writeCrc();
    _lastOk = _ack();
    if (!_lastOk) _errCount++;
    return _lastOk;
}

// ---------------------------------------------------------------------------
// Diagnostics
// ---------------------------------------------------------------------------
uint16_t RoboClawDriver::readStatus(bool& valid)
{
    valid = false;
    _flush();
    _crcReset();
    _writeByte(_addr);
    _writeByte(CMD_GET_STATUS);

    uint8_t b;
    uint16_t status = 0;
    if (!_readCrcByte(b)) { _errCount++; return 0; }
    status = (uint16_t)b << 8;
    if (!_readCrcByte(b)) { _errCount++; return 0; }
    status |= b;

    if (!_checkCrc()) { _errCount++; return 0; }
    valid = true;
    return status;
}

uint16_t RoboClawDriver::readMainBatteryMv(bool& valid)
{
    valid = false;
    _flush();
    _crcReset();
    _writeByte(_addr);
    _writeByte(CMD_GET_BATT);

    uint8_t b;
    uint16_t raw = 0;
    if (!_readCrcByte(b)) { _errCount++; return 0; }
    raw = (uint16_t)b << 8;
    if (!_readCrcByte(b)) { _errCount++; return 0; }
    raw |= b;

    if (!_checkCrc()) { _errCount++; return 0; }
    valid = true;
    return raw * 10;   // RoboClaw reports in units of 10 mV → convert to mV
}

bool RoboClawDriver::readVersion(char* buf, uint8_t bufLen)
{
    _flush();
    _crcReset();
    _writeByte(_addr);
    _writeByte(CMD_GET_VER);

    // Version string is null-terminated; max 48 chars per datasheet.
    uint8_t b;
    uint8_t i = 0;
    while (i < bufLen - 1) {
        if (!_readCrcByte(b)) return false;
        if (b == 0) break;   // null terminator
        buf[i++] = (char)b;
    }
    buf[i] = '\0';

    // Read and verify trailing CRC16.
    if (!_checkCrc()) return false;
    return i > 0;
}
