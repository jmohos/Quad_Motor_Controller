#include "RoboClawDriver.h"
#include "../board/Board.h"

void RoboClawDriver::_crcUpdate(uint8_t b) {
    _crc ^= ((uint16_t)b << 8);
    for (uint8_t i = 0; i < 8; i++) {
        if (_crc & 0x8000u) _crc = (_crc << 1) ^ 0x1021u;
        else                _crc <<= 1;
    }
}

void RoboClawDriver::_writeByte(uint8_t b) {
    _crcUpdate(b);
    _uart->write(b);
    if (_txBytes++ == 1) _txCmd = b;   // byte 0 is the address, byte 1 the command
}

// One failed transaction: count it and, for the first few since boot, keep
// what went wrong - the boot sequence is where a confused Roboclaw starts.
void RoboClawDriver::_fail() {
    _errCount++;
    if (_failLogN < FAIL_LOG_LEN) {
        FailRecord& r = _failLog[_failLogN++];
        r.ms    = millis() - _beginMs;
        r.cmd   = _txCmd;
        r.kind  = _failKind;
        r.rx    = _txRx;
        r.extra = _failExtra;
    }
}

uint8_t RoboClawDriver::failLog(const FailRecord*& recs) const {
    recs = _failLog;
    return _failLogN;
}

const char* RoboClawDriver::failKindName(uint8_t kind) {
    switch (kind) {
        case FAIL_NO_REPLY: return "no reply";
        case FAIL_SHORT:    return "short reply";
        case FAIL_CRC:      return "bad crc";
        case FAIL_NAK:      return "bad ack";
        default:            return "?";
    }
}

void RoboClawDriver::_writeCrc() {
    _uart->write((uint8_t)(_crc >> 8));
    _uart->write((uint8_t)(_crc & 0xFF));
}

bool RoboClawDriver::_readBytes(uint8_t* buf, uint8_t n) {
    // Deadline is per TRANSACTION (armed in _flush()), not per call: with a
    // per-call deadline, a partially-answered multi-byte read could stall
    // one control tick for (bytes x timeout) - observed as a 7.7 ms tick.
    for (uint8_t i = 0; i < n; i++) {
        while (!_uart->available()) {
            if ((int32_t)(micros() - _txDeadlineUs) > 0) {
                _failKind = (_txRx == 0) ? FAIL_NO_REPLY : FAIL_SHORT;
                return false;
            }
        }
        buf[i] = (uint8_t)_uart->read();
        _rxBytes++;
        _txRx++;
    }
    return true;
}

bool RoboClawDriver::_readCrcByte(uint8_t& b) {
    uint8_t buf[1];
    if (!_readBytes(buf, 1)) return false;
    b = buf[0];
    _crcUpdate(b);
    return true;
}

bool RoboClawDriver::_checkCrc() {
    uint8_t crcBuf[2];
    if (!_readBytes(crcBuf, 2)) return false;
    uint16_t received = ((uint16_t)crcBuf[0] << 8) | crcBuf[1];
    if (received != _crc) { _failKind = FAIL_CRC; return false; }
    return true;
}

bool RoboClawDriver::_ack() {
    uint8_t ack[1];
    if (!_readBytes(ack, 1)) return false;
    if (ack[0] != 0xFF) { _failKind = FAIL_NAK; _failExtra = ack[0]; return false; }
    return true;
}

void RoboClawDriver::_flush() {
    // Drain whatever is stale right now; do not wait around for more.
    _failExtra = 0;
    while (_uart->available()) { _uart->read(); _rxBytes++; _failExtra++; }
    // Every transaction begins with _flush() - arm its reply deadline here.
    _txDeadlineUs = micros() + Board::ROBOCLAW_REPLY_TIMEOUT_MS * 1000u;
    _txBytes = 0;
    _txCmd = 0;
    _txRx = 0;
    _failKind = FAIL_NONE;
}

void RoboClawDriver::begin(SerialUART& uart, uint8_t txPin, uint8_t rxPin,
                           uint32_t baud, uint8_t addr) {
    _uart = &uart;
    _addr = addr;
    uart.setTX(txPin);
    uart.setRX(rxPin);
    uart.begin(baud);
    _beginMs = millis();

    // Gentle start. Whatever the Roboclaw last heard from us may have been
    // cut off mid-packet (a reboot), and the TX line sat low through reset,
    // which it can take for a garbage byte. Its packet parser drops a part
    // packet once the line has been idle for a while, so hold the line idle
    // first and only then talk. Anything it says meanwhile is thrown away.
    const uint32_t t0 = millis();
    while (millis() - t0 < Board::ROBOCLAW_START_QUIET_MS) {
        while (_uart->available()) { _uart->read(); _rxBytes++; }
        delay(1);
    }
    _flush();
}

void RoboClawDriver::holdIdle(uint8_t txPin) {
    // Before the UART is up the pin is a plain GPIO; RP2040 pads come out of
    // reset pulled DOWN, which holds the line in a break. Drive it to the
    // UART idle level (high) until begin() hands the pin to the UART.
    pinMode(txPin, OUTPUT);
    digitalWrite(txPin, HIGH);
}

bool RoboClawDriver::setVelocity(uint8_t motorIdx, int32_t qpps) {
    _flush();
    _crcReset();
    _writeByte(_addr);
    _writeByte((motorIdx == 0) ? CMD_M1_SPEED : CMD_M2_SPEED);
    _writeByte((uint8_t)(qpps >> 24));
    _writeByte((uint8_t)(qpps >> 16));
    _writeByte((uint8_t)(qpps >>  8));
    _writeByte((uint8_t)(qpps      ));
    _writeCrc();
    bool ok = _ack();
    if (!ok) _fail();
    return ok;
}

bool RoboClawDriver::setVelocityBoth(int32_t qpps0, int32_t qpps1) {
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
    bool ok = _ack();
    if (!ok) _fail();
    return ok;
}

bool RoboClawDriver::setDuty(uint8_t motorIdx, int16_t duty) {
    _flush();
    _crcReset();
    _writeByte(_addr);
    _writeByte((motorIdx == 0) ? CMD_M1_DUTY : CMD_M2_DUTY);
    _writeByte((uint8_t)((uint16_t)duty >> 8));
    _writeByte((uint8_t)((uint16_t)duty     ));
    _writeCrc();
    bool ok = _ack();
    if (!ok) _fail();
    return ok;
}

bool RoboClawDriver::readEncoder(uint8_t motorIdx, int32_t& count) {
    _flush();
    _crcReset();
    _writeByte(_addr);
    _writeByte((motorIdx == 0) ? CMD_GET_ENC1 : CMD_GET_ENC2);

    uint8_t b;
    int32_t raw = 0;
    for (uint8_t i = 0; i < 4; i++) {
        if (!_readCrcByte(b)) { _fail(); return false; }
        raw = (raw << 8) | b;
    }
    // Status byte (direction, under/overflow) - included in CRC, not used.
    if (!_readCrcByte(b)) { _fail(); return false; }
    if (!_checkCrc())     { _fail(); return false; }
    count = raw;
    return true;
}

bool RoboClawDriver::readSpeed(uint8_t motorIdx, int32_t& qpps) {
    _flush();
    _crcReset();
    _writeByte(_addr);
    _writeByte((motorIdx == 0) ? CMD_GET_SPD1 : CMD_GET_SPD2);

    uint8_t b;
    int32_t raw = 0;
    for (uint8_t i = 0; i < 4; i++) {
        if (!_readCrcByte(b)) { _fail(); return false; }
        raw = (raw << 8) | b;
    }
    // Direction byte: 0 = forward, 1 = backward.
    if (!_readCrcByte(b)) { _fail(); return false; }
    if (!_checkCrc())     { _fail(); return false; }

    // Tolerate both conventions seen in the field: the manual documents an
    // unsigned magnitude plus this direction byte, but some firmware returns
    // an already-signed value (in which case negating it on the direction
    // byte would invert the sign). A negative raw value can only mean the
    // signed form - a magnitude never sets the top bit at any real speed.
    qpps = (raw < 0) ? raw : ((b == 1) ? -raw : raw);
    return true;
}

bool RoboClawDriver::resetEncoders() {
    _flush();
    _crcReset();
    _writeByte(_addr);
    _writeByte(CMD_RESET_ENC);
    _writeCrc();
    bool ok = _ack();
    if (!ok) _fail();
    return ok;
}

bool RoboClawDriver::setEncoder(uint8_t motorIdx, int32_t value) {
    _flush();
    _crcReset();
    _writeByte(_addr);
    _writeByte((motorIdx == 0) ? CMD_SET_ENC1 : CMD_SET_ENC2);
    _writeByte((uint8_t)(value >> 24));
    _writeByte((uint8_t)(value >> 16));
    _writeByte((uint8_t)(value >>  8));
    _writeByte((uint8_t)(value      ));
    _writeCrc();
    bool ok = _ack();
    if (!ok) _fail();
    return ok;
}

bool RoboClawDriver::setVelocityPID(uint8_t motorIdx, float kp, float ki,
                                    float kd, uint32_t maxQPPS) {
    // RoboClaw encodes P/I/D as fixed point x65536; wire order D, P, I, QPPS.
    const VelPid v = velPidRaw(kp, ki, kd, maxQPPS);

    _flush();
    _crcReset();
    _writeByte(_addr);
    _writeByte((motorIdx == 0) ? CMD_SET_VEL_PID1 : CMD_SET_VEL_PID2);
    const uint32_t vals[4] = {v.d, v.p, v.i, v.qpps};
    for (uint8_t v = 0; v < 4; v++) {
        _writeByte((uint8_t)(vals[v] >> 24));
        _writeByte((uint8_t)(vals[v] >> 16));
        _writeByte((uint8_t)(vals[v] >>  8));
        _writeByte((uint8_t)(vals[v]      ));
    }
    _writeCrc();
    bool ok = _ack();
    if (!ok) _fail();
    return ok;
}

RoboClawDriver::VelPid RoboClawDriver::velPidRaw(float kp, float ki, float kd, uint32_t qpps) {
    return VelPid{(uint32_t)(kp * 65536.0f), (uint32_t)(ki * 65536.0f),
                  (uint32_t)(kd * 65536.0f), qpps};
}

bool RoboClawDriver::readVelocityPID(uint8_t motorIdx, VelPid& out) {
    // Reply order is P, I, D, QPPS (unlike the write's D, P, I, QPPS).
    _flush();
    _crcReset();
    _writeByte(_addr);
    _writeByte((motorIdx == 0) ? CMD_GET_VEL_PID1 : CMD_GET_VEL_PID2);

    uint32_t vals[4] = {0, 0, 0, 0};
    uint8_t b;
    for (uint8_t v = 0; v < 4; v++) {
        for (uint8_t i = 0; i < 4; i++) {
            if (!_readCrcByte(b)) { _fail(); return false; }
            vals[v] = (vals[v] << 8) | b;
        }
    }
    if (!_checkCrc()) { _fail(); return false; }
    out = VelPid{vals[0], vals[1], vals[2], vals[3]};
    return true;
}

uint32_t RoboClawDriver::readStatus(bool& valid) {
    valid = false;
    _flush();
    _crcReset();
    _writeByte(_addr);
    _writeByte(CMD_GET_STATUS);

    uint8_t b;
    uint32_t status = 0;
    for (uint8_t i = 0; i < 4; i++) {
        if (!_readCrcByte(b)) { _fail(); return 0; }
        status = (status << 8) | b;
    }
    if (!_checkCrc())         { _fail(); return 0; }
    valid = true;
    return status;
}

uint16_t RoboClawDriver::readMainBatteryMv(bool& valid) {
    valid = false;
    _flush();
    _crcReset();
    _writeByte(_addr);
    _writeByte(CMD_GET_BATT);

    uint8_t b;
    uint16_t raw = 0;
    if (!_readCrcByte(b)) { _fail(); return 0; }
    raw = (uint16_t)b << 8;
    if (!_readCrcByte(b)) { _fail(); return 0; }
    raw |= b;
    if (!_checkCrc())     { _fail(); return 0; }
    valid = true;
    // Manual p.72 (cmd 24): value is in TENTHS of a volt (117 = 11.7 V).
    // The legacy driver's x10 ("10 mV units") read a tenth of the truth.
    return raw * 100;  // -> millivolts
}

bool RoboClawDriver::readVersion(char* buf, uint8_t bufLen) {
    _flush();
    // The version string alone takes ~2.5 ms at 115200 - give this one
    // boot-time transaction double budget.
    _txDeadlineUs += Board::ROBOCLAW_REPLY_TIMEOUT_MS * 1000u;
    _crcReset();
    _writeByte(_addr);
    _writeByte(CMD_GET_VER);

    uint8_t b;
    uint8_t i = 0;
    while (i < bufLen - 1) {
        if (!_readCrcByte(b)) { _fail(); return false; }
        if (b == 0) break;
        buf[i++] = (char)b;
    }
    buf[i] = '\0';
    if (!_checkCrc()) { _fail(); return false; }
    return i > 0;
}
