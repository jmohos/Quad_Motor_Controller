#include "AnimComSlave.h"
#include "../board/Board.h"
#include "../system/Faults.h"
#include "../system/Settings.h"

AnimComFrame  AnimComSlave::_frame;
AnimShowState AnimComSlave::_show;
AnimComSlave::ParseState AnimComSlave::_ps = PS_SYNC0;
uint8_t  AnimComSlave::_payloadPos = 0;
uint8_t  AnimComSlave::_crcHi = 0;
uint8_t  AnimComSlave::_lastSeq = 0;
bool     AnimComSlave::_firstFrame = true;
bool     AnimComSlave::_simLink = false;
bool     AnimComSlave::_simControl = false;
uint32_t AnimComSlave::_errWindowMs = 0;
uint8_t  AnimComSlave::_errWindowCount = 0;

// CRC/framing errors within one window before the link-quality warning.
static constexpr uint8_t  kErrBurstCount    = 10;
static constexpr uint32_t kErrWindowMs      = 2000;

void AnimComSlave::begin() {
    pinMode(Board::RS485_DE, OUTPUT);
    digitalWrite(Board::RS485_DE, LOW);        // receive-only slave

    Serial1.setTX(Board::RS485_TX);
    Serial1.setRX(Board::RS485_RX);
    Serial1.begin(Board::RS485_BAUD);

    _show = AnimShowState{};
    _show.state = ANIMCOM_STATE_STOP;
    _show.intensity = 100;
    republish();
}

void AnimComSlave::republish() {
    uint32_t now = millis();
    bool live = (_show.lastFrameMs != 0) &&
                (now - _show.lastFrameMs < Board::ANIMCOM_SILENCE_TIMEOUT_MS);
    _show.linkOnline = live || _simLink;
    AnimBus::publish(_show);
}

void AnimComSlave::poll() {
    while (Serial1.available()) {
        processByte((uint8_t)Serial1.read());
    }
    republish();   // keeps the link-timeout evaluation current
}

void AnimComSlave::simulateControl(uint8_t state, uint8_t pattern, uint8_t intensity) {
    _simControl = true;
    _show.state = state;
    _show.pattern = pattern;
    _show.intensity = intensity;
    republish();
}

void AnimComSlave::releaseControl() {
    _simControl = false;   // real CONTROL_STATE frames take over again
}

void AnimComSlave::processByte(uint8_t b) {
    switch (_ps) {
    case PS_SYNC0:
        if (b == ANIMCOM_SYNC0) _ps = PS_SYNC1;
        break;

    case PS_SYNC1:
        if      (b == ANIMCOM_SYNC1) _ps = PS_STATION;
        else if (b == ANIMCOM_SYNC0) _ps = PS_SYNC1;
        else                         _ps = PS_SYNC0;
        break;

    case PS_STATION:
        if (b == Settings::d.stationId || b == ANIMCOM_STATION_BCAST) {
            _frame.station_id = b;
            _ps = PS_SEQ;
        } else {
            _ps = PS_SYNC0;    // not ours
        }
        break;

    case PS_SEQ:
        _frame.seq = b;
        _ps = PS_TYPE;
        break;

    case PS_TYPE:
        _frame.msg_type = b;
        _ps = PS_LEN;
        break;

    case PS_LEN:
        if (b > ANIMCOM_MAX_PAYLOAD) { _ps = PS_SYNC0; break; }
        _frame.payload_len = b;
        _payloadPos = 0;
        _ps = (b == 0) ? PS_CRC_HI : PS_PAYLOAD;
        break;

    case PS_PAYLOAD:
        _frame.payload[_payloadPos++] = b;
        if (_payloadPos >= _frame.payload_len) _ps = PS_CRC_HI;
        break;

    case PS_CRC_HI:
        _crcHi = b;
        _ps = PS_CRC_LO;
        break;

    case PS_CRC_LO: {
        uint8_t buf[4 + ANIMCOM_MAX_PAYLOAD];
        buf[0] = _frame.station_id;
        buf[1] = _frame.seq;
        buf[2] = _frame.msg_type;
        buf[3] = _frame.payload_len;
        for (uint8_t i = 0; i < _frame.payload_len; i++) buf[4 + i] = _frame.payload[i];

        uint16_t expect = animcom_crc16(buf, (uint8_t)(4u + _frame.payload_len));
        uint16_t got    = ((uint16_t)_crcHi << 8) | b;

        if (got == expect) {
            if (!_firstFrame) {
                uint8_t gap = (uint8_t)(_frame.seq - _lastSeq - 1u);
                if (gap > 0) _show.seqGaps += gap;
            }
            _lastSeq = _frame.seq;
            _firstFrame = false;
            dispatchFrame();
        } else {
            _show.crcErrors++;
            uint32_t now = millis();
            if (now - _errWindowMs > kErrWindowMs) {
                _errWindowMs = now;
                _errWindowCount = 0;
            }
            if (++_errWindowCount >= kErrBurstCount) {
                Faults::raise(FAULT_ANIMCOM_ERRORS);   // warning, not critical
            }
        }
        _ps = PS_SYNC0;
        break;
    }

    default:
        _ps = PS_SYNC0;
        break;
    }
}

void AnimComSlave::dispatchFrame() {
    _show.lastFrameMs = millis();
    _show.rxFrames++;

    switch (_frame.msg_type) {

    case ANIMCOM_MSG_CONTROL_STATE:
        if (_frame.payload_len < 3) break;
        if (_simControl) break;      // bench override owns the show state
        _show.state     = _frame.payload[0];
        _show.pattern   = _frame.payload[1];
        _show.intensity = _frame.payload[2];
        break;

    case ANIMCOM_MSG_MANUAL_SINGLE: {
        if (_frame.payload_len < 6) break;
        uint8_t ch   = _frame.payload[0];
        uint8_t type = _frame.payload[1];
        int32_t val  = (int32_t)_frame.payload[2]
                     | ((int32_t)_frame.payload[3] << 8)
                     | ((int32_t)_frame.payload[4] << 16)
                     | ((int32_t)_frame.payload[5] << 24);

        if (ch < Board::NUM_MOTORS) {
            switch (type) {
                case ANIMCOM_CMD_SPEED_PERCENT:
                    _show.motorCmd[ch] = RemoteCmd::DUTY;
                    _show.motorVal[ch] = (float)val;
                    break;
                case ANIMCOM_CMD_SPEED_DEG_PER_SEC:
                    _show.motorCmd[ch] = RemoteCmd::VELOCITY;
                    _show.motorVal[ch] = (float)val;
                    break;
                case ANIMCOM_CMD_POSITION_DEG:
                    _show.motorCmd[ch] = RemoteCmd::POSITION;
                    _show.motorVal[ch] = (float)val;
                    break;
                default: break;
            }
        } else if (ch < Board::NUM_MOTORS + Board::NUM_SERVOS) {
            // Servos accept a position only; percent/speed are meaningless.
            uint8_t s = ch - Board::NUM_MOTORS;
            if (type == ANIMCOM_CMD_POSITION_DEG) {
                _show.servoSet[s] = true;
                _show.servoDeg[s] = (float)val;
            }
        }
        break;
    }

    case ANIMCOM_MSG_TRIGGER_EFFECT:
    case ANIMCOM_MSG_MANUAL_BULK:
        // Not used by this station type; accepted and ignored so the frame
        // still counts as link activity.
        break;

    default:
        break;
    }
}
