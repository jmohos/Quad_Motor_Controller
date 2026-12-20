#include "AnimComSlave.h"
#include <hardware/gpio.h>
#include "RemoteConsole.h"
#include "RemoteUpdate.h"
#include "../board/Board.h"
#include "../motion/RoboclawChannel.h"
#include "../system/Faults.h"
#include "../system/Settings.h"
#include "../system/SharedState.h"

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
uint8_t  AnimComSlave::_txSeq = 0;
uint8_t  AnimComSlave::_lastConsoleSeq = 0;
bool     AnimComSlave::_consoleSeqValid = false;

// CRC/framing errors within one window before the link-quality warning.
static constexpr uint8_t  kErrBurstCount    = 10;
static constexpr uint32_t kErrWindowMs      = 2000;

// Reply timing. The master's adapter needs a moment after its last stop bit
// to stop driving the bus; two character times is ample at 115200. The
// transceiver's driver is enabled within a few us of DE.
static constexpr uint32_t kTurnaroundUs = 200;
static constexpr uint32_t kDriverOnUs   = 10;
// Console output frames sent per poll - bounds how long core 0 spends
// transmitting (8 x 40 bytes = ~28 ms) before it gets back to its loop.
static constexpr uint8_t  kMaxOutFramesPerPoll = 8;

void AnimComSlave::begin() {
    pinMode(Board::RS485_DE, OUTPUT);
    digitalWrite(Board::RS485_DE, LOW);        // listen unless replying

    Serial1.setTX(Board::RS485_TX);
    Serial1.setRX(Board::RS485_RX);
    // Room for a burst of full frames while core 0 is busy (TFT redraws):
    // the default 32-byte queue overflows in under 3 ms at 115200.
    Serial1.setFIFOSize(512);
    Serial1.begin(Board::RS485_BAUD);
    // DE also disables the receiver (RE is tied to it), which can leave RX
    // floating while we transmit - hold it at the idle level.
    gpio_pull_up(Board::RS485_RX);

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
    RemoteUpdate::poll(millis());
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
        if (b == Settings::activeStationId() || b == ANIMCOM_STATION_BCAST) {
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
    _show.rxFrames++;

    // Maintenance traffic: answered only when addressed to us alone (a reply
    // to a broadcast would have every station talking at once), and never
    // counted as show-link activity.
    if (_frame.msg_type == ANIMCOM_MSG_CONSOLE_IN ||
        _frame.msg_type == ANIMCOM_MSG_CONSOLE_POLL) {
        if (_frame.station_id != Settings::activeStationId()) return;
        if (_frame.msg_type == ANIMCOM_MSG_CONSOLE_IN) handleConsoleIn();
        else { _consoleSeqValid = false; handleConsolePoll(); }
        return;
    }
    _consoleSeqValid = false;   // see handleConsoleIn()

    if (_frame.msg_type == ANIMCOM_MSG_EVENTS) {
        if (_frame.station_id == Settings::activeStationId()) handleEvents();
        return;
    }

    if (_frame.msg_type >= ANIMCOM_MSG_UPDATE_BEGIN &&
        _frame.msg_type <= ANIMCOM_MSG_UPDATE_ABORT) {
        if (_frame.station_id != Settings::activeStationId()) return;
        uint8_t reply[8];
        int n = RemoteUpdate::handle(_frame.msg_type, _frame.payload, _frame.payload_len, reply);
        if (n >= 0) sendReply(_frame.msg_type | ANIMCOM_REPLY, reply, (uint8_t)n);
        if (_frame.msg_type == ANIMCOM_MSG_UPDATE_COMMIT && n == 1 && reply[0] == ANIMCOM_UPD_OK) {
            delay(20);                // let the master see the reply first
            RoboclawChannel::quiesceForReboot();   // not mid-packet
            rp2040.reboot();          // the OTA loader installs the staged image
        }
        return;
    }

    _show.lastFrameMs = millis();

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

// --- events for the animation controller -------------------------------------

void AnimComSlave::handleEvents() {
    const Snapshot s = SharedState::read();
    uint8_t p[ANIMCOM_EVENTS_REPLY_LEN] = {0, 0, 0xFF, 0xFF};
    if (s.reportCount) {
        const uint32_t age = min(millis() - s.reportMs, (uint32_t)0xFFFF);
        p[0] = (uint8_t)((s.reportCount - 1) % 255 + 1);   // 0 is kept for "none yet"
        p[1] = s.reportId;
        p[2] = (uint8_t)age;
        p[3] = (uint8_t)(age >> 8);
    }
    sendReply(ANIMCOM_MSG_EVENTS | ANIMCOM_REPLY, p, sizeof(p));
}

// --- remote console ----------------------------------------------------------

void AnimComSlave::handleConsoleIn() {
    // A retry of the frame we already applied (our ack was lost) is acked
    // again but not re-applied, so a command never runs twice. A retry
    // follows its original directly, so a repeat is the same seq with no
    // other frame in between - the seq alone wraps every 256 frames, well
    // within a session of polling.
    bool repeat = _consoleSeqValid && _frame.seq == _lastConsoleSeq;
    if (!repeat) {
        RemoteConsole::port().pushInput(_frame.payload, _frame.payload_len);
        _lastConsoleSeq  = _frame.seq;
        _consoleSeqValid = true;
    }
    uint8_t ack = _frame.seq;
    sendReply(ANIMCOM_MSG_CONSOLE_IN | ANIMCOM_REPLY, &ack, 1);
}

void AnimComSlave::handleConsolePoll() {
    RemoteConsole& rc = RemoteConsole::port();
    uint8_t payload[ANIMCOM_MAX_PAYLOAD];
    uint8_t frames = 0;
    bool last;
    do {
        uint8_t n = (uint8_t)rc.takeOutput(&payload[1], ANIMCOM_MAX_PAYLOAD - 1);
        frames++;
        bool more = rc.pendingOutput() != 0;
        last = !more || frames >= kMaxOutFramesPerPoll;
        payload[0] = (more ? ANIMCOM_CONSOLE_MORE : 0) | (last ? ANIMCOM_CONSOLE_END : 0);
        sendReply(ANIMCOM_MSG_CONSOLE_POLL | ANIMCOM_REPLY, payload, (uint8_t)(n + 1));
    } while (!last);
}

void AnimComSlave::sendReply(uint8_t msgType, const uint8_t* payload, uint8_t len) {
    uint8_t buf[ANIMCOM_MAX_FRAME];
    buf[0] = ANIMCOM_SYNC0;
    buf[1] = ANIMCOM_SYNC1;
    buf[2] = Settings::activeStationId();     // replies carry the sender's ID
    buf[3] = _txSeq++;
    buf[4] = msgType;
    buf[5] = len;
    memcpy(&buf[6], payload, len);
    uint16_t crc = animcom_crc16(&buf[2], (uint8_t)(4u + len));
    buf[6 + len] = (uint8_t)(crc >> 8);
    buf[7 + len] = (uint8_t)(crc & 0xFF);

    delayMicroseconds(kTurnaroundUs);         // let the master release the bus
    digitalWrite(Board::RS485_DE, HIGH);
    delayMicroseconds(kDriverOnUs);
    Serial1.write(buf, (size_t)(8u + len));
    Serial1.flush();                          // returns after the last stop bit
    digitalWrite(Board::RS485_DE, LOW);
}
