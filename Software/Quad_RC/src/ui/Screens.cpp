#include "Screens.h"
#include "Theme.h"
#include "../animation/AnimationEngine.h"
#include "../comms/AnimComProtocol.h"
#include "../drivers/Tft.h"
#include "../motion/RoboclawChannel.h"
#include "../system/Faults.h"
#include "../system/JogBus.h"
#include "../system/LocalControl.h"
#include "../system/Settings.h"
#include "../system/StateMachine.h"

// Layout per docs/ui_design.md. Rows are a fixed pitch so every screen lines
// up; nothing here invents a position of its own.
// 21 characters at 6 px is 126 px, so a full-width row must start at x<=2
// or its last glyph is clipped off the right edge.
static constexpr int16_t X0  = 1;
// The 13 body rows must end inside the 160 px panel: the last one starts at
// Y0 + 12*ROW and is 8 px tall, so Y0 = 32 lands it exactly on rows 152-159.
// Starting at 34 pushed it to 162 and cut the bottom row in half.
static constexpr int16_t Y0  = 32;
static constexpr int16_t ROW = 10;

static constexpr uint8_t LAST_ROW = 12;
static_assert(Y0 + LAST_ROW * ROW + Tft::CHAR_H <= Tft::H,
              "body row 12 would run off the bottom of the panel");

static int16_t rowY(uint8_t r) { return Y0 + r * ROW; }

// =============================================================================
//  The channel status row - the shared vocabulary of the whole interface
//
//  Four channels: 0/1 are the high-power motors, 2/3 the servos. Every screen
//  that mentions a channel uses these tokens and this colour rule, so an
//  operator learns them once.
// =============================================================================
struct ChannelState {
    const char* token;     // NONE HOM POS VEL DC% STOP FREE
    char        value[15]; // right-aligned numeric, or "--"
    uint16_t    colour;
};

static ChannelState channelState(const Snapshot& s, uint8_t ch) {
    ChannelState c{"NONE", "", Theme::LABEL};
    snprintf(c.value, sizeof(c.value), "--");

    if (ch >= Board::NUM_MOTORS) {                 // servo channel
        uint8_t v = ch - Board::NUM_MOTORS;
        if (!s.servoFitted[v]) return c;
        c.token = "POS";
        c.colour = Theme::RUN;
        snprintf(c.value, sizeof(c.value), "%.2f", s.servoActual[v]);
        return c;
    }

    const MotorSnap& m = s.motor[ch];
    if (m.backend == BACKEND_NONE) return c;

    const MotorSettings& cfg = Settings::d.motor[ch];
    bool hasPos = cfg.encoderType != (uint8_t)EncoderType::NONE;

    // Homing outranks the channel mode: it is what the axis is really doing.
    bool homing = s.homePhase[ch] >= 1 && s.homePhase[ch] <= 4;
    if (homing) {
        c.token = "HOM";
        c.colour = Theme::CAUTION;
        if (hasPos) snprintf(c.value, sizeof(c.value), "%.2f", m.posDeg);
        return c;
    }

    switch ((ChannelMode)m.mode) {
        case ChannelMode::VELOCITY:
            c.token = "VEL"; c.colour = Theme::RUN;
            snprintf(c.value, sizeof(c.value), "%.2f", m.velDps);
            break;
        case ChannelMode::POSITION:
            c.token = "POS"; c.colour = Theme::RUN;
            if (hasPos) snprintf(c.value, sizeof(c.value), "%.2f", m.posDeg);
            break;
        case ChannelMode::DUTY:
            c.token = "DC%"; c.colour = Theme::RUN;
            snprintf(c.value, sizeof(c.value), "%.1f", m.target);
            break;
        case ChannelMode::STOP:
            c.token = "STOP"; c.colour = Theme::IDLE;
            if (hasPos) snprintf(c.value, sizeof(c.value), "%.2f", m.posDeg);
            break;
        default:
            c.token = "FREE"; c.colour = Theme::LABEL;
            if (hasPos) snprintf(c.value, sizeof(c.value), "%.2f", m.posDeg);
            break;
    }

    // A fault on this axis outranks everything: the row turns red.
    uint32_t chFaults = (1u << (FAULT_HOME_TIMEOUT_M1 + ch)) |
                        (1u << (FAULT_HOME_DIST_M1 + ch)) |
                        (1u << (FAULT_ENDSTOP_HIT_M1 + ch));
    if (ch < 2 && (s.faultsActive & chFaults)) c.colour = Theme::FAULT;
    return c;
}

static const char* channelName(uint8_t ch) {
    static const char* n[] = {"M1", "M2", "M3", "M4"};
    return n[ch < 4 ? ch : 0];
}

// col 0 cursor, 1-2 name, 3 space, 4-7 token, 8-20 value right aligned.
// The widths sum to exactly 21 so the row fills the panel without wrapping.
static void drawChannelRow(uint8_t slot, uint8_t row, uint8_t ch,
                           const Snapshot& s, bool cursor) {
    ChannelState c = channelState(s, ch);
    Tft::field(slot, X0, rowY(row), 1, cursor ? Theme::DATA : c.colour, 21,
               "%c%-2s %-4s%13s", cursor ? '>' : ' ',
               channelName(ch), c.token, c.value);
}

// =============================================================================
//  Booting - splash only, and a display self test
// =============================================================================
class BootScreen : public Screen {
public:
    const char* name() const override { return "Boot"; }
    bool showsChrome() const override { return false; }

    void draw(const Snapshot& s) override {
        (void)s;
        Tft::field(0, 12, 40, 2, Theme::DATA, 10, "Quad");
        Tft::field(1, 12, 60, 2, Theme::DATA, 10, "Motor");
        Tft::field(2, 12, 80, 2, Theme::DATA, 10, "Control");
        Tft::field(3, 12, 110, 1, Theme::LABEL, 20, "booting...");
        Tft::field(4, 12, 130, 1, Theme::LABEL, 20, "v2.1.0");
    }
};

// =============================================================================
//  Status - all four channels at a glance. The default screen.
// =============================================================================
class StatusScreen : public Screen {
public:
    const char* name() const override { return "Status"; }
    void enter() override { _active = false; _sel = 0; }

    bool onEvent(KnobEvent e) override {
        if (e == KnobEvent::LONG_PRESS) {
            if (!_active) return false;
            _active = false; Tft::invalidate(); return true;
        }
        if (e == KnobEvent::CLICK) {
            if (!_active) { _active = true; Tft::invalidate(); return true; }
            _openChannel = _sel;          // Ui picks this up and switches
            _active = false;
            return true;
        }
        if (!_active) return false;
        _sel = (uint8_t)((_sel + 4 + (e == KnobEvent::TURN_CW ? 1 : -1)) % 4);
        return true;
    }

    // -1 when nothing was requested; consumed by Ui.
    int8_t takeChannelRequest() { int8_t c = _openChannel; _openChannel = -1; return c; }

    void draw(const Snapshot& s) override {
        const char* act = (s.animState == ANIMCOM_STATE_RUN_AUTO) ? "RUNNING"
                        : (s.animState == ANIMCOM_STATE_MANUAL)   ? "MASTER"
                                                                  : "STOPPED";
        Tft::field(0, X0, rowY(0), 2,
                   (s.animState == ANIMCOM_STATE_RUN_AUTO) ? Theme::RUN : Theme::IDLE,
                   9, "%s", act);
        // While running, the step's name beats the program name, which the
        // About screen already shows.
        const StationProgram* prog = AnimationEngine::program();
        const char* label = (prog && s.animStepRunning && s.animStep < prog->stepCount)
                            ? prog->steps[s.animStep].label : nullptr;
        if (label) {
            Tft::field(1, X0, rowY(2), 1, Theme::LABEL, 21, "%u/%u %-15.15s",
                       s.animStep + 1, s.animSteps, label);
        } else {
            Tft::field(1, X0, rowY(2), 1, Theme::LABEL, 21, "%-8s step %u/%u",
                       AnimationEngine::programName(),
                       s.animSteps ? s.animStep + 1 : 0, s.animSteps);
        }
        Tft::field(2, X0, rowY(3), 1, Theme::LABEL, 21, "intensity     %3u%%",
                   s.animIntensity);

        Tft::rule(rowY(4) + 2);

        for (uint8_t ch = 0; ch < 4; ch++) {
            drawChannelRow((uint8_t)(3 + ch), (uint8_t)(5 + ch), ch, s,
                           _active && _sel == ch);
        }

        Tft::rule(rowY(9) + 2);

        Tft::field(7, X0, rowY(10), 1,
                   s.linkOnline ? Theme::RUN : Theme::CAUTION, 21,
                   "master     %-8s", s.linkOnline ? "online" : "silent");
        Tft::field(8, X0, rowY(11), 1,
                   s.faultsActive ? Theme::FAULT : Theme::LABEL, 21,
                   "faults     %-8s", s.faultsActive ? "ACTIVE" : "none");
        Tft::field(9, X0, rowY(12), 1, Theme::LABEL, 21,
                   _active ? "click: open channel" : "click: select");
    }

private:
    bool    _active = false;
    uint8_t _sel = 0;
    int8_t  _openChannel = -1;
};

// =============================================================================
//  Channel - one channel in detail; click steps to the next
// =============================================================================
class ChannelScreen : public Screen {
public:
    const char* name() const override { return _title; }
    void enter() override { refreshTitle(); }
    void select(uint8_t ch) { _ch = (uint8_t)(ch % 4); refreshTitle(); }

    bool onEvent(KnobEvent e) override {
        if (e != KnobEvent::CLICK) return false;
        _ch = (uint8_t)((_ch + 1) % 4);
        refreshTitle();
        Tft::invalidate();
        return true;
    }

    void draw(const Snapshot& s) override {
        if (_ch >= Board::NUM_MOTORS) { drawServo(s); return; }

        const MotorSnap& m = s.motor[_ch];
        const MotorSettings& cfg = Settings::d.motor[_ch];
        static const char* kEnc[] = {"none", "quad", "as5600"};

        Tft::field(0, X0, rowY(0), 1, Theme::LABEL, 21, "%s + %s",
                   m.backend == BACKEND_ROBOCLAW ? "roboclaw"
                 : m.backend == BACKEND_BTS7960  ? "bts7960" : "not fitted",
                   kEnc[cfg.encoderType < 3 ? cfg.encoderType : 0]);
        Tft::rule(rowY(1) + 2);

        ChannelState c = channelState(s, _ch);
        Tft::field(1, X0, rowY(2), 1, c.colour,  21, "status    %s", c.token);
        Tft::field(2, X0, rowY(3), 1, Theme::DATA, 21, "position %10.2f", m.posDeg);
        Tft::field(3, X0, rowY(4), 1, Theme::DATA, 21, "target   %10.2f", m.target);
        Tft::field(4, X0, rowY(5), 1, Theme::DATA, 21, "speed    %10.2f", m.velDps);
        Tft::field(5, X0, rowY(6), 1, Theme::DATA, 21, "encoder  %10ld", (long)m.encCounts);
        if (m.backend == BACKEND_BTS7960) {
            Tft::field(6, X0, rowY(7), 1, Theme::DATA, 21, "duty     %9.1f%%", m.outDutyPct);
        } else {
            Tft::field(6, X0, rowY(7), 1, Theme::DATA, 21, "command  %10ld", (long)m.cmdQpps);
        }

        Tft::rule(rowY(8) + 2);
        static const char* kPhase[] = {"idle", "release", "seek", "settle",
                                       "offset", "done", "FAILED"};
        Tft::field(7, X0, rowY(9), 1,
                   s.homed[_ch] ? Theme::RUN : Theme::LABEL, 21, "home     %s%s",
                   s.homeEligible[_ch] ? kPhase[s.homePhase[_ch] < 7 ? s.homePhase[_ch] : 0]
                                       : "not cfg",
                   s.homed[_ch] ? " ok" : "");
        Tft::field(8, X0, rowY(10), 1,
                   s.endstopTripped[_ch] ? Theme::CAUTION : Theme::LABEL, 21,
                   "endstop  %s", s.endstopTripped[_ch] ? "MADE" : "open");
        Tft::field(9, X0, rowY(12), 1, Theme::LABEL, 21, "click: next channel");
    }

private:
    void drawServo(const Snapshot& s) {
        uint8_t v = _ch - Board::NUM_MOTORS;
        const ServoSettings& sv = Settings::d.servo[v];
        bool fitted = s.servoFitted[v];

        Tft::field(0, X0, rowY(0), 1, Theme::LABEL, 21, "%s",
                   fitted ? "rc servo" : "not fitted");
        Tft::rule(rowY(1) + 2);
        if (fitted) {
            Tft::field(1, X0, rowY(2), 1, Theme::RUN,  21, "status    POS");
            Tft::field(2, X0, rowY(3), 1, Theme::DATA, 21, "target   %10.1f", s.servoTarget[v]);
            Tft::field(3, X0, rowY(4), 1, Theme::DATA, 21, "actual   %10.1f", s.servoActual[v]);
            Tft::field(4, X0, rowY(5), 1, Theme::LABEL, 21, "limits %5.0f -%5.0f",
                       sv.minDeg, sv.maxDeg);
            Tft::field(5, X0, rowY(6), 1, Theme::LABEL, 21, "slew     %8.0f/s", sv.slewDpsMax);
        } else {
            Tft::field(1, X0, rowY(2), 1, Theme::LABEL, 21, "status    NONE");
            Tft::field(2, X0, rowY(3), 1, Theme::LABEL, 21, "set s%u.type servo", v + 3);
            for (uint8_t i = 3; i <= 5; i++) Tft::field(i, X0, rowY(i + 1), 1, Theme::BG, 21, "");
        }
        for (uint8_t i = 6; i <= 8; i++) Tft::field(i, X0, rowY(i + 1), 1, Theme::BG, 21, "");
        Tft::field(9, X0, rowY(12), 1, Theme::LABEL, 21, "click: next channel");
    }

    void refreshTitle() { snprintf(_title, sizeof(_title), "Chan %s", channelName(_ch)); }

    uint8_t _ch = 0;
    char    _title[12] = "Chan M1";
};

// =============================================================================
//  Homing - progress, and start or halt it
// =============================================================================
class HomingScreen : public Screen {
public:
    const char* name() const override { return "Homing"; }

    bool onEvent(KnobEvent e) override {
        if (e != KnobEvent::CLICK) return false;
        Snapshot s = SharedState::read();
        if (s.homingRunning) StateMachine::requestHomeHalt();
        else                 StateMachine::requestHome();
        Tft::invalidate();
        return true;
    }

    void draw(const Snapshot& s) override {
        static const char* kPhase[] = {"idle", "release", "seek", "settle",
                                       "offset", "done", "FAILED"};
        uint8_t row = 0;
        for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
            uint8_t ph = s.homePhase[m] < 7 ? s.homePhase[m] : 0;
            uint16_t col = (ph == 6) ? Theme::FAULT
                         : s.homed[m] ? Theme::RUN
                         : (ph >= 1 && ph <= 4) ? Theme::CAUTION : Theme::LABEL;
            Tft::field((uint8_t)(m * 4 + 0), X0, rowY(row++), 1, col, 21,
                       "M%u  %-8s%s", m + 1,
                       s.homeEligible[m] ? kPhase[ph] : "not cfg",
                       s.homed[m] ? " homed" : "");
            Tft::field((uint8_t)(m * 4 + 1), X0, rowY(row++), 1, Theme::DATA, 21,
                       "    pos  %10.1f", s.motor[m].posDeg);
            Tft::field((uint8_t)(m * 4 + 2), X0, rowY(row++), 1,
                       s.endstopTripped[m] ? Theme::CAUTION : Theme::LABEL, 21,
                       "    switch  %-7s", s.endstopTripped[m] ? "MADE" : "open");
            row++;
        }

        Tft::rule(rowY(row) + 2);
        row++;
        Tft::field(10, X0, rowY(row), 1,
                   s.homingRunning ? Theme::CAUTION : Theme::LABEL, 21,
                   s.homingRunning ? "click: HALT homing" : "click: start homing");
    }
};

// =============================================================================
//  Manual - the operator drives a channel
// =============================================================================
class ManualScreen : public Screen {
public:
    const char* name() const override { return "Manual"; }
    void enter() override { _active = false; _armed = false; _sel = 0; }

    void leave() override {
        JogBus::clearAll();
        StateMachine::requestManual(false);
        _active = _armed = false;
    }

    bool onEvent(KnobEvent e) override {
        if (e == KnobEvent::LONG_PRESS) {
            if (_armed)  { disarm(); return true; }
            if (_active) { _active = false;
                           StateMachine::requestManual(false);
                           Tft::invalidate(); return true; }
            return false;
        }
        if (e == KnobEvent::CLICK) {
            if (!_active) {
                if (!StateMachine::requestManual(true)) { _refused = true; return true; }
                _refused = false;
                _active = true;
                Tft::invalidate();
            } else if (!_armed) arm();
            else                disarm();
            return true;
        }
        if (!_active) return false;
        int8_t dir = (e == KnobEvent::TURN_CW) ? 1 : -1;
        if (!_armed) _sel = (uint8_t)((_sel + 4 + dir) % 4);
        else         adjust(dir);
        return true;
    }

    void draw(const Snapshot& s) override {
        Tft::field(0, X0, rowY(0), 1,
                   _refused ? Theme::FAULT : (_active ? Theme::MANUAL : Theme::LABEL), 21,
                   _refused ? "refused in this state"
                            : (_active ? (_armed ? "ARMED - knob drives" : "pick a channel")
                                       : "click to take control"));
        Tft::rule(rowY(1) + 2);

        for (uint8_t ch = 0; ch < 4; ch++) {
            bool cursor = _active && !_armed && _sel == ch;
            bool armed  = _armed && _sel == ch;
            if (armed) {
                Tft::field((uint8_t)(1 + ch), X0, rowY((uint8_t)(2 + ch)), 1,
                           Theme::MANUAL, 21, ">%-2s %-4s%13.1f",
                           channelName(ch), jogLabel(ch), value(ch));
            } else {
                drawChannelRow((uint8_t)(1 + ch), (uint8_t)(2 + ch), ch, s, cursor);
            }
        }

        Tft::rule(rowY(6) + 2);
        Tft::field(5, X0, rowY(7), 1, Theme::LABEL, 21, "armed   %s",
                   _armed ? channelName(_sel) : "-");
        Tft::field(6, X0, rowY(8), 1, Theme::LABEL, 21, "step    %s", stepLabel(_sel));
        Tft::field(7, X0, rowY(10), 1, Theme::LABEL, 21,
                   _armed ? "click: release" : "click: arm");
        Tft::field(8, X0, rowY(11), 1, Theme::LABEL, 21, "hold:  exit manual");
    }

private:
    const char* jogLabel(uint8_t ch) {
        if (ch >= Board::NUM_MOTORS) return "deg";
        static const char* n[] = {"duty", "vel", "pos"};
        uint8_t j = Settings::d.motor[ch].jogMode;
        return n[j < 3 ? j : 1];
    }
    const char* stepLabel(uint8_t ch) {
        if (ch >= Board::NUM_MOTORS) return "5 deg";
        switch ((JogMode)Settings::d.motor[ch].jogMode) {
            case JogMode::DUTY: return "2 %";
            case JogMode::POSITION: return "5 deg";
            default: return "5 deg/s";
        }
    }
    float value(uint8_t ch) {
        return (ch < Board::NUM_MOTORS) ? _val[ch] : _servoVal[ch - Board::NUM_MOTORS];
    }

    void arm() {
        _armed = true;
        if (_sel < Board::NUM_MOTORS) { _val[_sel] = 0.0f; applyMotor(); }
        else {
            uint8_t v = _sel - Board::NUM_MOTORS;
            _servoVal[v] = Settings::d.servo[v].startupDeg;
            JogBus::setServo(v, true, _servoVal[v]);
        }
        Tft::invalidate();
    }
    void disarm() {
        if (_sel < Board::NUM_MOTORS) JogBus::set(_sel, JogKind::NONE, 0.0f);
        else JogBus::setServo(_sel - Board::NUM_MOTORS, false, 0.0f);
        _armed = false;
        Tft::invalidate();
    }
    void adjust(int8_t dir) {
        if (_sel < Board::NUM_MOTORS) {
            const MotorSettings& cfg = Settings::d.motor[_sel];
            float step = (cfg.jogMode == (uint8_t)JogMode::DUTY) ? 2.0f : 5.0f;
            _val[_sel] += step * dir;
            applyMotor();
        } else {
            uint8_t v = _sel - Board::NUM_MOTORS;
            const ServoSettings& sv = Settings::d.servo[v];
            _servoVal[v] = constrain(_servoVal[v] + 5.0f * dir, sv.minDeg, sv.maxDeg);
            JogBus::setServo(v, true, _servoVal[v]);
        }
    }
    void applyMotor() {
        const MotorSettings& cfg = Settings::d.motor[_sel];
        switch ((JogMode)cfg.jogMode) {
            case JogMode::DUTY:
                _val[_sel] = constrain(_val[_sel], -100.0f, 100.0f);
                JogBus::set(_sel, JogKind::DUTY, _val[_sel]); break;
            case JogMode::POSITION:
                _val[_sel] = constrain(_val[_sel], cfg.travelMinDeg, cfg.travelMaxDeg);
                JogBus::set(_sel, JogKind::POSITION, _val[_sel]); break;
            default:
                _val[_sel] = constrain(_val[_sel], -cfg.maxVelDps, cfg.maxVelDps);
                JogBus::set(_sel, JogKind::VELOCITY, _val[_sel]); break;
        }
    }

    bool    _active = false, _armed = false, _refused = false;
    uint8_t _sel = 0;
    float   _val[Board::NUM_MOTORS] = {0.0f, 0.0f};
    float   _servoVal[Board::NUM_SERVOS] = {90.0f, 90.0f};
};

// =============================================================================
//  Faults - named causes, acknowledge
// =============================================================================
class FaultScreen : public Screen {
public:
    const char* name() const override { return "Faults"; }

    bool onEvent(KnobEvent e) override {
        if (e != KnobEvent::CLICK) return false;
        _ack = StateMachine::requestFaultAck() ? 1 : 2;
        _ackMs = millis();
        Tft::invalidate();
        return true;
    }

    void draw(const Snapshot& s) override {
        uint8_t row = 0, slot = 0;
        if (!s.faultsActive && !s.faultsLatched) {
            Tft::field(slot++, X0, rowY(row++), 1, Theme::RUN, 21, "no faults");
        } else {
            for (uint8_t b = 0; b < FAULT_COUNT && slot < 7; b++) {
                uint32_t mask = 1u << b;
                bool act = (s.faultsActive & mask) != 0;
                if (!act && !(s.faultsLatched & mask)) continue;
                Tft::field(slot++, X0, rowY(row++), 1,
                           act ? Theme::FAULT : Theme::CAUTION, 21,
                           "%c%s", act ? '!' : ' ', Faults::name((FaultBit)b));
            }
        }
        while (slot < 7) Tft::field(slot++, X0, rowY(row++), 1, Theme::BG, 21, "");

        Tft::rule(rowY(8) + 2);
        Tft::field(7, X0, rowY(9), 1, Theme::LABEL, 21, "motors  %s",
                   s.state == SysState::FAULT ? "coasting" : "normal");
        Tft::field(8, X0, rowY(10), 1, Theme::LABEL, 21, "E-stop  %s",
                   s.estopHalted ? "asserted" : "released");

        const char* hint = "click: acknowledge";
        uint16_t col = Theme::LABEL;
        if (_ack && millis() - _ackMs < 2500) {
            hint = (_ack == 1) ? "acknowledged" : "cause still active";
            col  = (_ack == 1) ? Theme::RUN : Theme::FAULT;
        } else {
            _ack = 0;
        }
        Tft::field(9, X0, rowY(12), 1, col, 21, "%s", hint);
    }

private:
    uint8_t  _ack = 0;
    uint32_t _ackMs = 0;
};

// =============================================================================
//  Link - AnimCom health and station identity
// =============================================================================
class LinkScreen : public Screen {
public:
    const char* name() const override { return "Link"; }

    void draw(const Snapshot& s) override {
        Tft::field(0, X0, rowY(0), 1,
                   s.linkOnline ? Theme::RUN : Theme::CAUTION, 21,
                   "master     %-8s", s.linkOnline ? "online" : "silent");
        Tft::rule(rowY(1) + 2);
        Tft::field(1, X0, rowY(2), 1, Theme::DATA, 21, "rx frames %9lu",
                   (unsigned long)s.animRxFrames);
        Tft::field(2, X0, rowY(3), 1,
                   s.animCrcErrors ? Theme::CAUTION : Theme::DATA, 21,
                   "crc errs  %9lu", (unsigned long)s.animCrcErrors);
        Tft::field(3, X0, rowY(4), 1, Theme::DATA, 21, "seq gaps  %9lu",
                   (unsigned long)s.animSeqGaps);
        Tft::rule(rowY(5) + 2);
        Tft::field(4, X0, rowY(6), 1, Theme::DATA, 21, "station   %9u",
                   Settings::activeStationId());
        Tft::field(5, X0, rowY(7), 1, Theme::DATA, 21, "program %11s",
                   AnimationEngine::programName());
        Tft::field(6, X0, rowY(8), 1, Theme::DATA, 21, "autorun %11s",
                   Settings::d.autoRun ? "on" : "off");
        Tft::rule(rowY(9) + 2);

        // Boot-time information, kept readable long after boot.
        char ver[40];
        RoboclawChannel::getVersion(ver, sizeof(ver));
        for (char* p = ver; *p; p++) if (*p == '\n' || *p == '\r') { *p = '\0'; break; }
        if (Board::hasRoboclaw()) {
            Tft::field(7, X0, rowY(10), 1,
                       s.rcBusOnline ? Theme::RUN : Theme::CAUTION, 21,
                       "roboclaw  %9s", s.rcBusOnline ? "online" : "offline");
            Tft::field(8, X0, rowY(11), 1, Theme::LABEL, 21, "%s", ver[0] ? ver : "-");
        } else {
            Tft::field(7, X0, rowY(10), 1, Theme::DATA, 21, "board  %12s",
                       Board::modelName(Board::model()));
            Tft::field(8, X0, rowY(11), 1, Theme::LABEL, 21, "no roboclaw on board");
        }
        Tft::field(9, X0, rowY(12), 1, Theme::LABEL, 21, "loop max %7luus",
                   (unsigned long)s.loopMaxUs);
    }
};

// =============================================================================
//  Local speed - the ONLY screen of a stand-alone station (e.g. the Volcano)
//
//  Click toggles run / stop; turning sets the speed. With a fault active a
//  click acknowledges it instead, so the operator is never stuck.
// =============================================================================
class LocalSpeedScreen : public Screen {
public:
    const char* name() const override { return AnimationEngine::programName(); }

    void setup(const LocalSpeed* spec) {
        _spec = spec;
        LocalControl::begin(spec->defaultRpm, Settings::d.autoRun != 0);
    }

    bool onEvent(KnobEvent e) override {
        if (!_spec) return true;
        if (e == KnobEvent::CLICK) {
            Snapshot s = SharedState::read();
            if (s.state == SysState::FAULT || s.faultsActive || s.faultsLatched) {
                StateMachine::requestFaultAck();
            } else {
                LocalControl::setRunning(!LocalControl::running());
            }
            Tft::invalidate();
        } else if (e == KnobEvent::TURN_CW || e == KnobEvent::TURN_CCW) {
            // The knob reports CCW for a clockwise turn on this panel, so speed
            // goes up on TURN_CCW: clockwise = faster, as an operator expects.
            float step = (e == KnobEvent::TURN_CCW) ? _spec->stepRpm : -_spec->stepRpm;
            LocalControl::setRpm(constrain(LocalControl::rpm() + step,
                                           _spec->minRpm, _spec->maxRpm));
        }
        return true;                       // there is nowhere else to go
    }

    void draw(const Snapshot& s) override {
        bool run = LocalControl::running();
        bool fault = s.state == SysState::FAULT || s.faultsActive;
        Tft::field(0, X0, rowY(0), 2, fault ? Theme::FAULT : (run ? Theme::RUN : Theme::IDLE),
                   10, "%s", fault ? "FAULT" : (run ? "RUNNING" : "STOPPED"));

        Tft::rule(rowY(2) + 2);
        Tft::field(1, X0, rowY(3), 1, Theme::LABEL, 21, "speed");
        Tft::field(2, X0, rowY(4), 3, Theme::DATA, 4, "%4.1f", LocalControl::rpm());
        Tft::field(3, X0 + 13 * Tft::CHAR_W, rowY(5), 1, Theme::LABEL, 8, "RPM");

        float actual = s.motor[0].velDps / 6.0f;
        Tft::field(4, X0, rowY(7), 1, Theme::DATA, 21, "actual   %6.1f RPM", fabsf(actual));
        Tft::field(5, X0, rowY(8), 1, Theme::LABEL, 21, "range   %4.1f-%4.1f",
                   _spec ? _spec->minRpm : 0.0f, _spec ? _spec->maxRpm : 0.0f);

        Tft::rule(rowY(9) + 2);
        if (s.faultsActive || s.faultsLatched) {
            Tft::field(6, X0, rowY(10), 1, s.faultsActive ? Theme::FAULT : Theme::CAUTION, 21,
                       "%-21.21s", firstFault(s));
            Tft::field(7, X0, rowY(11), 1, Theme::LABEL, 21, "click: acknowledge");
            Tft::field(8, X0, rowY(12), 1, Theme::LABEL, 21, "");
        } else {
            Tft::field(6, X0, rowY(10), 1, Theme::LABEL, 21, "turn:  speed");
            Tft::field(7, X0, rowY(11), 1, Theme::LABEL, 21, "click: %s", run ? "stop" : "run");
            Tft::field(8, X0, rowY(12), 1, Theme::LABEL, 21, "");
        }
    }

private:
    static const char* firstFault(const Snapshot& s) {
        for (uint8_t b = 0; b < FAULT_COUNT; b++) {
            if ((s.faultsActive | s.faultsLatched) & (1u << b)) return Faults::name((FaultBit)b);
        }
        return "";
    }

    const LocalSpeed* _spec = nullptr;
};

// =============================================================================

static BootScreen    g_boot;
static LocalSpeedScreen g_local;
static StatusScreen  g_status;
static ChannelScreen g_channel;
static HomingScreen  g_homing;
static ManualScreen  g_manual;
static FaultScreen   g_faults;
static LinkScreen    g_link;

Screen* screens_get(uint8_t id) {
    switch (id) {
        case SCREEN_STATUS:  return &g_status;
        case SCREEN_CHANNEL: return &g_channel;
        case SCREEN_HOMING:  return &g_homing;
        case SCREEN_MANUAL:  return &g_manual;
        case SCREEN_FAULTS:  return &g_faults;
        case SCREEN_LINK:    return &g_link;
        case SCREEN_SETTINGS:return screens_settings();
        default:             return &g_status;
    }
}

Screen* screens_boot() { return &g_boot; }

Screen* screens_local() {
    static bool checked = false;
    static bool isLocal = false;
    if (!checked) {
        checked = true;
        const StationProgram* p = stations_find(Settings::activeStationId());
        if (p && p->local) { g_local.setup(p->local); isLocal = true; }
    }
    return isLocal ? &g_local : nullptr;
}

int8_t screens_takeChannelRequest() { return g_status.takeChannelRequest(); }
void   screens_selectChannel(uint8_t ch) { g_channel.select(ch); }
