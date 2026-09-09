#include "Screens.h"
#include "Theme.h"
#include "../animation/AnimationEngine.h"
#include "../comms/AnimComProtocol.h"
#include "../comms/AnimComSlave.h"
#include "../drivers/Tft.h"
#include "../system/Faults.h"
#include "../system/JogBus.h"
#include "../system/Settings.h"
#include "../system/StateMachine.h"

// Layout constants. Rows are a fixed pitch so every screen lines up - the old
// interface's drifting field positions were part of why it read as clutter.
static constexpr int16_t X0     = 4;
static constexpr int16_t Y0     = Tft::BANNER_H + 4;
static constexpr int16_t ROW    = 11;
static constexpr int16_t ROW_BIG = 18;

static int16_t rowY(uint8_t row) { return Y0 + row * ROW; }

static const char* kModeShort[] = {"STOP", "VEL", "POS", "DUTY", "FREE"};
static const char* kJogNames[]  = {"duty", "vel", "pos"};

// Colour for a motor row: what the channel is doing right now.
static uint16_t motorColour(const MotorSnap& m) {
    switch ((ChannelMode)m.mode) {
        case ChannelMode::VELOCITY:
        case ChannelMode::POSITION:
        case ChannelMode::DUTY:   return Theme::RUN;
        case ChannelMode::STOP:   return Theme::IDLE;
        default:                  return Theme::LABEL;   // coasting = released
    }
}

// =============================================================================
//  Home - "is this station healthy and running?"
// =============================================================================
class HomeScreen : public Screen {
public:
    const char* name() const override { return "HOME"; }

    void draw(const Snapshot& s) override {
        // What the show is doing, in the largest type on the screen.
        const char* act = (s.animState == ANIMCOM_STATE_RUN_AUTO) ? "RUNNING"
                        : (s.animState == ANIMCOM_STATE_MANUAL)   ? "MASTER"
                                                                  : "STOPPED";
        uint16_t actCol = (s.animState == ANIMCOM_STATE_RUN_AUTO) ? Theme::RUN
                                                                  : Theme::IDLE;
        Tft::field(0, X0, Y0, 2, actCol, 9, "%s", act);

        Tft::field(1, X0, Y0 + ROW_BIG, 1, Theme::LABEL, 21, "%s  %u%%  step %u/%u",
                   AnimationEngine::programName(), s.animIntensity,
                   s.animSteps ? s.animStep + 1 : 0, s.animSteps);

        Tft::rule(Y0 + ROW_BIG + 12);

        // One line per high-power motor: mode, where it is, where it is going.
        uint8_t row = 3;
        for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
            const MotorSnap& ms = s.motor[m];
            int16_t y = rowY(row++);
            if (ms.backend == BACKEND_NONE) {
                Tft::field(2 + m * 4, X0, y, 1, Theme::LABEL, 20, "M%u  not fitted", m + 1);
                Tft::field(3 + m * 4, X0, y, 1, Theme::BG, 0, "");
                continue;
            }
            Tft::field(2 + m * 4, X0, y, 1, motorColour(ms), 10, "M%u %-4s",
                       m + 1, kModeShort[ms.mode < 5 ? ms.mode : 4]);
            Tft::field(3 + m * 4, X0 + 60, y, 1, Theme::DATA, 11, "%6.1f", ms.posDeg);
            // Endstop dot: lit only when the switch is actually made.
            Tft::dot(4 + m * 4, Tft::W - 10, y + 3,
                     s.endstopTripped[m] ? Theme::CAUTION : Theme::RULE);
            row++;   // spacer row keeps the two motors visually separate
        }

        Tft::rule(rowY(row) - 3);
        row++;

        Tft::field(10, X0, rowY(row), 1, Theme::LABEL, 21, "S3 %5.0f   S4 %5.0f",
                   s.servoTarget[0], s.servoTarget[1]);
        row++;

        Tft::field(11, X0, rowY(row), 1,
                   s.linkOnline ? Theme::RUN : Theme::CAUTION, 21,
                   "MASTER %s", s.linkOnline ? "online" : "silent");
        row++;

        uint32_t f = s.faultsActive;
        Tft::field(12, X0, rowY(row), 1, f ? Theme::FAULT : Theme::LABEL, 21,
                   f ? "FAULTS ACTIVE" : "no faults");
    }
};

// =============================================================================
//  Motors - the numbers behind the home screen's summary
// =============================================================================
class MotorScreen : public Screen {
public:
    const char* name() const override { return "MOTOR"; }
    void enter() override { _sel = 0; }

    bool onEvent(KnobEvent e) override {
        // Turning swaps which motor is detailed only while there are two to
        // show; otherwise the turn belongs to the screen ring.
        if (Board::NUM_MOTORS < 2) return false;
        if (e == KnobEvent::CLICK) { _sel = (uint8_t)((_sel + 1) % Board::NUM_MOTORS); return true; }
        return false;
    }

    void draw(const Snapshot& s) override {
        const MotorSnap& m = s.motor[_sel];
        Tft::field(0, X0, Y0, 2, Theme::DATA, 9, "M%u", _sel + 1);
        Tft::field(1, X0 + 40, Y0 + 4, 1, Theme::LABEL, 14,
                   m.backend == BACKEND_ROBOCLAW ? "roboclaw"
                 : m.backend == BACKEND_BTS7960  ? "bts7960" : "not fitted");

        uint8_t row = 2;
        Tft::field(2, X0, rowY(row++), 1, motorColour(m), 21, "mode   %s",
                   kModeShort[m.mode < 5 ? m.mode : 4]);
        Tft::field(3, X0, rowY(row++), 1, Theme::DATA, 21, "pos    %8.2f", m.posDeg);
        Tft::field(4, X0, rowY(row++), 1, Theme::DATA, 21, "target %8.2f", m.target);
        Tft::field(5, X0, rowY(row++), 1, Theme::DATA, 21, "vel    %8.2f", m.velDps);
        Tft::field(6, X0, rowY(row++), 1, Theme::DATA, 21, "enc  %10ld", (long)m.encCounts);
        if (m.backend == BACKEND_BTS7960) {
            Tft::field(7, X0, rowY(row++), 1, Theme::DATA, 21, "duty   %7.1f%%", m.outDutyPct);
        } else {
            Tft::field(7, X0, rowY(row++), 1, Theme::DATA, 21, "cmd  %8ld qpps", (long)m.cmdQpps);
        }

        Tft::rule(rowY(row) - 3);
        row++;

        static const char* kHomePhase[] = {"idle", "release", "seek", "settle",
                                           "offset", "done", "FAILED"};
        uint16_t hc = s.homed[_sel] ? Theme::RUN
                    : (s.homePhase[_sel] == 6) ? Theme::FAULT : Theme::LABEL;
        Tft::field(8, X0, rowY(row++), 1, hc, 21, "home   %s%s",
                   s.homeEligible[_sel] ? kHomePhase[s.homePhase[_sel] < 7 ? s.homePhase[_sel] : 0]
                                        : "not cfg",
                   s.homed[_sel] ? " ok" : "");
        Tft::field(9, X0, rowY(row++), 1,
                   s.endstopTripped[_sel] ? Theme::CAUTION : Theme::LABEL, 21,
                   "endstop %s", s.endstopTripped[_sel] ? "MADE" : "open");

        Tft::field(10, X0, rowY(row + 1), 1, Theme::LABEL, 21, "click: other motor");
    }

private:
    uint8_t _sel = 0;
};

// =============================================================================
//  Manual - the operator drives a channel directly
//
//  Two interaction levels, matching the shared grammar: click to capture the
//  knob and step through channels, click again to arm one, then the knob
//  adjusts it. Long press always steps back out, and leaving the screen
//  always releases the motors.
// =============================================================================
class ManualScreen : public Screen {
public:
    const char* name() const override { return "MANUAL"; }

    void enter() override { _active = false; _armed = false; _sel = 0; }

    void leave() override {
        // Never leave a channel driving because the operator turned away.
        JogBus::clearAll();
        StateMachine::requestManual(false);
        _active = false;
        _armed = false;
    }

    bool onEvent(KnobEvent e) override {
        const uint8_t nItems = Board::NUM_MOTORS + Board::NUM_SERVOS;

        if (e == KnobEvent::LONG_PRESS) {
            if (_armed)      { disarm(); return true; }
            if (_active)     { _active = false;
                               StateMachine::requestManual(false);
                               Tft::invalidate(); return true; }
            return false;                     // fall through to the screen ring
        }

        if (e == KnobEvent::CLICK) {
            if (!_active) {
                // Entering manual asks the state machine for control; it can
                // refuse (during BOOT, HOME or FAULT) and we must respect that.
                if (!StateMachine::requestManual(true)) return true;
                _active = true;
                Tft::invalidate();
            } else if (!_armed) {
                arm();
            } else {
                disarm();
            }
            return true;
        }

        if (!_active) return false;           // ring still owns the knob

        int8_t dir = (e == KnobEvent::TURN_CW) ? 1 : -1;
        if (!_armed) {
            _sel = (uint8_t)((_sel + nItems + dir) % nItems);
        } else {
            adjust(dir);
        }
        return true;
    }

    void draw(const Snapshot& s) override {
        Tft::field(0, X0, Y0, 1, _active ? Theme::MANUAL : Theme::LABEL, 21,
                   _active ? (_armed ? "ARMED - knob drives" : "select a channel")
                           : "click to take control");
        Tft::rule(Y0 + 12);

        uint8_t row = 2;
        for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
            bool cursor = _active && !_armed && _sel == m;
            bool armed  = _armed && _sel == m;
            uint16_t col = armed ? Theme::MANUAL : (cursor ? Theme::DATA : Theme::LABEL);
            const MotorSettings& cfg = Settings::d.motor[m];
            Tft::field(1 + m, X0, rowY(row++), 1, col, 21, "%c M%u %-4s %8.1f",
                       cursor || armed ? '>' : ' ', m + 1,
                       kJogNames[cfg.jogMode < 3 ? cfg.jogMode : 1],
                       _armed && _sel == m ? _value[m] : s.motor[m].posDeg);
        }
        for (uint8_t v = 0; v < Board::NUM_SERVOS; v++) {
            uint8_t item = Board::NUM_MOTORS + v;
            bool cursor = _active && !_armed && _sel == item;
            bool armed  = _armed && _sel == item;
            uint16_t col = armed ? Theme::MANUAL : (cursor ? Theme::DATA : Theme::LABEL);
            Tft::field(3 + v, X0, rowY(row++), 1, col, 21, "%c S%u  deg  %8.1f",
                       cursor || armed ? '>' : ' ', v + 3,
                       armed ? _servoValue[v] : s.servoTarget[v]);
        }

        Tft::rule(rowY(row) - 3);
        row++;
        Tft::field(5, X0, rowY(row++), 1, Theme::LABEL, 21,
                   _armed ? "click: release" : "click: arm");
        Tft::field(6, X0, rowY(row++), 1, Theme::LABEL, 21, "hold: back");
    }

private:
    void arm() {
        _armed = true;
        if (_sel < Board::NUM_MOTORS) {
            _value[_sel] = 0.0f;              // always start from standstill
            applyMotor();
        } else {
            uint8_t v = _sel - Board::NUM_MOTORS;
            _servoValue[v] = Settings::d.servo[v].startupDeg;
            JogBus::setServo(v, true, _servoValue[v]);
        }
        Tft::invalidate();
    }

    void disarm() {
        if (_sel < Board::NUM_MOTORS) JogBus::set(_sel, JogKind::NONE, 0.0f);
        else                          JogBus::setServo(_sel - Board::NUM_MOTORS, false, 0.0f);
        _armed = false;
        Tft::invalidate();
    }

    void adjust(int8_t dir) {
        if (_sel < Board::NUM_MOTORS) {
            const MotorSettings& cfg = Settings::d.motor[_sel];
            float step = (cfg.jogMode == (uint8_t)JogMode::DUTY) ? 2.0f
                       : (cfg.jogMode == (uint8_t)JogMode::POSITION) ? 5.0f
                       : 5.0f;
            _value[_sel] += step * dir;
            applyMotor();
        } else {
            uint8_t v = _sel - Board::NUM_MOTORS;
            const ServoSettings& sv = Settings::d.servo[v];
            _servoValue[v] = constrain(_servoValue[v] + 5.0f * dir, sv.minDeg, sv.maxDeg);
            JogBus::setServo(v, true, _servoValue[v]);
        }
    }

    void applyMotor() {
        const MotorSettings& cfg = Settings::d.motor[_sel];
        switch ((JogMode)cfg.jogMode) {
            case JogMode::DUTY:
                _value[_sel] = constrain(_value[_sel], -100.0f, 100.0f);
                JogBus::set(_sel, JogKind::DUTY, _value[_sel]);
                break;
            case JogMode::POSITION:
                _value[_sel] = constrain(_value[_sel], cfg.travelMinDeg, cfg.travelMaxDeg);
                JogBus::set(_sel, JogKind::POSITION, _value[_sel]);
                break;
            default:
                _value[_sel] = constrain(_value[_sel], -cfg.maxVelDps, cfg.maxVelDps);
                JogBus::set(_sel, JogKind::VELOCITY, _value[_sel]);
                break;
        }
    }

    bool  _active = false;    // screen owns the knob
    bool  _armed = false;     // a channel is being driven
    uint8_t _sel = 0;
    float _value[Board::NUM_MOTORS] = {0.0f, 0.0f};
    float _servoValue[Board::NUM_SERVOS] = {90.0f, 90.0f};
};

// =============================================================================
//  Config - the settings an operator changes in the field
//
//  Deliberately a small subset. Everything is editable on the console, and a
//  knob is a poor tool for entering floats; these are the values that get
//  changed at a float rather than at a bench.
// =============================================================================
class ConfigScreen : public Screen {
public:
    const char* name() const override { return "CONFIG"; }
    void enter() override { _active = false; _sel = 0; _dirty = false; }

    bool onEvent(KnobEvent e) override {
        if (e == KnobEvent::LONG_PRESS) {
            if (!_active) return false;
            _active = false;
            Tft::invalidate();
            return true;
        }
        if (e == KnobEvent::CLICK) {
            if (!_active) { _active = true; Tft::invalidate(); return true; }
            act();
            return true;
        }
        if (!_active) return false;
        int8_t dir = (e == KnobEvent::TURN_CW) ? 1 : -1;
        _sel = (uint8_t)((_sel + kItems + dir) % kItems);
        return true;
    }

    void draw(const Snapshot& s) override {
        (void)s;
        Tft::field(0, X0, Y0, 1, _active ? Theme::DATA : Theme::LABEL, 21,
                   _active ? "click to change" : "click to edit");
        Tft::rule(Y0 + 12);

        static const char* kAutorun[] = {"off", "on"};
        static const char* kHitPolicy[] = {"rehome", "fault", "warn"};

        uint8_t row = 2;
        drawItem(1, row++, 0, "station", "%u", Settings::d.stationId);
        drawItem(2, row++, 1, "autorun", "%s", kAutorun[Settings::d.autoRun ? 1 : 0]);
        drawItem(3, row++, 2, "endstop hit", "%s",
                 kHitPolicy[Settings::d.endstopHitPolicy < 3 ? Settings::d.endstopHitPolicy : 0]);
        drawItem(4, row++, 3, "re-home now", "%s", "press");
        drawItem(5, row++, 4, "save", "%s", _dirty ? "NEEDED" : "saved");

        Tft::rule(rowY(row) - 3);
        row++;
        Tft::field(6, X0, rowY(row), 1, Theme::LABEL, 21, "hold: back");
    }

private:
    static constexpr uint8_t kItems = 5;

    void drawItem(uint8_t slot, uint8_t row, uint8_t idx, const char* label,
                  const char* fmt, ...) {
        char val[14];
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(val, sizeof(val), fmt, ap);
        va_end(ap);
        bool cursor = _active && _sel == idx;
        uint16_t col = cursor ? Theme::DATA : Theme::LABEL;
        if (idx == 4 && _dirty) col = cursor ? Theme::CAUTION : Theme::CAUTION;
        Tft::field(slot, X0, rowY(row), 1, col, 21, "%c%-12s%s",
                   cursor ? '>' : ' ', label, val);
    }

    void act() {
        switch (_sel) {
            case 0:
                Settings::d.stationId = (uint8_t)(Settings::d.stationId % 254 + 1);
                _dirty = true;
                break;
            case 1:
                Settings::d.autoRun = Settings::d.autoRun ? 0 : 1;
                _dirty = true;
                break;
            case 2:
                Settings::d.endstopHitPolicy =
                    (uint8_t)((Settings::d.endstopHitPolicy + 1) % 3);
                _dirty = true;
                break;
            case 3:
                StateMachine::requestHome();
                break;
            case 4:
                Settings::save();
                _dirty = false;
                break;
            default: break;
        }
        Tft::invalidate();
    }

    bool    _active = false;
    bool    _dirty = false;
    uint8_t _sel = 0;
};

// =============================================================================
//  Faults - named causes, never a hex code
// =============================================================================
class FaultScreen : public Screen {
public:
    const char* name() const override { return "FAULT"; }

    bool onEvent(KnobEvent e) override {
        if (e != KnobEvent::CLICK) return false;
        _ackResult = StateMachine::requestFaultAck() ? 1 : 2;
        _ackShownMs = millis();
        Tft::invalidate();
        return true;
    }

    void draw(const Snapshot& s) override {
        uint32_t active = s.faultsActive;
        uint32_t latched = s.faultsLatched;

        if (!active && !latched) {
            Tft::field(0, X0, Y0, 1, Theme::RUN, 21, "no faults");
            for (uint8_t i = 1; i <= 8; i++) Tft::field(i, X0, rowY(i + 1), 1, Theme::BG, 21, "");
            return;
        }

        Tft::field(0, X0, Y0, 1, Theme::LABEL, 21, "ACTIVE / latched");
        uint8_t row = 2;
        uint8_t slot = 1;
        for (uint8_t b = 0; b < FAULT_COUNT && slot <= 8; b++) {
            uint32_t mask = 1u << b;
            if (!(active & mask) && !(latched & mask)) continue;
            bool isActive = (active & mask) != 0;
            Tft::field(slot++, X0, rowY(row++), 1,
                       isActive ? Theme::FAULT : Theme::CAUTION, 21,
                       "%c%s", isActive ? '!' : ' ', Faults::name((FaultBit)b));
        }
        while (slot <= 8) Tft::field(slot++, X0, rowY(row++), 1, Theme::BG, 21, "");

        Tft::rule(rowY(row) - 3);
        row++;
        const char* hint = "click: acknowledge";
        uint16_t col = Theme::LABEL;
        if (_ackResult && millis() - _ackShownMs < 2500) {
            hint = (_ackResult == 1) ? "acknowledged" : "cause still active";
            col  = (_ackResult == 1) ? Theme::RUN : Theme::FAULT;
        } else {
            _ackResult = 0;
        }
        Tft::field(9, X0, rowY(row), 1, col, 21, "%s", hint);
    }

private:
    uint8_t  _ackResult = 0;      // 0 none, 1 ok, 2 refused
    uint32_t _ackShownMs = 0;
};

// =============================================================================

static HomeScreen   g_home;
static MotorScreen  g_motors;
static ManualScreen g_manual;
static ConfigScreen g_config;
static FaultScreen  g_faults;

Screen* screens_get(uint8_t id) {
    switch (id) {
        case SCREEN_HOME:   return &g_home;
        case SCREEN_MOTORS: return &g_motors;
        case SCREEN_MANUAL: return &g_manual;
        case SCREEN_CONFIG: return &g_config;
        case SCREEN_FAULTS: return &g_faults;
        default:            return &g_home;
    }
}
