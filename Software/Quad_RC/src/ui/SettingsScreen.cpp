#include "Screens.h"
#include "Theme.h"
#include "../drivers/Tft.h"
#include "../system/Settings.h"
#include "../system/StateMachine.h"

// =============================================================================
//  Settings - editable configuration, two levels: group then item
//
//  A curated subset. Everything remains editable on the console, where a
//  keyboard beats a knob; what lives here is what gets changed at a float.
//  Groups mirror the console's cfg namespaces so the two agree.
// =============================================================================
static constexpr int16_t X0  = 1;   // see Screens.cpp: 21 chars need x<=2
static constexpr int16_t Y0  = 32;   // see Screens.cpp: row 12 must end by 159
static constexpr int16_t ROW = 10;
static_assert(Y0 + 12 * ROW + Tft::CHAR_H <= Tft::H,
              "body row 12 would run off the bottom of the panel");

static int16_t rowY(uint8_t r) { return Y0 + r * ROW; }

namespace {

enum ItemKind : uint8_t { ITEM_ENUM, ITEM_FLOAT, ITEM_U8, ITEM_ACTION };

struct Item {
    const char* label;
    ItemKind    kind;
    void*       ptr;
    const char* const* names;   // ITEM_ENUM
    uint8_t     nNames;
    float       step, lo, hi;   // ITEM_FLOAT / ITEM_U8
};

const char* kOnOff[]    = {"off", "on"};
const char* kJog[]      = {"duty", "vel", "pos"};
const char* kIdle[]     = {"coast", "hold"};
const char* kHitPolicy[]= {"rehome", "fault", "warn", "rest"};
const char* kServoType[]= {"servo", "none"};

// Actions are flagged by a null pointer plus a code in nNames.
enum ActionCode : uint8_t { ACT_SAVE = 1, ACT_HOME = 2, ACT_RELOAD = 3 };

Item      g_items[12];
uint8_t   g_nItems = 0;
char      g_groupTitle[14] = "Settings";

void add(const char* label, ItemKind k, void* p,
         const char* const* names = nullptr, uint8_t n = 0,
         float step = 1.0f, float lo = 0.0f, float hi = 0.0f) {
    if (g_nItems >= 12) return;
    g_items[g_nItems++] = Item{label, k, p, names, n, step, lo, hi};
}

void buildStation() {
    g_nItems = 0;
    add("station",  ITEM_U8,   &Settings::d.stationId, nullptr, 0, 1, 1, 254);
    add("autorun",  ITEM_ENUM, &Settings::d.autoRun, kOnOff, 2);
    add("endstop",  ITEM_ENUM, &Settings::d.endstopHitPolicy, kHitPolicy, 4);
    add("re-home",  ITEM_ACTION, nullptr, nullptr, ACT_HOME);
    add("reload",   ITEM_ACTION, nullptr, nullptr, ACT_RELOAD);
    add("SAVE",     ITEM_ACTION, nullptr, nullptr, ACT_SAVE);
}

void buildMotor(uint8_t m) {
    MotorSettings& s = Settings::d.motor[m];
    g_nItems = 0;
    add("jog",       ITEM_ENUM,  &s.jogMode, kJog, 3);
    add("idle",      ITEM_ENUM,  &s.idleHold, kIdle, 2);
    add("homestart", ITEM_ENUM,  &s.homeOnStart, kOnOff, 2);
    add("travelmin", ITEM_FLOAT, &s.travelMinDeg, nullptr, 0, 1.0f, -3600, 3600);
    add("travelmax", ITEM_FLOAT, &s.travelMaxDeg, nullptr, 0, 1.0f, -3600, 3600);
    add("traverse",  ITEM_FLOAT, &s.traverseVelDps, nullptr, 0, 5.0f, 1, 3600);
    add("maxvel",    ITEM_FLOAT, &s.maxVelDps, nullptr, 0, 5.0f, 1, 3600);
    add("accel",     ITEM_FLOAT, &s.accelDps2, nullptr, 0, 10.0f, 1, 10000);
    add("SAVE",      ITEM_ACTION, nullptr, nullptr, ACT_SAVE);
}

void buildServo(uint8_t v) {
    ServoSettings& s = Settings::d.servo[v];
    g_nItems = 0;
    add("type",    ITEM_ENUM,  &s.type, kServoType, 2);
    add("min",     ITEM_FLOAT, &s.minDeg, nullptr, 0, 1.0f, 0, 180);
    add("max",     ITEM_FLOAT, &s.maxDeg, nullptr, 0, 1.0f, 0, 180);
    add("startup", ITEM_FLOAT, &s.startupDeg, nullptr, 0, 1.0f, 0, 180);
    add("slew",    ITEM_FLOAT, &s.slewDpsMax, nullptr, 0, 5.0f, 1, 1000);
    add("SAVE",    ITEM_ACTION, nullptr, nullptr, ACT_SAVE);
}

void formatValue(const Item& it, char* out, size_t n) {
    switch (it.kind) {
        case ITEM_ENUM: {
            uint8_t v = *(uint8_t*)it.ptr;
            snprintf(out, n, "%s", v < it.nNames ? it.names[v] : "?");
            break;
        }
        case ITEM_U8:    snprintf(out, n, "%u", *(uint8_t*)it.ptr); break;
        case ITEM_FLOAT: snprintf(out, n, "%.1f", *(float*)it.ptr); break;
        default:         out[0] = '\0'; break;
    }
}

} // namespace

class SettingsScreen : public Screen {
public:
    const char* name() const override { return g_groupTitle; }

    void enter() override {
        _level = 0; _sel = 0; _editing = false;
        snprintf(g_groupTitle, sizeof(g_groupTitle), "Settings");
    }

    bool onEvent(KnobEvent e) override {
        if (e == KnobEvent::LONG_PRESS) {
            if (_editing) { _editing = false; Tft::invalidate(); return true; }
            if (_level == 2) { _level = 1; _sel = _group; openGroupList(); return true; }
            if (_level == 1) { _level = 0; Tft::invalidate(); return true; }
            return false;                       // hand back to the ring
        }

        if (e == KnobEvent::CLICK) {
            if (_level == 0) { _level = 1; _sel = 0; openGroupList(); return true; }
            if (_level == 1) { _group = _sel; _level = 2; _sel = 0; buildGroup(); return true; }
            act();
            return true;
        }

        if (_level == 0) return false;          // ring still owns the knob
        int8_t dir = (e == KnobEvent::TURN_CW) ? 1 : -1;
        if (_level == 1) {
            _sel = (uint8_t)((_sel + kGroups + dir) % kGroups);
        } else if (_editing) {
            adjust(dir);
        } else {
            _sel = (uint8_t)((_sel + g_nItems + dir) % g_nItems);
        }
        return true;
    }

    void draw(const Snapshot& s) override {
        (void)s;
        if (_level <= 1) { drawGroups(); return; }
        drawItems();
    }

private:
    static constexpr uint8_t kGroups = 5;
    static const char* groupName(uint8_t g) {
        static const char* n[] = {"Station", "Motor 1", "Motor 2", "Servo 3", "Servo 4"};
        return n[g < kGroups ? g : 0];
    }

    void openGroupList() {
        snprintf(g_groupTitle, sizeof(g_groupTitle), "Settings");
        Tft::invalidate();
    }

    void buildGroup() {
        switch (_group) {
            case 0: buildStation(); break;
            case 1: buildMotor(0); break;
            case 2: buildMotor(1); break;
            case 3: buildServo(0); break;
            default: buildServo(1); break;
        }
        snprintf(g_groupTitle, sizeof(g_groupTitle), "Set %s", groupName(_group));
        Tft::invalidate();
    }

    void drawGroups() {
        for (uint8_t g = 0; g < kGroups; g++) {
            bool cur = (_level == 1) && _sel == g;
            Tft::field(g, X0, rowY(g), 1, cur ? Theme::DATA : Theme::LABEL, 21,
                       "%c%s", cur ? '>' : ' ', groupName(g));
        }
        for (uint8_t i = kGroups; i < 10; i++) {
            Tft::field(i, X0, rowY(i), 1, Theme::BG, 21, "");
        }
        Tft::field(10, X0, rowY(11), 1, Theme::LABEL, 21,
                   _level == 1 ? "click: open" : "click: select");
        Tft::field(11, X0, rowY(12), 1, Theme::LABEL, 21, "hold:  back");
    }

    void drawItems() {
        char val[14];
        for (uint8_t i = 0; i < 10; i++) {
            if (i >= g_nItems) { Tft::field(i, X0, rowY(i), 1, Theme::BG, 21, ""); continue; }
            const Item& it = g_items[i];
            bool cur = _sel == i;
            formatValue(it, val, sizeof(val));
            uint16_t col = (_editing && cur) ? Theme::MANUAL
                         : cur               ? Theme::DATA
                                             : Theme::LABEL;
            if (it.kind == ITEM_ACTION && it.nNames == ACT_SAVE && _dirty) col = Theme::CAUTION;
            Tft::field(i, X0, rowY(i), 1, col, 21, "%c%-10s%9s",
                       cur ? '>' : ' ', it.label, val);
        }
        Tft::field(10, X0, rowY(11), 1, Theme::LABEL, 21,
                   _editing ? "turn: change value" : "click: edit");
        Tft::field(11, X0, rowY(12), 1, Theme::LABEL, 21,
                   _editing ? "click: confirm" : "hold:  back");
    }

    void act() {
        const Item& it = g_items[_sel];
        if (it.kind == ITEM_ACTION) {
            switch (it.nNames) {
                case ACT_SAVE:   Settings::save(); _dirty = false; break;
                case ACT_HOME:   StateMachine::requestHome(); break;
                case ACT_RELOAD: Settings::load(); _dirty = false; break;
                default: break;
            }
            Tft::invalidate();
            return;
        }
        _editing = !_editing;      // click toggles edit on the selected item
        Tft::invalidate();
    }

    void adjust(int8_t dir) {
        Item& it = g_items[_sel];
        switch (it.kind) {
            case ITEM_ENUM: {
                uint8_t& v = *(uint8_t*)it.ptr;
                v = (uint8_t)((v + it.nNames + dir) % it.nNames);
                break;
            }
            case ITEM_U8: {
                uint8_t& v = *(uint8_t*)it.ptr;
                float n = constrain((float)v + it.step * dir, it.lo, it.hi);
                v = (uint8_t)lroundf(n);
                break;
            }
            case ITEM_FLOAT: {
                float& v = *(float*)it.ptr;
                v = constrain(v + it.step * dir, it.lo, it.hi);
                break;
            }
            default: break;
        }
        _dirty = true;
    }

    uint8_t _level = 0;      // 0 ring, 1 group list, 2 item list
    uint8_t _sel = 0;
    uint8_t _group = 0;
    bool    _editing = false;
    bool    _dirty = false;
};

static SettingsScreen g_settings;

Screen* screens_settings() { return &g_settings; }
