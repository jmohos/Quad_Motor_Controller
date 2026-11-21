#include "Ui.h"
#include "Screens.h"
#include "Theme.h"
#include "../board/Board.h"
#include "../drivers/Tft.h"
#include "../system/Settings.h"
#include "../system/States.h"

uint8_t  Ui::_screen = SCREEN_STATUS;
uint32_t Ui::_lastDrawMs = 0;
bool     Ui::_forcedToFault = false;

static bool     s_booting = true;
static bool     s_homingSurfaced = false;

void Ui::begin() {
    Tft::begin();
    KnobInput::begin();
    Tft::clear();
    screens_local();      // a stand-alone station seeds its run/speed here
}

void Ui::showScreen(uint8_t idx) {
    if (idx == _screen && !s_booting) return;
    if (!s_booting) screens_get(_screen)->leave();
    s_booting = false;
    _screen = idx;
    Tft::clear();
    screens_get(_screen)->enter();
}

void Ui::handle(KnobEvent e) {
    // Any input leaves the boot splash - it is a self test, not a screen.
    if (s_booting) { showScreen(SCREEN_STATUS); return; }

    // A stand-alone station has one screen, and it takes every event.
    if (Screen* local = screens_local()) { local->onEvent(e); return; }

    Screen* s = screens_get(_screen);

    // The screen gets first refusal. It consumes turns only while the operator
    // has clicked into it, so the ring stays reachable from everywhere - the
    // interface never locks anyone out of a screen (design section 2).
    if (s->onEvent(e)) {
        int8_t ch = screens_takeChannelRequest();
        if (ch >= 0) {
            screens_selectChannel((uint8_t)ch);
            showScreen(SCREEN_CHANNEL);
        }
        return;
    }

    if (e == KnobEvent::TURN_CW) {
        showScreen((uint8_t)((_screen + 1) % SCREEN_COUNT));
    } else if (e == KnobEvent::TURN_CCW) {
        showScreen((uint8_t)((_screen + SCREEN_COUNT - 1) % SCREEN_COUNT));
    } else if (e == KnobEvent::LONG_PRESS) {
        showScreen(SCREEN_STATUS);      // the "I'm lost" gesture
    }
}

void Ui::render(bool force) {
    Snapshot s = SharedState::read();

    if (s_booting && s.state != SysState::BOOT) {
        showScreen(SCREEN_STATUS);      // boot is over; nobody could read it anyway
    }

    // Auto-surface, never lock: bring the relevant screen forward once when
    // something happens, then leave the operator free to navigate away.
    Screen* local = screens_local();
    if (!s_booting && !local) {
        if (s.state == SysState::FAULT) {
            if (!_forcedToFault) { showScreen(SCREEN_FAULTS); _forcedToFault = true; }
        } else {
            _forcedToFault = false;
        }
        if (s.homingRunning) {
            if (!s_homingSurfaced) { showScreen(SCREEN_HOMING); s_homingSurfaced = true; }
        } else {
            s_homingSurfaced = false;
        }
    }

    if (force) Tft::invalidate();

    Screen* scr = s_booting ? screens_boot() : (local ? local : screens_get(_screen));

    if (scr->showsChrome()) {
        char right[12];
        snprintf(right, sizeof(right), "ST%u", Settings::activeStationId());
        Tft::banner(sysStateName(s.state), right, Theme::stateColor(s.state));

        char title[22];
        if (local) snprintf(title, sizeof(title), "%s", scr->name());
        else       snprintf(title, sizeof(title), "%-14s%u/%u", scr->name(),
                            _screen + 1, (unsigned)SCREEN_COUNT);
        Tft::titleBar(title);
    }

    scr->draw(s);
}

void Ui::poll() {
    KnobInput::poll();

    bool acted = false;
    for (KnobEvent e = KnobInput::next(); e != KnobEvent::NONE; e = KnobInput::next()) {
        handle(e);
        acted = true;
    }

    uint32_t now = millis();
    if (acted || (now - _lastDrawMs) >= Board::UI_PERIOD_MS) {
        _lastDrawMs = now;
        render(false);
    }
}
