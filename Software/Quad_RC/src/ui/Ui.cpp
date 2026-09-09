#include "Ui.h"
#include "Screens.h"
#include "Theme.h"
#include "../board/Board.h"
#include "../drivers/Tft.h"
#include "../system/Settings.h"
#include "../system/States.h"

uint8_t  Ui::_screen = SCREEN_HOME;
uint32_t Ui::_lastDrawMs = 0;
bool     Ui::_forcedToFault = false;

void Ui::begin() {
    Tft::begin();
    KnobInput::begin();
    Tft::clear();
    screens_get(_screen)->enter();
}

void Ui::showScreen(uint8_t idx) {
    if (idx == _screen) return;
    screens_get(_screen)->leave();
    _screen = idx;
    Tft::clear();               // clears stale layout from the previous screen
    screens_get(_screen)->enter();
}

void Ui::handle(KnobEvent e) {
    Screen* s = screens_get(_screen);

    // The screen gets first refusal. It consumes turns only while it is
    // mid-interaction, which is what keeps the ring available everywhere else.
    if (s->onEvent(e)) return;

    if (e == KnobEvent::TURN_CW) {
        showScreen((uint8_t)((_screen + 1) % SCREEN_COUNT));
    } else if (e == KnobEvent::TURN_CCW) {
        showScreen((uint8_t)((_screen + SCREEN_COUNT - 1) % SCREEN_COUNT));
    }
}

void Ui::render(bool force) {
    Snapshot s = SharedState::read();

    // A critical fault overrides navigation: nothing else on the board
    // matters until it is dealt with, so the cause is put on screen itself.
    if (s.state == SysState::FAULT) {
        if (!_forcedToFault) {
            showScreen(SCREEN_FAULTS);
            _forcedToFault = true;
        }
    } else {
        _forcedToFault = false;
    }

    if (force) Tft::invalidate();

    char right[12];
    snprintf(right, sizeof(right), "ST%u %s", Settings::d.stationId,
             screens_get(_screen)->name());
    Tft::banner(sysStateName(s.state), right, Theme::stateColor(s.state));

    screens_get(_screen)->draw(s);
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
