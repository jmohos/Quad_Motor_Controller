#pragma once
// =============================================================================
//  Ui.h - local operator interface (core 0)
//
//  Four rules, applied everywhere, because the old interface's inconsistency
//  is what made it hard to read:
//
//   1. One glance = one answer. The home screen answers "is this station
//      healthy and running?" Everything else is a deliberate step away.
//   2. Colour means state and nothing else, and the mapping never varies.
//      Every colour comes from Theme.h; no screen names one of its own.
//   3. Every screen carries the same full-width state banner, coloured by
//      state, so the board can be read across a room without focusing.
//   4. One knob grammar: turn = move/adjust, click = select/enter,
//      long press = back/cancel. No screen invents its own bindings.
//
//  Screens sit in a flat ring; turning the knob moves between them unless the
//  current screen is mid-interaction, in which case it consumes the turn. A
//  critical fault forces the Faults screen, since nothing else matters then.
// =============================================================================
#include <Arduino.h>
#include "../drivers/KnobInput.h"
#include "../system/SharedState.h"

class Ui {
public:
    static void begin();
    static void poll();          // call from the core 0 loop

private:
    static void handle(KnobEvent e);
    static void render(bool force);
    static void showScreen(uint8_t idx);

    static uint8_t  _screen;
    static uint32_t _lastDrawMs;
    static bool     _forcedToFault;
};
