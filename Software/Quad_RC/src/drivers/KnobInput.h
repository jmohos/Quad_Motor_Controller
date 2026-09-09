#pragma once
// =============================================================================
//  KnobInput.h - rotary encoder with pushbutton, as UI events
//
//  The whole interface is four events, because the UI grammar is deliberately
//  uniform across every screen:
//      TURN_CW / TURN_CCW  move or adjust
//      CLICK               select or enter
//      LONG_PRESS          back or cancel
//
//  Rotation is decoded in an interrupt (detent-accurate, so one click of the
//  knob is exactly one event); the button is polled, because distinguishing a
//  click from a long press needs the press duration, and human timescales do
//  not need interrupt resolution.
// =============================================================================
#include <Arduino.h>

enum class KnobEvent : uint8_t { NONE = 0, TURN_CW, TURN_CCW, CLICK, LONG_PRESS };

class KnobInput {
public:
    static void begin();
    static void poll();          // call from the core 0 loop
    static KnobEvent next();     // pop one queued event, NONE when empty

    static bool buttonDown() { return _btnDown; }

private:
    static void push(KnobEvent e);
    static void encIsr();

    static constexpr uint32_t kLongPressMs  = 600;
    static constexpr uint32_t kDebounceMs   = 25;
    static constexpr uint8_t  kQueueLen     = 8;

    static volatile int16_t  _detents;      // accumulated by the ISR
    static volatile uint8_t  _history;
    static KnobEvent _queue[kQueueLen];
    static uint8_t   _head, _tail;

    static bool     _btnDown;
    static bool     _longSent;
    static uint32_t _btnChangeMs;
    static uint32_t _btnDownMs;
};
