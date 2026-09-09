#include "KnobInput.h"
#include "../board/Board.h"

volatile int16_t  KnobInput::_detents = 0;
volatile uint8_t  KnobInput::_history = 0xFF;
KnobEvent KnobInput::_queue[KnobInput::kQueueLen] = {};
uint8_t   KnobInput::_head = 0;
uint8_t   KnobInput::_tail = 0;
bool      KnobInput::_btnDown = false;
bool      KnobInput::_longSent = false;
uint32_t  KnobInput::_btnChangeMs = 0;
uint32_t  KnobInput::_btnDownMs = 0;

void KnobInput::begin() {
    pinMode(Board::KNOB_A, INPUT_PULLUP);
    pinMode(Board::KNOB_B, INPUT_PULLUP);
    pinMode(Board::KNOB_BTN, INPUT_PULLUP);

    uint8_t s = ((uint8_t)digitalRead(Board::KNOB_A) << 1) |
                 (uint8_t)digitalRead(Board::KNOB_B);
    _history = (uint8_t)((s << 6) | (s << 4) | (s << 2) | s);

    attachInterrupt(digitalPinToInterrupt(Board::KNOB_A), encIsr, CHANGE);
    attachInterrupt(digitalPinToInterrupt(Board::KNOB_B), encIsr, CHANGE);
}

// Detent decoder: track the last four quadrature states and only count when
// the knob settles back on a detent (state 3), so one physical click is one
// count regardless of contact bounce along the way.
void KnobInput::encIsr() {
    uint8_t state = ((uint8_t)digitalRead(Board::KNOB_A) << 1) |
                     (uint8_t)digitalRead(Board::KNOB_B);
    if (state == (_history & 0x03)) return;
    _history = (uint8_t)((_history << 2) | state);
    if (state != 3) return;
    if      (_history == 0x87) _detents++;
    else if (_history == 0x4B) _detents--;
}

void KnobInput::push(KnobEvent e) {
    uint8_t next = (uint8_t)((_head + 1) % kQueueLen);
    if (next == _tail) return;        // full: drop, the UI is far behind anyway
    _queue[_head] = e;
    _head = next;
}

void KnobInput::poll() {
    // --- rotation ---------------------------------------------------------
    int16_t d;
    noInterrupts();
    d = _detents;
    _detents = 0;
    interrupts();
    while (d > 0) { push(KnobEvent::TURN_CW);  d--; }
    while (d < 0) { push(KnobEvent::TURN_CCW); d++; }

    // --- button -----------------------------------------------------------
    uint32_t now = millis();
    bool raw = (digitalRead(Board::KNOB_BTN) == LOW);

    if (raw != _btnDown && (now - _btnChangeMs) >= kDebounceMs) {
        _btnChangeMs = now;
        _btnDown = raw;
        if (_btnDown) {
            _btnDownMs = now;
            _longSent = false;
        } else if (!_longSent) {
            // Released before the long-press threshold: a click. A long press
            // has already fired by then, so it must not also produce a click.
            push(KnobEvent::CLICK);
        }
    }

    // Long press fires while still held, so the operator gets feedback at the
    // moment it takes effect rather than on release.
    if (_btnDown && !_longSent && (now - _btnDownMs) >= kLongPressMs) {
        _longSent = true;
        push(KnobEvent::LONG_PRESS);
    }
}

KnobEvent KnobInput::next() {
    if (_tail == _head) return KnobEvent::NONE;
    KnobEvent e = _queue[_tail];
    _tail = (uint8_t)((_tail + 1) % kQueueLen);
    return e;
}
