#pragma once
// =============================================================================
//  Endstop.h - debounced active-low endstop input
//  update() is called once per control tick; 3 consistent samples (15 ms at
//  200 Hz) are required before the reported state changes.
// =============================================================================
#include <Arduino.h>

class Endstop {
public:
    void begin(uint8_t pin) {
        _pin = pin;
        pinMode(pin, INPUT_PULLUP);
        _stable = (digitalRead(pin) == LOW);
        _count = 0;
    }

    void update() {
        bool raw = (digitalRead(_pin) == LOW);
        if (raw != _stable) {
            if (++_count >= 3) { _stable = raw; _count = 0; }
        } else {
            _count = 0;
        }
    }

    bool tripped() const { return _stable; }

private:
    uint8_t _pin = 0;
    uint8_t _count = 0;
    bool    _stable = false;
};
