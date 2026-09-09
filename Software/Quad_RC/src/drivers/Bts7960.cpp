#include "Bts7960.h"
#include "../board/Board.h"

void Bts7960::begin(uint8_t pwmFwdPin, uint8_t pwmRevPin) {
    _fwd = pwmFwdPin;
    _rev = pwmRevPin;

    // analogWriteFreq/Range are global to the core's PWM layer - setting them
    // once per channel is harmless and keeps both motors identical.
    analogWriteFreq(Board::BTS_PWM_FREQ_HZ);
    analogWriteRange(kPwmRange);

    pinMode(_fwd, OUTPUT);
    pinMode(_rev, OUTPUT);
    _begun = true;
    setDutyPct(0.0f);
}

void Bts7960::setDutyPct(float pct) {
    if (!_begun) return;
    _duty = constrain(pct, -100.0f, 100.0f);

    uint16_t mag = (uint16_t)(fabsf(_duty) * 0.01f * kPwmRange);
    if (mag > kPwmRange) mag = kPwmRange;

    if (_duty > 0.0f) {
        analogWrite(_rev, 0);
        analogWrite(_fwd, mag);
    } else if (_duty < 0.0f) {
        analogWrite(_fwd, 0);
        analogWrite(_rev, mag);
    } else {
        analogWrite(_fwd, 0);
        analogWrite(_rev, 0);   // brake
    }
}
