#include "ServoChannel.h"
#include "../system/Settings.h"

void ServoChannel::begin(uint8_t idx, uint8_t pin) {
    _idx = idx;
    const ServoSettings& sv = Settings::d.servo[_idx];

    // An unfitted channel drives nothing at all - no PWM on a pin with no
    // servo on it, and NONE rather than a meaningless angle on the display.
    if (sv.type != (uint8_t)ServoType::SERVO) {
        _attached = false;
        return;
    }

    _target = _actual = constrain(sv.startupDeg, sv.minDeg, sv.maxDeg);
    _servo.attach(pin);
    _servo.write((int)lroundf(_actual));
    _attached = true;
}

void ServoChannel::setTarget(float deg) {
    const ServoSettings& sv = Settings::d.servo[_idx];
    _target = constrain(deg, sv.minDeg, sv.maxDeg);
}

void ServoChannel::goStartup() {
    setTarget(Settings::d.servo[_idx].startupDeg);
}

void ServoChannel::snapTo(float deg) {
    setTarget(deg);
    _actual = _target;
    if (_attached) _servo.write((int)lroundf(_actual));
}

void ServoChannel::update(float dt) {
    if (!_attached) return;
    const ServoSettings& sv = Settings::d.servo[_idx];

    float slew = (_slewOverride > 0.0f) ? _slewOverride : sv.slewDpsMax;
    if (slew > 0.0f) {
        float step = slew * dt;
        if      (_actual < _target) _actual = min(_actual + step, _target);
        else if (_actual > _target) _actual = max(_actual - step, _target);
    } else {
        _actual = _target;
    }
    _servo.write((int)lroundf(_actual));
}
