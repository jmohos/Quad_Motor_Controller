#pragma once
// =============================================================================
//  Pid.h - small PID with output clamp and integrator anti-windup
// =============================================================================
#include <Arduino.h>

class Pid {
public:
    void setGains(float kp, float ki, float kd) { _kp = kp; _ki = ki; _kd = kd; }
    void setOutputLimit(float lim) { _lim = fabsf(lim); }

    void reset() { _integ = 0.0f; _prevErr = 0.0f; _primed = false; }

    float update(float err, float dt) {
        if (dt <= 0.0f) return 0.0f;
        float d = 0.0f;
        if (_primed) d = (err - _prevErr) / dt;
        _prevErr = err;
        _primed = true;

        _integ += err * dt;
        // Anti-windup: keep the integral contribution inside the output limit.
        if (_ki > 0.0f) {
            float imax = _lim / _ki;
            _integ = constrain(_integ, -imax, imax);
        }

        float out = _kp * err + _ki * _integ + _kd * d;
        return constrain(out, -_lim, _lim);
    }

private:
    float _kp = 0, _ki = 0, _kd = 0;
    float _lim = 1e9f;
    float _integ = 0, _prevErr = 0;
    bool  _primed = false;
};
