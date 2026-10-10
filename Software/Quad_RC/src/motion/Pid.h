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

        // Anti-windup, two layers:
        //  1. Conditional integration - while the output is already pinned at
        //     the limit in the direction of the error, more integral cannot
        //     act, so don't accumulate it. Without this a long move (P alone
        //     saturates for its whole length) fills the integrator to full
        //     output, which then drives straight through the target - on a
        //     homed axis, into its home switch.
        //  2. Keep the integral contribution inside the output limit.
        const float pd    = _kp * err + _kd * d;
        const float trial = _integ + err * dt;
        const float out1  = pd + _ki * trial;
        const bool  pushingPastLimit = fabsf(out1) > _lim && out1 * err > 0.0f;
        if (!pushingPastLimit) _integ = trial;
        if (_ki > 0.0f) {
            float imax = _lim / _ki;
            _integ = constrain(_integ, -imax, imax);
        }

        float out = pd + _ki * _integ;
        return constrain(out, -_lim, _lim);
    }

private:
    float _kp = 0, _ki = 0, _kd = 0;
    float _lim = 1e9f;
    float _integ = 0, _prevErr = 0;
    bool  _primed = false;
};
