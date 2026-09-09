#pragma once
// =============================================================================
//  PIDController.h — Generic discrete PID controller
//
//  Features:
//    - Derivative-on-measurement (no kick when setpoint changes)
//    - Integral clamping anti-windup (integral bounded to output limits)
//    - Output clamped to [outMin, outMax]
//
//  In the Quad-RC variant this is used only for the position outer-loop.
//  The velocity inner-loop runs inside the RoboClaw hardware.
// =============================================================================
#include <Arduino.h>

class PIDController {
public:
    PIDController(float kp, float ki, float kd, float outMin, float outMax);

    float update(float measurement, float dt);

    void  setSetpoint(float sp);
    float getSetpoint() const { return _setpoint; }

    void setGains(float kp, float ki, float kd);
    void setLimits(float outMin, float outMax);
    void reset();

    float output() const { return _output; }

    float kp, ki, kd;

private:
    float _setpoint;
    float _integral;
    float _prevMeasurement;
    float _output;
    float _outMin, _outMax;
    bool  _firstUpdate;
};
