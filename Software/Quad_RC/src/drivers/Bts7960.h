#pragma once
// =============================================================================
//  Bts7960.h - half-bridge pair driven by two PWM lines (BTS7960 config)
//
//  Board wiring (schematic sheet 2): only the two PWM inputs per module reach
//  the MCU, level-shifted 3.3->5 V, with pulldowns holding the motor off
//  during MCU startup. The module's R_EN/L_EN enables are strapped active on
//  the module itself, so:
//     forward : PWM_FWD = duty, PWM_REV = 0
//     reverse : PWM_FWD = 0,    PWM_REV = duty
//     both 0  : BRAKE (both low-side FETs on) - NOT a true coast. Free
//               spinning is not achievable on this wiring; MotorChannel
//               coast() therefore brakes on this backend.
// =============================================================================
#include <Arduino.h>

class Bts7960 {
public:
    void begin(uint8_t pwmFwdPin, uint8_t pwmRevPin);

    // Signed drive, -100..+100 percent. 0 = brake (see header note).
    void setDutyPct(float pct);

    float dutyPct() const { return _duty; }

    static constexpr uint16_t kPwmRange = 1000;   // analogWrite resolution

private:
    uint8_t _fwd = 0, _rev = 0;
    float   _duty = 0.0f;
    bool    _begun = false;
};
