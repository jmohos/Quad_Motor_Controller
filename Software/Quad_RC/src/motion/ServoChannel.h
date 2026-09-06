#pragma once
// =============================================================================
//  ServoChannel.h - RC hobby servo output (motors 3/4)
//
//  Standard 50 Hz PWM through the Arduino Servo library. Commands are clamped
//  to the configured min/max and slew-limited to slewDpsMax so a large jump
//  doesn't slam the linkage. Startup position is taken during HOME.
// =============================================================================
#include <Arduino.h>
#include <Servo.h>

class ServoChannel {
public:
    void begin(uint8_t idx, uint8_t pin);
    void update(float dt);            // one control tick

    void  setTarget(float deg);       // clamped to configured range
    void  goStartup();                // command the configured startup angle
    void  snapTo(float deg);          // no slew (startup seeding)

    // Transient slew limit for animation steps; 0 restores the configured
    // slewDpsMax. Never writes to Settings.
    void  setSlewOverride(float dps) { _slewOverride = max(0.0f, dps); }

    float target() const  { return _target; }
    float actual() const  { return _actual; }
    bool  attached() const { return _attached; }

    // Servos have no feedback, so "arrived" means the slewed output has
    // reached the commanded angle - deterministic, unlike a motor.
    bool  atTarget() const { return fabsf(_actual - _target) < 0.5f; }

private:
    uint8_t _idx = 0;
    Servo   _servo;
    float   _target = 90.0f;
    float   _actual = 90.0f;
    float   _slewOverride = 0.0f;
    bool    _attached = false;
};
