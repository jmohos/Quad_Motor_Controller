#pragma once
// =============================================================================
//  MotorChannel.h - the configuration seam for high-power motors M1/M2
//
//  Everything above this interface (state machine, homing, animation, UI,
//  console) is identical whether the motor is driven by a Roboclaw or a
//  BTS7960. The backend is chosen at BOOT from Settings::d.motor[m].motorType.
//
//  Units at this boundary are always OUTPUT-SHAFT degrees and deg/s; the
//  backend converts to counts/QPPS/duty internally.
// =============================================================================
#include <Arduino.h>

enum class ChannelMode : uint8_t {
    STOP = 0,       // actively held at zero velocity
    VELOCITY,       // tracking a deg/s target
    POSITION,       // tracking a degree target
    DUTY,           // open-loop drive percent (bench/jog only)
    COAST,          // drive removed
};

class MotorChannel {
public:
    virtual ~MotorChannel() = default;

    virtual bool begin() = 0;               // init; raise faults on failure
    virtual void update(float dt) = 0;      // one control tick

    virtual void setVelocity(float dps) = 0;
    virtual void setPosition(float deg) = 0;   // clamped to travel limits
    virtual void setDutyPct(float pct) = 0;    // -100..100, open loop

    // Follow a moving position reference: deg is where it should be now and
    // ffDps how fast that reference is moving, fed straight to the speed
    // loop so the axis tracks a planned path instead of lagging behind it.
    // Backends without feedforward just servo to deg.
    virtual void setPositionTrack(float deg, float ffDps) { (void)ffDps; setPosition(deg); }

    // Transient speed limit for subsequent position moves (the animation
    // engine stages per-step speeds through this). 0 restores the motor's
    // configured traverseVelDps. Never writes to Settings.
    virtual void setTraverseSpeed(float dps) = 0;

    // Hard directional interlock, re-asserted every control tick: while an
    // endstop is made, motion further INTO it is refused no matter what
    // commanded it - homing, a jog, an animation step or a remote command.
    // sign > 0 blocks positive motion, < 0 blocks negative, 0 clears.
    // This is deliberately below every policy layer: a mechanism must not
    // depend on a state machine behaving correctly to avoid being driven
    // into its own hard stop.
    virtual void blockDirection(float sign) = 0;
    virtual void stop() = 0;
    virtual void coast() = 0;

    virtual void  zeroHere(float deg) = 0;     // homing establishes reference
    virtual float positionDeg() const = 0;
    virtual float velocityDps() const = 0;
    virtual float target() const = 0;
    virtual ChannelMode mode() const = 0;
};
