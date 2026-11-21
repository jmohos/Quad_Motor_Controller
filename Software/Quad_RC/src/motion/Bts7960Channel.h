#pragma once
// =============================================================================
//  Bts7960Channel.h - MotorChannel backend for the BTS7960 configuration
//
//  Unlike the Roboclaw backend (where the controller closes the velocity
//  loop in hardware), everything runs on the Pico here:
//
//     position target -> [pos PID] -> velocity setpoint
//                     -> [accel ramp + maxvel clamp]
//                     -> [vel PID] -> duty % -> BTS7960
//
//  Gain meanings are therefore backend-specific, which matters when copying
//  settings between boards:
//     Roboclaw : velKp/Ki/Kd are the ROBOCLAW's gains (QPPS domain), pushed
//                into its EEPROM at boot.
//     BTS7960  : velKp/Ki/Kd are PICO gains mapping deg/s error -> duty %.
//  posKp/Ki/Kd mean the same thing on both (deg error -> deg/s).
//
//  Encoder: AS5600 on this motor's dedicated I2C bus. With
//  encoderType = NONE the channel runs open loop - velocity commands are
//  mapped straight to duty against maxVelDps and position commands are
//  refused (there is no reference to servo to).
// =============================================================================
#include "FollowMonitor.h"
#include "MotorChannel.h"
#include "Pid.h"
#include "../drivers/As5600.h"
#include "../drivers/Bts7960.h"

class Bts7960Channel : public MotorChannel {
public:
    explicit Bts7960Channel(uint8_t motorIdx) : _m(motorIdx) {}

    bool begin() override;
    void update(float dt) override;

    void setVelocity(float dps) override;
    void setPosition(float deg) override;
    void setPositionTrack(float deg, float ffDps) override;
    void setDutyPct(float pct) override;
    void setTraverseSpeed(float dps) override { _traverseOverride = max(0.0f, dps); }
    void blockDirection(float sign) override  { _blockSign = sign; }
    void stop() override;
    void coast() override;

    void  zeroHere(float deg) override;
    float positionDeg() const override { return _posDeg; }
    float velocityDps() const override { return _velDps; }
    float target() const override      { return _target; }
    ChannelMode mode() const override  { return _mode; }

    float   outDutyPct() const { return _outDuty; }
    int32_t encCounts() const  { return _enc.counts() - _zeroCounts; }
    bool    encoderHealthy() const { return _encOk; }
    const As5600& encoder() const { return _enc; }
    uint8_t encFailRun() const { return _encFails; }   // consecutive failures

    // Take position from the AS5600 angle against the stored zero
    // (Settings zeroRaw). Runs by itself on the first good sample after
    // boot; the 'zero' command calls it again after storing a new zero.
    // false = nothing to apply (no stored zero, no encoder sample yet).
    bool applyStoredZero();
    const FollowMonitor& follow() const { return _follow; }

private:
    float countsPerDeg() const;
    float signf() const;      // command direction (invert)
    float fbSignf() const;    // feedback direction (invert XOR encInvert)
    bool  hasEncoder() const;

    uint8_t     _m;
    ChannelMode _mode = ChannelMode::COAST;
    float       _target = 0.0f;
    float       _posDeg = 0.0f;
    float       _velDps = 0.0f;
    float       _rampVel = 0.0f;
    float       _outDuty = 0.0f;
    float       _traverseOverride = 0.0f;   // 0 = use configured traversevel
    float       _ffDps = 0.0f;              // position-track feedforward speed
    float       _blockSign = 0.0f;          // endstop directional interlock
    int32_t     _zeroCounts = 0;      // counts corresponding to 0 deg
    bool        _encOk = false;
    bool        _bootZeroPending = false;   // apply the stored zero on the first sample
    uint8_t     _encFails = 0;
    uint32_t    _encLastTryMs = 0;    // retry backoff while faulty
    bool        _encResync = true;    // skip the velocity derivative next sample
    bool        _begun = false;

    Bts7960 _drv;
    As5600  _enc;
    Pid     _velPid;
    Pid     _posPid;
    FollowMonitor _follow;
};
