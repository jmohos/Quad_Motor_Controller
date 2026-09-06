#pragma once
// =============================================================================
//  FollowMonitor.h - detects a motor that is not following its command
//
//  Catches the failure mode where a velocity loop has no usable feedback:
//  the encoder is unplugged, wired to the wrong channel, or counting
//  backwards. The loop then sees an error it can never reduce, winds up, and
//  drives to full output - so a commanded 10 deg/s creep becomes a full-speed
//  runaway. Without this, the only limit is whatever the mechanism hits.
//
//  Two conditions, deliberately with different patience:
//    OVERSPEED - measured far exceeds commanded. Unambiguous and dangerous,
//                so it trips quickly.
//    NO-FOLLOW - measured is near zero, or moving opposite the command, while
//                a real command is applied. Also covers a stalled or
//                mechanically jammed axis, so it waits long enough not to
//                trip on normal acceleration or a direction reversal.
// =============================================================================
#include <Arduino.h>

enum class FollowTrip : uint8_t { NONE = 0, OVERSPEED, NO_FOLLOW, REVERSED };

class FollowMonitor {
public:
    void reset() { _noFollowS = 0.0f; _overSpeedS = 0.0f; }

    // cmdDps: velocity actually being commanded this tick (post-ramp).
    // measDps: measured shaft velocity.
    // maxVelDps: that motor's speed clamp, used to scale what counts as a
    //   command worth supervising - a fixed threshold cannot tell a creep on
    //   a fast axis from a real command on a slow one.
    // Returns true once a fault is confirmed.
    bool update(float cmdDps, float measDps, float dt, float maxVelDps) {
        const float aCmd = fabsf(cmdDps);
        const float aMeas = fabsf(measDps);

        // Runaway: moving much faster than asked.
        if (aMeas > 3.0f * aCmd + kOverspeedMarginDps) _overSpeedS += dt;
        else                                           _overSpeedS = 0.0f;

        // Below this the command is too small to overcome static friction on
        // any real mechanism, so "not moving" says nothing about health. A
        // position loop settling on its target passes through exactly this
        // region on every move.
        const float minCmd = max(kMinCmdDps, kMinCmdFraction * maxVelDps);

        // Not following: only meaningful while a real command is applied.
        bool reversed = false;
        if (aCmd >= minCmd) {
            reversed = (cmdDps * measDps < 0.0f) && (aMeas > kMinCmdDps);
            bool following = (cmdDps * measDps > 0.0f) && (aMeas >= 0.25f * aCmd);
            if (!following) _noFollowS += dt;
            else            _noFollowS = 0.0f;
        } else {
            _noFollowS = 0.0f;
        }

        FollowTrip trip = FollowTrip::NONE;
        if (_overSpeedS >= kOverspeedTimeS)     trip = FollowTrip::OVERSPEED;
        else if (_noFollowS >= kNoFollowTimeS)  trip = reversed ? FollowTrip::REVERSED
                                                               : FollowTrip::NO_FOLLOW;
        if (trip != FollowTrip::NONE) {
            // Keep the evidence - by the time an operator reads it the motor
            // has already been stopped. Refreshed on each tripping tick so a
            // later, different failure is not masked by an older record.
            _trip = trip;
            _tripCmd = cmdDps;
            _tripMeas = measDps;
        }
        return trip != FollowTrip::NONE;
    }

    FollowTrip trip() const     { return _trip; }
    float      tripCmdDps() const  { return _tripCmd; }
    float      tripMeasDps() const { return _tripMeas; }

    static const char* tripName(FollowTrip t) {
        switch (t) {
            case FollowTrip::OVERSPEED: return "overspeed (measured far above commanded)";
            case FollowTrip::NO_FOLLOW: return "no motion (measured near zero while commanded)";
            case FollowTrip::REVERSED:  return "reversed (moving opposite the command)";
            default:                    return "none";
        }
    }

private:
    // A commanded creep this slow is not worth supervising; measurement
    // noise at low speed would dominate.
    static constexpr float kMinCmdDps          = 2.0f;
    static constexpr float kMinCmdFraction     = 0.08f;   // of the motor's maxvel
    static constexpr float kOverspeedMarginDps = 20.0f;
    static constexpr float kOverspeedTimeS     = 0.30f;
    // Long enough that a stiff axis breaking static friction at a low
    // commanded creep is not mistaken for a fault.
    static constexpr float kNoFollowTimeS      = 3.00f;

    float _noFollowS = 0.0f;
    float _overSpeedS = 0.0f;
    FollowTrip _trip = FollowTrip::NONE;
    float _tripCmd = 0.0f, _tripMeas = 0.0f;
};
