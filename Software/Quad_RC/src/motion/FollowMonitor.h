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
//
//  Position moves are graded by how far the axis is from its target. Inside
//  kSettleBandDeg the loop is settling, not driving, and nothing is checked. Out to kNearBandDeg a stall is most likely the loop working
//  an overshoot back against friction - a heavy load lands past its target
//  and the correction is a small command that takes a while to break free -
//  so NO-FOLLOW waits kNearNoFollowTimeS instead of kNoFollowTimeS. Beyond
//  that, and for every velocity command, the normal patience applies.
//  OVERSPEED is checked everywhere.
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
    // posErrDeg: |target - position| for a position move, negative otherwise.
    // Returns true once a fault is confirmed.
    bool update(float cmdDps, float measDps, float dt, float maxVelDps,
                float posErrDeg = -1.0f) {
        // Settling on a position target: nothing here is evidence of a fault.
        const bool positionMove = posErrDeg >= 0.0f;
        if (positionMove && posErrDeg <= kSettleBandDeg) { reset(); return false; }
        const float noFollowLimitS =
            (positionMove && posErrDeg <= kNearBandDeg) ? kNearNoFollowTimeS
                                                        : kNoFollowTimeS;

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
        else if (_noFollowS >= noFollowLimitS)  trip = reversed ? FollowTrip::REVERSED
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

    // Position moves: see the header comment. A crane anvil overshooting by
    // 5.4 deg tripped NO-FOLLOW at the old 5 deg band with the 3 s limit.
    static constexpr float kSettleBandDeg      = 5.0f;
    static constexpr float kNearBandDeg        = 30.0f;
    static constexpr float kNearNoFollowTimeS  = 10.0f;

    float _noFollowS = 0.0f;
    float _overSpeedS = 0.0f;
    FollowTrip _trip = FollowTrip::NONE;
    float _tripCmd = 0.0f, _tripMeas = 0.0f;
};
