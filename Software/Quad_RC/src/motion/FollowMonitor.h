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
//
//  Homing relaxes OVERSPEED. Each phase ends in a stop from the homing speed
//  (the switch making, or the offset reached), and the command drops faster
//  than a heavy carriage can shed its speed: the grow-light carriage was still
//  doing 28 deg/s 0.3 s after a stop and tripped on every long seek. So while
//  the caller says it is homing, and for kHomeTailS after, measured speed is
//  judged against the homing speed rather than the instantaneous command. A
//  homing runaway is still bounded by NO-FOLLOW/REVERSED, the home timeout
//  and the home distance limit.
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
    // homeSpeedDps: the homing speed while this motor is homing, else 0 -
    //   relaxes OVERSPEED for the homing stops (see header).
    // Returns true once a fault is confirmed.
    bool update(float cmdDps, float measDps, float dt, float maxVelDps,
                float posErrDeg = -1.0f, float homeSpeedDps = 0.0f) {
        // Homing (and a short tail after it): judge speed against the homing
        // speed. Kept across reset(), which a settling position move calls
        // every tick.
        if (homeSpeedDps > 0.0f) { _homeRefDps = homeSpeedDps; _homeTailS = kHomeTailS; }
        else if (_homeTailS > 0.0f) _homeTailS -= dt;
        const float overspeedRefDps = (_homeTailS > 0.0f) ? fabsf(_homeRefDps) : 0.0f;

        // Settling on a position target: nothing here is evidence of a fault.
        const bool positionMove = posErrDeg >= 0.0f;
        if (positionMove && posErrDeg <= kSettleBandDeg) { reset(); return false; }
        const float noFollowLimitS =
            (positionMove && posErrDeg <= kNearBandDeg) ? kNearNoFollowTimeS
                                                        : kNoFollowTimeS;

        const float aCmd = fabsf(cmdDps);
        const float aMeas = fabsf(measDps);

        // Runaway: moving much faster than asked (or, homing, than the
        // homing speed it is still shedding).
        const float aRef = max(aCmd, overspeedRefDps);
        if (aMeas > 3.0f * aRef + kOverspeedMarginDps) _overSpeedS += dt;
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
    // How long after homing ends OVERSPEED stays judged against the homing
    // speed: covers the stop that ends the sequence.
    static constexpr float kHomeTailS          = 1.00f;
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
    float _homeRefDps = 0.0f;   // homing speed, for the relaxed OVERSPEED
    float _homeTailS  = 0.0f;   // > 0: homing, or within kHomeTailS of it
    FollowTrip _trip = FollowTrip::NONE;
    float _tripCmd = 0.0f, _tripMeas = 0.0f;
};
