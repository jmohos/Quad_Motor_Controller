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

class FollowMonitor {
public:
    void reset() { _noFollowS = 0.0f; _overSpeedS = 0.0f; }

    // cmdDps: velocity actually being commanded this tick (post-ramp).
    // measDps: measured shaft velocity. Returns true once a fault is confirmed.
    bool update(float cmdDps, float measDps, float dt) {
        const float aCmd = fabsf(cmdDps);
        const float aMeas = fabsf(measDps);

        // Runaway: moving much faster than asked.
        if (aMeas > 3.0f * aCmd + kOverspeedMarginDps) _overSpeedS += dt;
        else                                           _overSpeedS = 0.0f;

        // Not following: only meaningful while a real command is applied.
        if (aCmd >= kMinCmdDps) {
            bool following = (cmdDps * measDps > 0.0f) && (aMeas >= 0.25f * aCmd);
            if (!following) _noFollowS += dt;
            else            _noFollowS = 0.0f;
        } else {
            _noFollowS = 0.0f;
        }

        return (_overSpeedS >= kOverspeedTimeS) || (_noFollowS >= kNoFollowTimeS);
    }

private:
    // A commanded creep this slow is not worth supervising; measurement
    // noise at low speed would dominate.
    static constexpr float kMinCmdDps          = 2.0f;
    static constexpr float kOverspeedMarginDps = 20.0f;
    static constexpr float kOverspeedTimeS     = 0.30f;
    static constexpr float kNoFollowTimeS      = 1.50f;

    float _noFollowS = 0.0f;
    float _overSpeedS = 0.0f;
};
