#pragma once
// =============================================================================
//  EndstopMonitor.h — Dual-motor endstop switch monitoring (Quad-RC variant)
//
//  Board rev V2: one homing switch per motor (the V1 far-end/End-B switch
//  has been removed to free GPIO for RoboClaw serial).
//
//  Each switch is dual-wired:
//    1. RP2040 GPIO (INPUT_PULLUP) — read here for homing state machine
//    2. RoboClaw S3 / S4 pin — immediate hardware stop at RoboClaw level
//
//  Pin mapping (from Config.h):
//    Motor 0 = GPIO10, Motor 1 = GPIO11
// =============================================================================
#include <Arduino.h>
#include "Config.h"

class EndstopMonitor {
public:
    static void begin();

    // Returns true if the given motor's homing switch is currently active (reads LOW).
    static bool isTripped(uint8_t motorIdx);

private:
    static const uint8_t _pins[NUM_MOTORS];
};
