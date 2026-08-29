#pragma once
// =============================================================================
//  LocalUI.h — Rotary encoder + pushbutton driver (identical to Wiper_Servo_Motor)
// =============================================================================
#include <Arduino.h>
#include "Config.h"

class LocalUI {
public:
    static void begin();
    static int16_t encoderDelta();
    static bool buttonPressed();

private:
    static volatile int16_t _encCount;
    static volatile bool    _btnPressed;
    static volatile uint8_t _encHistory;

    static void _encISR();
    static void _btnISR();
};
