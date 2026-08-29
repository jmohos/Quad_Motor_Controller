#include "EndstopMonitor.h"

const uint8_t EndstopMonitor::_pins[NUM_MOTORS] = { ENDSTOP_M0_PIN, ENDSTOP_M1_PIN };

void EndstopMonitor::begin() {
    for (uint8_t m = 0; m < NUM_MOTORS; m++) {
        pinMode(_pins[m], INPUT_PULLUP);
    }
}

bool EndstopMonitor::isTripped(uint8_t motorIdx) {
    if (motorIdx >= NUM_MOTORS) return false;
    return digitalRead(_pins[motorIdx]) == LOW;
}
