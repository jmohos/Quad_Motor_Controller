// =============================================================================
//  main.cpp — Quad Motor Controller firmware (clean rewrite)
//
//  Phase 0 foundation: safe-state pins, heartbeat LED, boot banner.
//  Architecture: docs/software_architecture_plan.md
//    core 0 (setup/loop)   — comms, console, UI
//    core 1 (setup1/loop1) — 200 Hz control loop (arrives in Phase 2)
// =============================================================================
#include <Arduino.h>
#include "board/Board.h"
#include "system/Faults.h"
#include "system/States.h"

static constexpr const char* kFirmwareName    = "Quad Motor Controller";
static constexpr const char* kFirmwareVersion = "2.0.0-phase0";

void setup() {
    // Safe state FIRST: hold the Roboclaw E-stop line in its halt level and
    // make sure nothing can drive before the state machine says so.
    pinMode(Board::ESTOP_OUT, OUTPUT);
    digitalWrite(Board::ESTOP_OUT, Board::ESTOP_HALT_LEVEL);
    pinMode(Board::RS485_DE, OUTPUT);
    digitalWrite(Board::RS485_DE, LOW);          // RS485 receive-only slave

    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        pinMode(Board::ENDSTOP[m], INPUT_PULLUP);
    }
    pinMode(Board::STATUS_LED, OUTPUT);

    Serial.begin(115200);
    delay(1500);                                 // give USB host a moment
    Serial.printf("%s v%s\r\n", kFirmwareName, kFirmwareVersion);
    Serial.printf("state=%s faults=0x%04lx\r\n",
                  sysStateName(SysState::BOOT),
                  (unsigned long)Faults::active());
}

void loop() {
    // Phase 0 heartbeat: 1 Hz blink proves the build is alive on hardware.
    digitalWrite(Board::STATUS_LED, (millis() / 500) & 1);
    delay(10);
}
