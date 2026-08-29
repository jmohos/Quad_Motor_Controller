// =============================================================================
//  main.cpp — Quad Motor Controller firmware (clean rewrite)
//
//  Phase 1: core services — settings NVM, fault register, E-stop driver,
//  interactive console, and the core0<->core1 snapshot crossing.
//  Architecture: docs/software_architecture_plan.md
//    core 0 (setup/loop)   — console, UI, comms
//    core 1 (setup1/loop1) — fixed-rate control loop (input sampling for now;
//                            state machine + motion arrive in Phases 2-3)
// =============================================================================
#include <Arduino.h>
#include "board/Board.h"
#include "comms/Console.h"
#include "drivers/EstopOutput.h"
#include "system/Faults.h"
#include "system/Settings.h"
#include "system/SharedState.h"
#include "system/StateMachine.h"
#include "system/States.h"

static constexpr const char* kFirmwareName    = "Quad Motor Controller";
static constexpr const char* kFirmwareVersion = "2.0.0-phase2";

// =============================================================================
//  Core 0 — console / UI / comms
// =============================================================================
void setup() {
    // Safe state FIRST: E-stop line at halt level, RS485 receive-only.
    EstopOutput::begin();
    pinMode(Board::RS485_DE, OUTPUT);
    digitalWrite(Board::RS485_DE, LOW);
    pinMode(Board::STATUS_LED, OUTPUT);
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        pinMode(Board::ENDSTOP[m], INPUT_PULLUP);
    }

    SharedState::begin();
    Settings::begin();
    Serial.begin(115200);
    Console::begin(kFirmwareName, kFirmwareVersion);
}

void loop() {
    Console::poll();
    digitalWrite(Board::STATUS_LED, (millis() / 500) & 1);   // 1 Hz heartbeat
    delay(1);
}

// =============================================================================
//  Core 1 — control loop, fixed rate
// =============================================================================
void setup1() {
    // Hardware channels are constructed here from Phase 3 on.
    StateMachine::begin();
}

void loop1() {
    static uint32_t nextTickUs = 0;
    static uint32_t tick = 0;
    static uint32_t loopMaxUs = 0;

    // Fixed-rate scheduler: run one tick every CONTROL_PERIOD_MS.
    uint32_t nowUs = micros();
    if (nextTickUs == 0) nextTickUs = nowUs;
    if ((int32_t)(nowUs - nextTickUs) < 0) return;
    nextTickUs += Board::CONTROL_PERIOD_MS * 1000;
    if ((int32_t)(nowUs - nextTickUs) > 0) {
        // Fell more than a whole period behind. A deliberate flash write
        // (cfg save) is expected to stall us - resync without complaint.
        nextTickUs = nowUs + Board::CONTROL_PERIOD_MS * 1000;
        if (!Settings::consumeFlashStall() && tick > 0) {
            Faults::raise(FAULT_LOOP_OVERRUN);
        }
    }
    tick++;

    // --- tick body ----------------------------------------------------------
    StateMachine::update(millis());

    Snapshot s = {};
    s.tick          = tick;
    s.state         = StateMachine::state();
    s.faultsActive  = Faults::active();
    s.faultsLatched = Faults::latched();
    s.estopHalted   = EstopOutput::halted();
    s.linkOnline    = StateMachine::linkOnline();
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        s.endstopTripped[m] = (digitalRead(Board::ENDSTOP[m]) == LOW);
    }

    uint32_t bodyUs = micros() - nowUs;
    if (bodyUs > loopMaxUs) loopMaxUs = bodyUs;
    s.loopMaxUs = loopMaxUs;
    SharedState::publish(s);
}
