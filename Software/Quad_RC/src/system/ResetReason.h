#pragma once
// =============================================================================
//  ResetReason.h - why this boot happened, and where a watchdog reset hit
//
//  The RP2040 keeps the cause of its last reset (power-on / brown-out, RUN
//  pin, deliberate reboot, watchdog timeout) until the next one. capture()
//  reads it once, as the FIRST thing in setup(): arming the watchdog
//  overwrites the marker that tells a watchdog timeout from a deliberate
//  rp2040.reboot(), so read after Watchdog::begin() every reboot would look
//  like a hang.
//
//  A watchdog reset leaves no other trace - FaultRestart only records the
//  restarts it makes itself. So bring-up also drops a breadcrumb: mark()
//  writes the stage being entered into watchdog scratch register 3, which
//  survives a watchdog reset (FaultRestart uses 0-2, the SDK reserves 4-7).
//  After a watchdog reset the next boot reports which stage was running when
//  it hit, and how many watchdog resets in a row have happened without the
//  control loop ever getting started.
//
//  Shown by 'status' and 'faults' as the "reset" line.
// =============================================================================
#include <Arduino.h>

enum class BootStage : uint8_t {
    NONE = 0,       // no breadcrumb (power-on: scratch cleared)
    START,          // setup() entered
    BOARD,          // board probe, safe-state pins
    CORE_INIT,      // fault record, shared state, buses
    SETTINGS,       // settings load from flash
    CONSOLE,        // serial + console
    REMOTE_UPDATE,  // program-load staging (LittleFS)
    ANIMCOM,        // RS485 receiver
    LOCAL_UI,       // TFT / local UI
    CORE1_START,    // setup() done; core 1 bringing up motors, encoders, Roboclaw
    RUNNING,        // core 1 control loop ticking
};

class ResetReason {
public:
    static void capture();              // FIRST line of setup(), before the watchdog is armed
    static void mark(BootStage stage);  // entering a bring-up stage

    static RP2040::resetReason_t reason() { return _reason; }
    static bool        watchdog()        { return _reason == RP2040::WDT_RESET; }
    static BootStage   watchdogStage()   { return _wdtStage; }   // where the watchdog hit
    static uint8_t     watchdogInARow()  { return _wdtInARow; }  // before reaching RUNNING

    static const char* reasonName(RP2040::resetReason_t r);
    static const char* stageName(BootStage s);

private:
    static RP2040::resetReason_t _reason;
    static BootStage _wdtStage;
    static uint8_t   _wdtInARow;
};
