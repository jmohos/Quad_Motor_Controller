#include "ResetReason.h"

#include <hardware/watchdog.h>

// Scratch register 3 layout: [31:16] magic, [15:8] watchdog resets in a row,
// [7:0] BootStage. The magic tells a breadcrumb from the zero a power-on
// leaves (or anything else that might have been there).
static constexpr uint8_t  kScr       = 3;
static constexpr uint32_t kMagic16   = 0xB007u;

RP2040::resetReason_t ResetReason::_reason   = RP2040::UNKNOWN_RESET;
BootStage             ResetReason::_wdtStage  = BootStage::NONE;
uint8_t               ResetReason::_wdtInARow = 0;

static uint8_t g_count = 0;   // carried in the breadcrumb until RUNNING

static void writeCrumb(BootStage stage) {
    watchdog_hw->scratch[kScr] = (kMagic16 << 16) | ((uint32_t)g_count << 8) | (uint8_t)stage;
}

void ResetReason::capture() {
    _reason = rp2040.getResetReason();

    uint32_t w = watchdog_hw->scratch[kScr];
    bool valid = (w >> 16) == kMagic16;
    if (_reason == RP2040::WDT_RESET) {
        _wdtStage = valid ? (BootStage)(w & 0xFFu) : BootStage::NONE;
        uint8_t prev = valid ? (uint8_t)((w >> 8) & 0xFFu) : 0;
        _wdtInARow = (prev < 255) ? (uint8_t)(prev + 1) : 255;
    }
    g_count = _wdtInARow;   // 0 unless this boot was a watchdog reset
    writeCrumb(BootStage::START);
}

void ResetReason::mark(BootStage stage) {
    // The control loop got going: the run of watchdog resets is over.
    if (stage == BootStage::RUNNING) g_count = 0;
    writeCrumb(stage);
}

const char* ResetReason::reasonName(RP2040::resetReason_t r) {
    switch (r) {
        case RP2040::PWRON_RESET:    return "power-on or brown-out";
        case RP2040::RUN_PIN_RESET:  return "RUN pin (reset button)";
        case RP2040::SOFT_RESET:     return "software reboot";
        case RP2040::WDT_RESET:      return "WATCHDOG (hang)";
        case RP2040::DEBUG_RESET:    return "debugger";
        case RP2040::GLITCH_RESET:   return "supply glitch";
        case RP2040::BROWNOUT_RESET: return "brown-out";
        default:                     return "unknown";
    }
}

const char* ResetReason::stageName(BootStage s) {
    switch (s) {
        case BootStage::START:         return "setup start";
        case BootStage::BOARD:         return "board probe";
        case BootStage::CORE_INIT:     return "core init";
        case BootStage::SETTINGS:      return "settings (flash)";
        case BootStage::CONSOLE:       return "console";
        case BootStage::REMOTE_UPDATE: return "program-load staging";
        case BootStage::ANIMCOM:       return "AnimCom RS485";
        case BootStage::LOCAL_UI:       return "display / UI";
        case BootStage::CORE1_START:   return "core 1 bring-up";
        case BootStage::RUNNING:       return "running";
        default:                       return "unknown stage";
    }
}
