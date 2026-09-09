#pragma once
// =============================================================================
//  Theme.h — the ONE place UI colors are defined (RGB565 for ST7735)
//
//  Color carries system state and nothing else, and the mapping never varies:
//    green  = running / healthy          yellow = transitional / caution
//    red    = fault                      blue   = idle on purpose
//    orange = operator manual control    white  = data      grey = labels
//  Screens take colors from these tokens; no screen file may name a color.
// =============================================================================
#include <Arduino.h>
#include "../system/States.h"

namespace Theme {

constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

// --- Palette -----------------------------------------------------------------
constexpr uint16_t BG      = rgb565(0, 0, 0);         // screen ground
constexpr uint16_t DATA    = rgb565(255, 255, 255);   // live values
constexpr uint16_t LABEL   = rgb565(140, 150, 145);   // captions, units
constexpr uint16_t RULE    = rgb565(55, 62, 58);      // separator lines

constexpr uint16_t RUN     = rgb565(40, 205, 90);     // healthy / running
constexpr uint16_t CAUTION = rgb565(250, 200, 40);    // homing, offline-local
constexpr uint16_t FAULT   = rgb565(230, 55, 45);     // critical fault
constexpr uint16_t IDLE    = rgb565(70, 130, 235);    // stopped on purpose
constexpr uint16_t MANUAL  = rgb565(245, 130, 30);    // operator has control

// Text color that stays readable on top of each banner color.
constexpr uint16_t ON_BANNER = rgb565(10, 12, 10);

// --- State banner mapping ----------------------------------------------------
inline uint16_t stateColor(SysState s) {
    switch (s) {
        case SysState::BOOT:             return IDLE;
        case SysState::HOME:             return CAUTION;
        case SysState::ONLINE_REMOTE_OP: return RUN;
        case SysState::OFFLINE_LOCAL_OP: return CAUTION;
        case SysState::MANUAL_LOCAL_OP:  return MANUAL;
        case SysState::FAULT:            return FAULT;
        default:                         return LABEL;
    }
}

} // namespace Theme
