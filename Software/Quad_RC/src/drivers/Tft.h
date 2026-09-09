#pragma once
// =============================================================================
//  Tft.h - ST7735S 128x160 display, portrait, write-only over SPI0
//
//  Screens describe WHAT to show; this owns how it gets there. The important
//  mechanism is field(): a full redraw of this panel costs ~40 ms at 8 MHz,
//  far too slow for a 20 Hz refresh, so each field remembers what it last
//  drew and repaints only when its text or colour actually changes. A screen
//  can therefore be written as a plain list of fields, redrawn every tick,
//  and still cost almost nothing while the values are steady.
//
//  Colours come from ui/Theme.h. Nothing here picks a colour of its own.
// =============================================================================
#include <Arduino.h>

class Tft {
public:
    static void begin();
    static bool ready() { return _ready; }

    // Whole-screen operations
    static void clear();
    static void invalidate();     // force every field to repaint (screen change)

    // Full-width state banner across the top: what the machine is doing.
    static void banner(const char* left, const char* right, uint16_t bg);

    // The row below it: what the operator is looking at. Kept separate so the
    // two can never collide, which is what made the first attempt unreadable.
    static void titleBar(const char* text);

    static void rule(int16_t y);                       // horizontal separator
    static void text(int16_t x, int16_t y, uint8_t size, uint16_t fg,
                     const char* s);                   // uncached, erases nothing

    // Cached field. slot must be unique and stable within a screen; widthChars
    // sizes the erase, so it must cover the longest string the field can show.
    static void field(uint8_t slot, int16_t x, int16_t y, uint8_t size,
                      uint16_t fg, uint8_t widthChars, const char* fmt, ...);

    // Small filled marker - used for endstop/health dots.
    static void dot(uint8_t slot, int16_t x, int16_t y, uint16_t colour);

    static constexpr int16_t W = 128;
    static constexpr int16_t H = 160;
    static constexpr int16_t BANNER_H = 18;
    static constexpr int16_t TITLE_Y  = 18;
    static constexpr int16_t TITLE_H  = 12;
    static constexpr uint8_t CHAR_W = 6;    // Adafruit 5x7 font advance
    static constexpr uint8_t CHAR_H = 8;
    static constexpr uint8_t MAX_SLOTS = 48;

private:
    struct Slot {
        char     text[22];
        uint16_t colour;
        bool     used;
    };
    static Slot _slot[MAX_SLOTS];
    static bool _ready;

    // Banner cache. Held here rather than in function statics so that
    // invalidate() can reset it - otherwise a screen change repaints the
    // background and the banner, believing itself unchanged, never redraws.
    static uint16_t _bannerBg;
    static char     _bannerLeft[12];
    static char     _bannerRight[12];
};
