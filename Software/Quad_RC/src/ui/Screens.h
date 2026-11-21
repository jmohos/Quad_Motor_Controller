#pragma once
// =============================================================================
//  Screens.h - the screens of the local interface
//
//  A screen renders from the control-loop snapshot and reports whether it
//  consumed a knob event. Consuming a turn is what stops the screen ring from
//  moving, so a screen captures the knob only while the operator has clicked
//  into it - and a long press always gets back out. No screen is ever locked
//  to a system state (docs/ui_design.md section 2).
// =============================================================================
#include <Arduino.h>
#include "../drivers/KnobInput.h"
#include "../system/SharedState.h"

class Screen {
public:
    virtual ~Screen() = default;
    virtual const char* name() const = 0;
    virtual void enter() {}
    virtual void leave() {}
    virtual void draw(const Snapshot& s) = 0;
    virtual bool onEvent(KnobEvent e) { (void)e; return false; }

    // The boot splash paints the whole panel itself; everything else gets the
    // standard banner and title bar.
    virtual bool showsChrome() const { return true; }
};

// Order defines the ring the knob turns through.
enum UiScreenId : uint8_t {
    SCREEN_STATUS = 0,
    SCREEN_CHANNEL,
    SCREEN_HOMING,
    SCREEN_MANUAL,
    SCREEN_FAULTS,
    SCREEN_LINK,
    SCREEN_SETTINGS,
    SCREEN_COUNT
};

Screen* screens_get(uint8_t id);
Screen* screens_boot();
Screen* screens_settings();

// The single screen of a stand-alone (LocalSpeed) station, or nullptr for a
// normal show station. First call also seeds LocalControl from the program.
Screen* screens_local();

// Status screen asks Ui to open a channel; -1 when nothing was requested.
int8_t screens_takeChannelRequest();
void   screens_selectChannel(uint8_t ch);
