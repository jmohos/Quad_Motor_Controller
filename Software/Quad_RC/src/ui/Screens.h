#pragma once
// =============================================================================
//  Screens.h - the five screens of the local interface
//
//  A screen renders from the control-loop snapshot and returns whether it
//  consumed a knob event. Consuming a turn is what stops the screen ring from
//  moving, so a screen "captures" the knob only while it is mid-interaction.
// =============================================================================
#include <Arduino.h>
#include "../drivers/KnobInput.h"
#include "../system/SharedState.h"

class Screen {
public:
    virtual ~Screen() = default;
    virtual const char* name() const = 0;
    virtual void enter() {}                      // becoming visible
    virtual void leave() {}                      // being replaced
    virtual void draw(const Snapshot& s) = 0;
    virtual bool onEvent(KnobEvent e) { (void)e; return false; }
};

// Order defines the ring the knob turns through.
enum UiScreenId : uint8_t {
    SCREEN_HOME = 0,
    SCREEN_MOTORS,
    SCREEN_MANUAL,
    SCREEN_CONFIG,
    SCREEN_FAULTS,
    SCREEN_COUNT
};

Screen* screens_get(uint8_t id);
