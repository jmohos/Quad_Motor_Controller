#pragma once
// =============================================================================
//  LocalControl.h - knob-driven run/stop and speed, core 0 -> core 1
//
//  For a stand-alone station whose program carries a LocalSpeed spec (e.g.
//  station 20, the Volcano): the operator's knob is the show controller.
//  The UI (core 0) owns these values; the control loop (core 1) reads them
//  every tick and plays the program at that speed, or stops it. Each value
//  is a single aligned word, so no lock is needed.
// =============================================================================
#include <Arduino.h>

class LocalControl {
public:
    static void  begin(float rpm, bool running) { _rpm = rpm; _running = running; }
    static void  setRunning(bool on) { _running = on; }
    static bool  running()           { return _running; }
    static void  setRpm(float rpm)   { _rpm = rpm; }
    static float rpm()               { return _rpm; }

private:
    static inline volatile bool  _running = false;
    static inline volatile float _rpm = 0.0f;
};
