#pragma once
// =============================================================================
//  JogBus.h - core 0 -> core 1 manual-motion mailbox
//
//  The console (and later the Manual screen) posts jog requests here; the
//  control loop applies them to the motor channels only while the system is
//  in MANUAL_LOCAL_OP, and clears them on leaving that state.
// =============================================================================
#include <Arduino.h>
#include <pico/mutex.h>
#include "../board/Board.h"

enum class JogKind : uint8_t { NONE = 0, VELOCITY, POSITION, DUTY };

struct JogRequest {
    JogKind kind = JogKind::NONE;
    float   value = 0.0f;
};

class JogBus {
public:
    static void begin();
    static void set(uint8_t motor, JogKind kind, float value);   // core 0
    static JogRequest get(uint8_t motor);                        // core 1
    static void clearAll();

private:
    static mutex_t    _mtx;
    static JogRequest _req[Board::NUM_MOTORS];
};
