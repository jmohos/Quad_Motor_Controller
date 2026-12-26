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

    // Servos 3/4 under manual control. active=false leaves the servo to
    // whatever else commands it (the animation, or its startup position).
    static void setServo(uint8_t servo, bool active, float deg);
    static bool servoActive(uint8_t servo);
    static float servoDeg(uint8_t servo);

    // 'zero' console command: the new stored zero is already in Settings;
    // this asks the control loop to re-reference the channel to it.
    // takeZero() returns true once per request.
    static void requestZero(uint8_t motor);
    static bool takeZero(uint8_t motor);

    // millis() of the last jog, servo or zero request: MANUAL's idle timer.
    static uint32_t lastActivityMs() { return _lastMs; }

private:
    static bool       _zeroReq[Board::NUM_MOTORS];
    static mutex_t    _mtx;
    static JogRequest _req[Board::NUM_MOTORS];
    static bool       _servoActive[Board::NUM_SERVOS];
    static float      _servoDeg[Board::NUM_SERVOS];
    static volatile uint32_t _lastMs;
};
