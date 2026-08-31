#pragma once
// =============================================================================
//  AnimBus.h - core 0 (RS485 slave) -> core 1 (control loop) mailbox
//
//  The AnimCom slave parses frames on core 0; the control loop consumes the
//  resulting show state on core 1. Like JogBus, this is the only crossing -
//  no shared protocol state, no parser reentrancy across cores.
// =============================================================================
#include <Arduino.h>
#include <pico/mutex.h>
#include "../board/Board.h"

enum class RemoteCmd : uint8_t { NONE = 0, VELOCITY, POSITION, DUTY };

struct AnimShowState {
    uint8_t  state = 0;          // ANIMCOM_STATE_*
    uint8_t  pattern = 0;
    uint8_t  intensity = 100;    // percent, 0-200
    bool     linkOnline = false; // frame seen within the silence timeout
    uint32_t lastFrameMs = 0;

    // Master-driven per-channel commands (ANIMCOM_STATE_MANUAL)
    RemoteCmd motorCmd[Board::NUM_MOTORS] = {RemoteCmd::NONE, RemoteCmd::NONE};
    float     motorVal[Board::NUM_MOTORS] = {0.0f, 0.0f};
    bool      servoSet[Board::NUM_SERVOS] = {false, false};
    float     servoDeg[Board::NUM_SERVOS] = {0.0f, 0.0f};

    // Link quality counters (diagnostics)
    uint32_t rxFrames = 0, crcErrors = 0, seqGaps = 0;
};

class AnimBus {
public:
    static void begin();
    static void publish(const AnimShowState& s);   // core 0
    static AnimShowState read();                   // core 1

private:
    static mutex_t      _mtx;
    static AnimShowState _s;
};
