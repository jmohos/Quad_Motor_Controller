#pragma once
// =============================================================================
//  AnimComSlave.h - RS485 AnimCom receiver (core 0)
//
//  Byte-at-a-time frame parser (ported from the pre-rewrite firmware) plus
//  link supervision. Accepts frames addressed to this station's ID or to the
//  broadcast address, and publishes the resulting show state to AnimBus for
//  the control loop.
//
//  Link semantics (plan D4): silence is NOT a fault. When no valid frame has
//  arrived within Board::ANIMCOM_SILENCE_TIMEOUT_MS the link simply reads
//  offline, and the state machine falls back to OFFLINE_LOCAL_OP - the
//  station keeps performing at its default intensity. A burst of CRC/framing
//  errors raises the non-critical ANIMCOM ERRS warning.
//
//  The DE pin is held low (listening) except while answering a request
//  addressed to this station alone (events, remote console and program load).
// =============================================================================
#include <Arduino.h>
#include "AnimComProtocol.h"
#include "../system/AnimBus.h"

class AnimComSlave {
public:
    static void begin();
    static void poll();                       // call every core 0 loop pass

    // Bench-test overrides. While a control override is active, incoming
    // CONTROL_STATE frames are still counted as link activity but no longer
    // change the show state - otherwise a live master (which sends its own
    // state continuously) overwrites the injected command within a frame.
    static void simulateLink(bool online)  { _simLink = online; }
    static void simulateControl(uint8_t state, uint8_t pattern, uint8_t intensity);
    static void releaseControl();
    static bool linkSimulated()    { return _simLink; }
    static bool controlSimulated() { return _simControl; }

private:
    static void processByte(uint8_t b);
    static void dispatchFrame();
    static void republish();

    static void handleEvents();               // which point of the cycle was reached
    // Remote console (maintenance traffic - not show-link activity)
    static void handleConsoleIn();
    static void handleConsolePoll();
    static void sendReply(uint8_t msgType, const uint8_t* payload, uint8_t len);

    enum ParseState : uint8_t {
        PS_SYNC0 = 0, PS_SYNC1, PS_STATION, PS_SEQ, PS_TYPE, PS_LEN,
        PS_PAYLOAD, PS_CRC_HI, PS_CRC_LO
    };

    static AnimComFrame  _frame;
    static AnimShowState _show;
    static ParseState    _ps;
    static uint8_t       _payloadPos;
    static uint8_t       _crcHi;
    static uint8_t       _lastSeq;
    static bool          _firstFrame;
    static bool          _simLink;
    static bool          _simControl;
    static uint32_t      _errWindowMs;
    static uint8_t       _errWindowCount;
    static uint8_t       _txSeq;
    static uint8_t       _lastConsoleSeq;
    static bool          _consoleSeqValid;
};
