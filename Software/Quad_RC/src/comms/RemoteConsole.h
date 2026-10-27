#pragma once
// =============================================================================
//  RemoteConsole.h - the console's second terminal, over AnimCom RS485 (core 0)
//
//  A Print sink plus two byte rings. AnimComSlave feeds CONSOLE_IN text in
//  and drains output into CONSOLE_POLL replies; the Console reads the input
//  and prints into it exactly as it does to USB. Everything here runs on
//  core 0 (AnimComSlave::poll and Console::poll), so no locking.
//
//  Output nobody polls for is kept until the ring fills, then new output is
//  dropped and counted - a console with no laptop attached costs nothing.
// =============================================================================
#include <Arduino.h>

class RemoteConsole : public Print {
public:
    static RemoteConsole& port();

    size_t write(uint8_t c) override;
    using Print::write;

    // Bus side
    void   pushInput(const uint8_t* data, uint8_t n);
    size_t takeOutput(uint8_t* dst, size_t max);
    size_t pendingOutput() const { return _outCount; }

    // Console side
    bool readChar(char& c);

    uint32_t droppedOutput() const { return _outDropped; }

private:
    static constexpr size_t kOutSize = 4096;   // a full 'cfg show' and more
    static constexpr size_t kInSize  = 256;

    uint8_t  _out[kOutSize];
    size_t   _outHead = 0, _outCount = 0;
    uint32_t _outDropped = 0;

    uint8_t  _in[kInSize];
    size_t   _inHead = 0, _inCount = 0;
};
