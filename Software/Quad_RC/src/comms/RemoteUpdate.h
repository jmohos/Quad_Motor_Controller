#pragma once
// =============================================================================
//  RemoteUpdate.h - program load over AnimCom RS485 (core 0)
//
//  Receives a firmware image in UPDATE_* frames (AnimComProtocol.h), stages
//  it in LittleFS through the framework's Updater, and reboots into it. The
//  arduino-pico OTA loader built into every image copies a staged file into
//  program flash at boot and restarts the copy after a power cut, so the
//  station is never left half-written.
//
//  Safety: a session starts only while no show step runs and no axis homes,
//  and from then on every motor coasts (holding() - read by core 1) until
//  the reboot or an abort. That matters because every LittleFS write parks
//  core 1 for milliseconds; a motor left under closed-loop control would run
//  on its last output with nobody watching it.
//
//  The image is checked before it is staged: length and CRC-32 end to end,
//  and that it is this firmware - a raw image must carry the RP2040 boot2
//  checksum and the firmware name; a gzipped one is checked by the sender
//  (scripts/rs485_flash.py) and only its gzip signature here.
//
//  What this cannot do is roll back: an image that boots but cannot run its
//  RS485 receiver needs USB to recover. Prove every build on the bench first.
// =============================================================================
#include <Arduino.h>

class RemoteUpdate {
public:
    static void begin(const char* fwName);

    // One UPDATE_* request. Fills reply (up to 5 bytes) and returns its
    // length, or -1 for no reply (UPDATE_DATA).
    static int  handle(uint8_t msgType, const uint8_t* p, uint8_t len, uint8_t* reply);

    static void poll(uint32_t nowMs);      // abandons an idle session

    static bool holding() { return _holding; }   // core 1: coast every motor

    // For 'status' (core 0)
    static bool     receiving() { return _active; }
    static bool     staged()    { return _staged; }
    static uint32_t received()  { return _next; }
    static uint32_t size()      { return _size; }

private:
    static void   abort();
    static void   scanImage(const uint8_t* p, uint8_t n);
    static bool   imageLooksRight();

    static volatile bool _holding;
    static bool     _active;
    static bool     _staged;
    static uint32_t _size, _crcExpected, _crc, _next, _lastMs;
    static const char* _fwName;
    static uint8_t  _head[256];            // first bytes: boot2, gzip magic
    static uint8_t  _nameMatch;            // progress matching _fwName
    static bool     _nameSeen;
};
