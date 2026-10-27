#include "RemoteUpdate.h"
#include <LittleFS.h>
#include <Updater.h>
#include "AnimComProtocol.h"
#include "../system/JogBus.h"
#include "../system/Settings.h"
#include "../system/SharedState.h"
#include "../system/Watchdog.h"

volatile bool RemoteUpdate::_holding = false;
bool     RemoteUpdate::_active = false;
bool     RemoteUpdate::_staged = false;
uint32_t RemoteUpdate::_size = 0;
uint32_t RemoteUpdate::_crcExpected = 0;
uint32_t RemoteUpdate::_crc = 0;
uint32_t RemoteUpdate::_next = 0;
uint32_t RemoteUpdate::_lastMs = 0;
const char* RemoteUpdate::_fwName = "";
uint8_t  RemoteUpdate::_head[256];
uint8_t  RemoteUpdate::_nameMatch = 0;
bool     RemoteUpdate::_nameSeen = false;

// The newest chunk is held back from the Updater until END has checked the
// whole image. The Updater has no public cancel: once it holds every byte,
// end() stages the file whatever we think of it. Short by one chunk, end()
// discards instead - so a bad image can never be staged.
static uint8_t  s_tail[ANIMCOM_UPDATE_DATA_MAX];
static uint8_t  s_tailLen = 0;

static uint32_t rd32(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void wr32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

// CRC-32 as zlib / Python's zlib.crc32 (reflected 0xEDB88320), streamed.
static uint32_t crc32Update(uint32_t crc, const uint8_t* p, size_t n) {
    crc = ~crc;
    while (n--) {
        crc ^= *p++;
        for (uint8_t k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

// The RP2040 boot ROM's check on boot2: CRC-32/MPEG-2 of the first 252
// bytes, stored little-endian in the next 4. Any real image passes it.
static uint32_t crc32Mpeg2(const uint8_t* p, size_t n) {
    uint32_t crc = 0xFFFFFFFFu;
    while (n--) {
        crc ^= (uint32_t)(*p++) << 24;
        for (uint8_t k = 0; k < 8; k++) crc = (crc & 0x80000000u) ? (crc << 1) ^ 0x04C11DB7u : (crc << 1);
    }
    return crc;
}

// Every LittleFS write parks core 1; tell the control loop and the watchdog
// it is deliberate, as cfg save does.
static void flashAhead() {
    Settings::noteFlashStall();
    Watchdog::pause();
}

static bool updaterWrite(const uint8_t* p, size_t n) {
    flashAhead();
    bool ok = Update.write(const_cast<uint8_t*>(p), n) == n;
    Watchdog::pause();
    return ok;
}

void RemoteUpdate::begin(const char* fwName) {
    _fwName = fwName;
}

void RemoteUpdate::abort() {
    if (_active && Update.isRunning()) {
        flashAhead();
        Update.end();          // short of its size (see s_tail): discards, never stages
        Watchdog::pause();
    }
    if (_staged) {
        // A staged image is installed by whatever boot comes next; delete
        // the loader's command file (ota_command.h) so this one never is.
        flashAhead();
        LittleFS.remove("otacommand.bin");
        Watchdog::pause();
    }
    _active = false;
    _staged = false;
    s_tailLen = 0;
    _holding = false;          // motors back to the state machine
}

void RemoteUpdate::poll(uint32_t nowMs) {
    if ((_active || _staged) && nowMs - _lastMs > ANIMCOM_UPDATE_IDLE_MS) abort();
}

void RemoteUpdate::scanImage(const uint8_t* p, uint8_t n) {
    for (uint8_t i = 0; i < n; i++) {
        uint32_t at = _next + i;
        if (at < sizeof(_head)) _head[at] = p[i];
        // Streaming match for the firmware name. It has no prefix that is
        // also a suffix, so restarting on a mismatch cannot skip a match.
        if (_nameSeen || !_fwName[0]) continue;
        if (p[i] == (uint8_t)_fwName[_nameMatch]) {
            if (_fwName[++_nameMatch] == '\0') _nameSeen = true;
        } else {
            _nameMatch = (p[i] == (uint8_t)_fwName[0]) ? 1 : 0;
        }
    }
}

bool RemoteUpdate::imageLooksRight() {
    if (_size >= 2 && _head[0] == 0x1F && _head[1] == 0x8B) return true;   // gzip
    if (_size < sizeof(_head)) return false;
    return crc32Mpeg2(_head, 252) == rd32(&_head[252]) && _nameSeen;
}

int RemoteUpdate::handle(uint8_t msgType, const uint8_t* p, uint8_t len, uint8_t* reply) {
    _lastMs = millis();

    switch (msgType) {

    case ANIMCOM_MSG_UPDATE_BEGIN: {
        if (len < 12) { reply[0] = ANIMCOM_UPD_BAD_SIZE; return 1; }
        if (rd32(&p[8]) != ANIMCOM_UPDATE_KEY) { reply[0] = ANIMCOM_UPD_BAD_KEY; return 1; }
        Snapshot s = SharedState::read();
        if (!_active && (s.state == SysState::HOME || s.animStepRunning)) {
            reply[0] = ANIMCOM_UPD_BUSY;
            return 1;
        }
        abort();                                  // a fresh BEGIN restarts cleanly
        uint32_t size = rd32(&p[0]);
        if (size < 2) { reply[0] = ANIMCOM_UPD_BAD_SIZE; return 1; }

        _holding = true;                          // coast before the first flash write
        JogBus::clearAll();
        flashAhead();
        bool ok = Update.begin(size);             // mounts (or formats) LittleFS
        Watchdog::pause();
        if (!ok) {
            _holding = false;
            reply[0] = (Update.getError() == UPDATE_ERROR_SIZE ||
                        Update.getError() == UPDATE_ERROR_SPACE) ? ANIMCOM_UPD_BAD_SIZE
                                                                 : ANIMCOM_UPD_FS_ERROR;
            return 1;
        }
        _active = true;
        _size = size;
        _crcExpected = rd32(&p[4]);
        _crc = 0;
        _next = 0;
        _nameMatch = 0;
        _nameSeen = false;
        s_tailLen = 0;
        reply[0] = ANIMCOM_UPD_OK;
        return 1;
    }

    case ANIMCOM_MSG_UPDATE_DATA: {
        if (!_active || len < 5) return -1;
        uint32_t off = rd32(&p[0]);
        uint8_t  n = (uint8_t)(len - 4);
        if (off != _next || n > ANIMCOM_UPDATE_DATA_MAX || _next + n > _size) return -1;
        if (s_tailLen && !updaterWrite(s_tail, s_tailLen)) { abort(); return -1; }
        memcpy(s_tail, &p[4], n);
        s_tailLen = n;
        scanImage(&p[4], n);
        _crc = crc32Update(_crc, &p[4], n);
        _next += n;
        return -1;
    }

    case ANIMCOM_MSG_UPDATE_STATUS:
        reply[0] = _active ? ANIMCOM_UPD_OK : ANIMCOM_UPD_NOT_ACTIVE;
        wr32(&reply[1], _next);
        return 5;

    case ANIMCOM_MSG_UPDATE_END: {
        if (!_active) { reply[0] = ANIMCOM_UPD_NOT_ACTIVE; return 1; }
        if (_next != _size) { reply[0] = ANIMCOM_UPD_INCOMPLETE; return 1; }
        uint8_t status = ANIMCOM_UPD_OK;
        if      (_crc != _crcExpected)  status = ANIMCOM_UPD_BAD_CRC;
        else if (!imageLooksRight())    status = ANIMCOM_UPD_BAD_IMAGE;
        if (status != ANIMCOM_UPD_OK) { abort(); reply[0] = status; return 1; }

        bool ok = updaterWrite(s_tail, s_tailLen);
        s_tailLen = 0;
        flashAhead();
        ok = ok && Update.end();                  // stages firmware.bin for the OTA loader
        Watchdog::pause();
        _active = false;
        if (!ok) { abort(); reply[0] = ANIMCOM_UPD_FS_ERROR; return 1; }
        _staged = true;                           // motors stay coasting until COMMIT
        reply[0] = ANIMCOM_UPD_OK;
        return 1;
    }

    case ANIMCOM_MSG_UPDATE_COMMIT:
        if (len < 4 || rd32(&p[0]) != ANIMCOM_UPDATE_KEY) { reply[0] = ANIMCOM_UPD_BAD_KEY; return 1; }
        if (!_staged) { reply[0] = ANIMCOM_UPD_NOT_STAGED; return 1; }
        reply[0] = ANIMCOM_UPD_OK;
        return 1;                                 // AnimComSlave reboots once this is sent

    case ANIMCOM_MSG_UPDATE_ABORT:
        abort();
        reply[0] = ANIMCOM_UPD_OK;
        return 1;

    default:
        return -1;
    }
}
