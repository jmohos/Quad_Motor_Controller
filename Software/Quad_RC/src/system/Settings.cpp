#include "Settings.h"
#include <EEPROM.h>
#include "Faults.h"

SettingsData Settings::d;

static constexpr int kEepromSize = 1024;   // > sizeof(SettingsData), room to grow
static volatile bool s_flashStalled = false;

bool Settings::consumeFlashStall() {
    bool was = s_flashStalled;
    s_flashStalled = false;
    return was;
}

void Settings::begin() {
    EEPROM.begin(kEepromSize);
    if (!load()) {
        defaults();
        Faults::raise(FAULT_NVM_INVALID);
    }
}

bool Settings::load() {
    SettingsData tmp;
    EEPROM.get(0, tmp);
    if (tmp.magic != kMagic || tmp.version != kVersion) return false;
    uint32_t expect = crc32(&tmp, sizeof(SettingsData) - sizeof(uint32_t));
    if (tmp.crc != expect) return false;
    d = tmp;
    return true;
}

void Settings::save() {
    d.magic   = kMagic;
    d.version = kVersion;
    d.crc     = crc32(&d, sizeof(SettingsData) - sizeof(uint32_t));
    EEPROM.put(0, d);
    // EEPROM.commit() itself disables interrupts and parks core 1 for the
    // flash erase/program (framework EEPROM.cpp). Do NOT wrap it in another
    // idleOtherCore() - nesting the lockout deadlocks core 0.
    s_flashStalled = true;
    EEPROM.commit();
}

void Settings::defaults() {
    d = SettingsData{};
    d.magic     = kMagic;
    d.version   = kVersion;
    d.stationId = 0x03;
    d.rcAddr    = Board::ROBOCLAW_DEFAULT_ADDR;

    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        MotorSettings& ms = d.motor[m];
        ms.motorType   = (uint8_t)MotorType::ROBOCLAW;
        ms.encoderType = (uint8_t)EncoderType::QUADRATURE;
        ms.endstopType = (uint8_t)EndstopType::NONE;
        ms.homeOnStart = 0;
        ms.homeDir     = (uint8_t)HomeDir::CW;
        ms.invert      = 0;
        ms.jogMode     = (uint8_t)JogMode::VELOCITY;
        ms.idleHold    = 0;   // fully free unless actively commanded

        ms.homeSpeedDps         = 30.0f;
        ms.homeTimeoutS         = 20.0f;
        ms.homeDistanceLimitDeg = 400.0f;

        // 500-line quadrature x4 edges; MUST be set for the actual encoder.
        ms.countsPerRev = 2000;
        ms.gearRatio    = 1.0f;

        // Starting PID values - tune per motor before closed-loop running.
        ms.velKp = 1.0f;  ms.velKi = 0.5f;  ms.velKd = 0.25f;
        ms.velMaxQpps = 5000;
        ms.posKp = 3.0f;  ms.posKi = 0.0f;  ms.posKd = 0.0f;

        ms.travelMinDeg   = 0.0f;
        ms.travelMaxDeg   = 355.0f;
        ms.traverseVelDps = 90.0f;
    }

    for (uint8_t s = 0; s < Board::NUM_SERVOS; s++) {
        ServoSettings& sv = d.servo[s];
        sv.minDeg     = 0.0f;
        sv.maxDeg     = 180.0f;
        sv.startupDeg = 90.0f;
        sv.slewDpsMax = 90.0f;
    }
}

uint32_t Settings::crc32(const void* data, size_t len) {
    const uint8_t* p = (const uint8_t*)data;
    uint32_t crc = 0xFFFFFFFFu;
    while (len--) {
        crc ^= *p++;
        for (uint8_t i = 0; i < 8; i++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}
