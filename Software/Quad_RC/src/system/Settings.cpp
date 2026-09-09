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

// --- v6 layout, kept verbatim so existing boards migrate in place ----------
// v7 adds a fitted/not-fitted type to ServoSettings. Only the immediately
// previous version is carried; anything older loads factory defaults and
// raises the NVM warning, which is what the setup guide says to expect.
namespace {
struct ServoSettingsV6 {          // v6 had no 'type' field
    float minDeg, maxDeg, startupDeg, slewDpsMax;
};
struct MotorSettingsV6 {
    uint8_t  motorType, encoderType, endstopType, homeOnStart;
    uint8_t  homeDir, invert, jogMode, idleHold, encInvert;
    float    homeSpeedDps, homeTimeoutS, homeDistanceLimitDeg, homeOffsetDeg;
    int32_t  countsPerRev;
    float    gearRatio;
    float    velKp, velKi, velKd;
    uint32_t velMaxQpps;
    float    posKp, posKi, posKd;
    float    travelMinDeg, travelMaxDeg, traverseVelDps;
    float    accelDps2, maxVelDps;
};
struct SettingsDataV6 {
    uint32_t magic;
    uint16_t version;
    uint8_t  stationId, rcAddr;
    MotorSettingsV6 motor[Board::NUM_MOTORS];
    ServoSettingsV6 servo[Board::NUM_SERVOS];
    uint8_t  autoRun, endstopHitPolicy;
    uint8_t  reserved[14];
    uint32_t crc;
};

} // namespace

bool Settings::load() {
    struct { uint32_t magic; uint16_t version; } hdr;
    EEPROM.get(0, hdr);
    if (hdr.magic != kMagic) return false;

    if (hdr.version == kVersion) {
        SettingsData tmp;
        EEPROM.get(0, tmp);
        if (tmp.crc != crc32(&tmp, sizeof(SettingsData) - sizeof(uint32_t))) return false;
        d = tmp;
        return true;
    }

    if (hdr.version == 6) {
        SettingsDataV6 old;
        EEPROM.get(0, old);
        if (old.crc != crc32(&old, sizeof(SettingsDataV6) - sizeof(uint32_t))) return false;
        defaults();
        d.stationId = old.stationId;
        d.rcAddr    = old.rcAddr;
        d.autoRun   = old.autoRun;
        d.endstopHitPolicy = old.endstopHitPolicy;
        for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
            const MotorSettingsV6& o = old.motor[m];
            MotorSettings& n = d.motor[m];
            n.motorType = o.motorType;     n.encoderType = o.encoderType;
            n.endstopType = o.endstopType; n.homeOnStart = o.homeOnStart;
            n.homeDir = o.homeDir;         n.invert = o.invert;
            n.jogMode = o.jogMode;         n.idleHold = o.idleHold;
            n.encInvert = o.encInvert;
            n.homeSpeedDps = o.homeSpeedDps;
            n.homeTimeoutS = o.homeTimeoutS;
            n.homeDistanceLimitDeg = o.homeDistanceLimitDeg;
            n.homeOffsetDeg = o.homeOffsetDeg;
            n.countsPerRev = o.countsPerRev;  n.gearRatio = o.gearRatio;
            n.velKp = o.velKp; n.velKi = o.velKi; n.velKd = o.velKd;
            n.velMaxQpps = o.velMaxQpps;
            n.posKp = o.posKp; n.posKi = o.posKi; n.posKd = o.posKd;
            n.travelMinDeg = o.travelMinDeg;  n.travelMaxDeg = o.travelMaxDeg;
            n.traverseVelDps = o.traverseVelDps;
            n.accelDps2 = o.accelDps2;        n.maxVelDps = o.maxVelDps;
        }
        for (uint8_t s = 0; s < Board::NUM_SERVOS; s++) {
            const ServoSettingsV6& o = old.servo[s];
            ServoSettings& n = d.servo[s];
            n.minDeg = o.minDeg;   n.maxDeg = o.maxDeg;
            n.startupDeg = o.startupDeg;  n.slewDpsMax = o.slewDpsMax;
            // A board upgrading from v6 was driving both servos, so keep them
            // fitted rather than silently switching outputs off.
            n.type = (uint8_t)ServoType::SERVO;
        }
        return true;   // 'cfg save' rewrites as v7
    }

    return false;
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
    // Off by default: a board must be told to perform, so a freshly booted
    // or bench-mounted station never lunges into its program on its own.
    d.autoRun   = 0;
    d.endstopHitPolicy = (uint8_t)EndstopHitPolicy::REHOME;

    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        MotorSettings& ms = d.motor[m];
        ms.motorType   = (uint8_t)MotorType::ROBOCLAW;
        ms.encoderType = (uint8_t)EncoderType::QUADRATURE;
        ms.endstopType = (uint8_t)EndstopType::NONE;
        ms.homeOnStart = 0;
        ms.homeDir     = (uint8_t)HomeDir::CW;
        ms.invert      = 0;
        ms.encInvert   = 0;
        ms.jogMode     = (uint8_t)JogMode::VELOCITY;
        ms.idleHold    = 0;   // fully free unless actively commanded

        ms.homeSpeedDps         = 30.0f;
        ms.homeTimeoutS         = 20.0f;
        ms.homeDistanceLimitDeg = 400.0f;
        ms.homeOffsetDeg        = 5.0f;   // clear of the switch; becomes 0 deg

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

        ms.accelDps2      = 200.0f;   // gentle ramp; tune per mechanism
        ms.maxVelDps      = 360.0f;   // clamp at/below the motor's free-run speed
    }

    for (uint8_t s = 0; s < Board::NUM_SERVOS; s++) {
        ServoSettings& sv = d.servo[s];
        sv.type       = (uint8_t)ServoType::SERVO;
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
