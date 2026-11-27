#include "Settings.h"
#include <EEPROM.h>
#include "Faults.h"
#include "Watchdog.h"

SettingsData Settings::d;
Settings::LoadResult Settings::_loadResult = Settings::LoadResult::DEFAULTED;
uint16_t Settings::_migratedFrom = 0;
uint8_t  Settings::_bootStationId = 0;

static constexpr int kEepromSize = 1024;   // > sizeof(SettingsData), room to grow

// Fields carved from 'reserved' must leave the v7 layout exactly as it was,
// or every saved board fails its CRC (and loses its settings) on upgrade.
static_assert(offsetof(SettingsData, crc) - offsetof(SettingsData, autoRun) == 16,
              "v7 flag block changed size - that needs a version bump and migration");
static volatile bool s_flashStalled = false;

void Settings::noteFlashStall() {
    s_flashStalled = true;
}

bool Settings::consumeFlashStall() {
    bool was = s_flashStalled;
    s_flashStalled = false;
    return was;
}

void Settings::begin() {
    EEPROM.begin(kEepromSize);
    _migratedFrom = 0;
    if (!load()) {
        defaults();
        _loadResult = LoadResult::DEFAULTED;
        Faults::raise(FAULT_NVM_INVALID);
    } else if (_migratedFrom) {
        _loadResult = LoadResult::MIGRATED;
    } else {
        _loadResult = LoadResult::LOADED;
    }
    _bootStationId = d.stationId;
}

// --- historical layouts, kept verbatim so any older board migrates --------
//
//  EVERY past version is carried, not just the previous one. Boards in a
//  fleet are reflashed at different times, so a controller can sit on a
//  years-old layout while others move ahead; dropping a migration silently
//  discards a bench-tuned configuration on exactly those boards. Adding a
//  version means adding a struct here and a branch below, permanently.
//
//  When adding a field, append it to the END of its struct where possible -
//  that keeps each new historical struct a pure prefix of the last and makes
//  these migrations mechanical.
namespace {

struct ServoSettingsOld {         // v4..v6 had no 'type' field
    float minDeg, maxDeg, startupDeg, slewDpsMax;
};

// v4: before homeOffsetDeg (v5) and encInvert (v6)
struct MotorSettingsV4 {
    uint8_t  motorType, encoderType, endstopType, homeOnStart;
    uint8_t  homeDir, invert, jogMode, idleHold;
    float    homeSpeedDps, homeTimeoutS, homeDistanceLimitDeg;
    int32_t  countsPerRev;
    float    gearRatio;
    float    velKp, velKi, velKd;
    uint32_t velMaxQpps;
    float    posKp, posKi, posKd;
    float    travelMinDeg, travelMaxDeg, traverseVelDps;
    float    accelDps2, maxVelDps;
};
struct SettingsDataV4 {
    uint32_t magic;
    uint16_t version;
    uint8_t  stationId, rcAddr;
    MotorSettingsV4 motor[Board::NUM_MOTORS];
    ServoSettingsOld servo[Board::NUM_SERVOS];
    uint8_t  autoRun;
    uint8_t  reserved[15];        // endstopHitPolicy was carved from here
    uint32_t crc;
};

// v5: adds homeOffsetDeg
struct MotorSettingsV5 {
    uint8_t  motorType, encoderType, endstopType, homeOnStart;
    uint8_t  homeDir, invert, jogMode, idleHold;
    float    homeSpeedDps, homeTimeoutS, homeDistanceLimitDeg, homeOffsetDeg;
    int32_t  countsPerRev;
    float    gearRatio;
    float    velKp, velKi, velKd;
    uint32_t velMaxQpps;
    float    posKp, posKi, posKd;
    float    travelMinDeg, travelMaxDeg, traverseVelDps;
    float    accelDps2, maxVelDps;
};
struct SettingsDataV5 {
    uint32_t magic;
    uint16_t version;
    uint8_t  stationId, rcAddr;
    MotorSettingsV5 motor[Board::NUM_MOTORS];
    ServoSettingsOld servo[Board::NUM_SERVOS];
    uint8_t  autoRun;
    uint8_t  endstopHitPolicy;    // carved from reserved without a bump
    uint8_t  reserved[14];
    uint32_t crc;
};

// v6: adds encInvert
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
    ServoSettingsOld servo[Board::NUM_SERVOS];
    uint8_t  autoRun, endstopHitPolicy;
    uint8_t  reserved[14];
    uint32_t crc;
};

// Field names are identical across every version, so one template copies the
// shared body and each caller fills in only what its version added.
template <typename T>
void copyShared(MotorSettings& n, const T& o) {
    n.motorType   = o.motorType;   n.encoderType = o.encoderType;
    n.endstopType = o.endstopType; n.homeOnStart = o.homeOnStart;
    n.homeDir     = o.homeDir;     n.invert      = o.invert;
    n.jogMode     = o.jogMode;     n.idleHold    = o.idleHold;
    n.homeSpeedDps = o.homeSpeedDps;
    n.homeTimeoutS = o.homeTimeoutS;
    n.homeDistanceLimitDeg = o.homeDistanceLimitDeg;
    n.countsPerRev = o.countsPerRev;  n.gearRatio = o.gearRatio;
    n.velKp = o.velKp; n.velKi = o.velKi; n.velKd = o.velKd;
    n.velMaxQpps = o.velMaxQpps;
    n.posKp = o.posKp; n.posKi = o.posKi; n.posKd = o.posKd;
    n.travelMinDeg = o.travelMinDeg;  n.travelMaxDeg = o.travelMaxDeg;
    n.traverseVelDps = o.traverseVelDps;
    n.accelDps2 = o.accelDps2;        n.maxVelDps = o.maxVelDps;
}

void copyServos(const ServoSettingsOld* old) {
    for (uint8_t s = 0; s < Board::NUM_SERVOS; s++) {
        ServoSettings& n = Settings::d.servo[s];
        n.minDeg = old[s].minDeg;         n.maxDeg = old[s].maxDeg;
        n.startupDeg = old[s].startupDeg; n.slewDpsMax = old[s].slewDpsMax;
        // These boards were driving both servos; keep them fitted rather
        // than silently switching outputs off on upgrade.
        n.type = (uint8_t)ServoType::SERVO;
    }
}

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
        if (old.crc != crc32(&old, sizeof(old) - sizeof(uint32_t))) return false;
        defaults();
        d.stationId = old.stationId;  d.rcAddr = old.rcAddr;
        d.autoRun   = old.autoRun;    d.endstopHitPolicy = old.endstopHitPolicy;
        for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
            copyShared(d.motor[m], old.motor[m]);
            d.motor[m].homeOffsetDeg = old.motor[m].homeOffsetDeg;
            d.motor[m].encInvert     = old.motor[m].encInvert;
        }
        copyServos(old.servo);
        _migratedFrom = 6;
        return true;
    }

    if (hdr.version == 5) {
        SettingsDataV5 old;
        EEPROM.get(0, old);
        if (old.crc != crc32(&old, sizeof(old) - sizeof(uint32_t))) return false;
        defaults();
        d.stationId = old.stationId;  d.rcAddr = old.rcAddr;
        d.autoRun   = old.autoRun;    d.endstopHitPolicy = old.endstopHitPolicy;
        for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
            copyShared(d.motor[m], old.motor[m]);
            d.motor[m].homeOffsetDeg = old.motor[m].homeOffsetDeg;
            // encInvert keeps its default (off)
        }
        copyServos(old.servo);
        _migratedFrom = 5;
        return true;
    }

    if (hdr.version == 4) {
        SettingsDataV4 old;
        EEPROM.get(0, old);
        if (old.crc != crc32(&old, sizeof(old) - sizeof(uint32_t))) return false;
        defaults();
        d.stationId = old.stationId;  d.rcAddr = old.rcAddr;
        d.autoRun   = old.autoRun;
        // endstopHitPolicy and homeOffsetDeg keep their defaults
        for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
            copyShared(d.motor[m], old.motor[m]);
        }
        copyServos(old.servo);
        _migratedFrom = 4;
        return true;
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
    // The erase/program parks core 1 and blocks core 0 for tens of
    // milliseconds; start it with a full watchdog budget so a deliberate
    // stall is never mistaken for a hang.
    s_flashStalled = true;
    Watchdog::pause();
    EEPROM.commit();
    Watchdog::pause();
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

    // A Quad V1 board has no Roboclaw: its natural channel is BTS7960 + AS5600.
    const bool v1 = Board::detected() == Board::BoardModel::QUAD_V1;
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        MotorSettings& ms = d.motor[m];
        ms.motorType   = (uint8_t)(v1 ? MotorType::BTS7960 : MotorType::ROBOCLAW);
        ms.encoderType = (uint8_t)(v1 ? EncoderType::AS5600 : EncoderType::QUADRATURE);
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
        ms.countsPerRev = v1 ? 4096 : 2000;   // AS5600: 12-bit, one turn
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
