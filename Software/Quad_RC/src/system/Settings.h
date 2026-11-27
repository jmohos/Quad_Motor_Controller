#pragma once
// =============================================================================
//  Settings.h - non-volatile board personality (schema v2)
//
//  One firmware binary; these values decide whether M1/M2 speak Roboclaw or
//  BTS7960, how homing behaves, servo limits, and the AnimCom station ID.
//  See docs/software_architecture_plan.md section 5.
//
//  Stored in flash-emulated EEPROM: magic + version + CRC32. Invalid content
//  loads factory defaults and raises FAULT_NVM_INVALID (a warning, not fatal).
// =============================================================================
#include <Arduino.h>
#include "../board/Board.h"

// Enum values are stored in NVM as uint8_t - append only, never renumber.
// NONE = no motor fitted on this channel: no driver is created, no bus
// traffic is generated, and animation programs skip it entirely.
enum class MotorType   : uint8_t { ROBOCLAW = 0, BTS7960 = 1, NONE = 2 };
enum class EncoderType : uint8_t { NONE = 0, QUADRATURE = 1, AS5600 = 2 };
enum class EndstopType : uint8_t { NONE = 0, LIMIT_SWITCH = 1 };
enum class HomeDir     : uint8_t { CW = 0, CCW = 1 };
enum class JogMode     : uint8_t { DUTY = 0, VELOCITY = 1, POSITION = 2 };

// What to do when a HOMED axis unexpectedly strikes its home switch during
// normal operation - it should be unreachable, so the position reference is
// suspect. REHOME is 0 so boards carrying an older settings blob (where the
// reserved bytes are zero) adopt the safe show behaviour without a migration.
enum class EndstopHitPolicy : uint8_t {
    REHOME = 0,   // re-establish zero and carry on - unattended recovery
    FAULT  = 1,   // stop everything until an operator acknowledges
    WARN   = 2,   // count it and keep running on the existing reference
    REST   = 3,   // switch is an acceptable resting stop (e.g. a heavy load
                  // sagging onto it): not a strike - no count, no re-zero;
                  // the interlock still allows motion back off the switch
};

struct MotorSettings {
    uint8_t  motorType;            // MotorType
    uint8_t  encoderType;          // EncoderType
    uint8_t  endstopType;          // EndstopType
    uint8_t  homeOnStart;          // 0/1
    uint8_t  homeDir;              // HomeDir
    uint8_t  invert;               // 0/1 - flip drive AND feedback together:
                                   // redefines which way is "forward" for the
                                   // mechanism, leaving the two consistent
    uint8_t  jogMode;              // JogMode - manual-screen knob behavior
    uint8_t  idleHold;             // idle (no active command): 0=coast free, 1=servo-hold 0 vel
    uint8_t  encInvert;            // v6: flip FEEDBACK ONLY, to correct an
                                   // encoder that counts against its motor.
                                   // BTS7960 only - see Bts7960Channel; on a
                                   // Roboclaw the loop is closed inside the
                                   // controller, so polarity must be fixed in
                                   // hardware and this is ignored.

    float    homeSpeedDps;         // creep speed toward endstop
    float    homeTimeoutS;         // abort homing after this long
    float    homeDistanceLimitDeg; // abort homing after this much travel
    float    homeOffsetDeg;        // v5: after tripping the switch, advance
                                   // this far back off it - THAT point becomes
                                   // 0 deg, so commanding 0 never re-touches
                                   // the switch. Must exceed the switch's
                                   // release distance. 0 = no back-off:
                                   // zero ON the switch (needs endstophit
                                   // rest).

    // Rotation calibration. Counts per OUTPUT-shaft rev = countsPerRev x gearRatio.
    //   countsPerRev: encoder counts per MOTOR shaft rev = encoder PPR x 4 edges
    //   gearRatio:    motor revs per output-shaft rev; 1.0 if encoder is on the output
    // Example - wheelchair motor, 400 PPR encoder, 21.5:1 gearbox:
    //   countsPerRev = 1600, gearRatio = 21.5 -> 34400 counts/output rev
    int32_t  countsPerRev;
    float    gearRatio;

    float    velKp, velKi, velKd;  // Roboclaw: pushed to its EEPROM; BTS: on-Pico
    uint32_t velMaxQpps;           // free-run speed, scales Roboclaw PID output

    float    posKp, posKi, posKd;  // position outer loop (always on-Pico)

    float    travelMinDeg, travelMaxDeg;  // constrained travel on output shaft
    float    traverseVelDps;       // default speed for position moves

    // v3 additions - keep at end (v2 blobs migrate on load)
    float    accelDps2;            // accel/decel ramp for velocity commands
    float    maxVelDps;            // absolute speed clamp, output deg/s
};

// A servo channel is either fitted or it is not. An unfitted channel drives
// no PWM and reports NONE on the status screen, exactly as an unfitted motor
// does - "unused" must look the same on every channel.
enum class ServoType : uint8_t { SERVO = 0, NONE = 1 };

struct ServoSettings {
    float minDeg, maxDeg;          // command clamp
    float startupDeg;              // position taken during HOME state
    float slewDpsMax;              // max output slew rate
    uint8_t type;                  // v7: ServoType
    uint8_t _pad[3];
};

struct SettingsData {
    uint32_t magic;
    uint16_t version;
    uint8_t  stationId;            // AnimCom RS485 station ID (0x01-0xFE)
    uint8_t  rcAddr;               // Roboclaw packet serial address
    MotorSettings motor[Board::NUM_MOTORS];
    ServoSettings servo[Board::NUM_SERVOS];

    // v4 additions
    uint8_t  autoRun;              // 0 = stay stopped when the master is silent
                                   // 1 = perform locally (design-notes fallback)
    uint8_t  endstopHitPolicy;     // EndstopHitPolicy (was reserved; 0 = REHOME)

    // Stored zero, set by the 'zero' console command (carved from reserved
    // without a bump: older blobs read zeroSet 0 = none). An AS5600 is
    // absolute over one turn, so with zeroSet on the boot position is taken
    // from the chip's angle instead of "wherever the shaft was at power-up",
    // and an axis with no endstop keeps its reference through a power cycle.
    // zeroRaw is the AS5600 angle (0..4095) at 0 deg. BTS7960 + AS5600 only;
    // homing, where it runs, still re-zeros on the switch.
    uint8_t  zeroSet[Board::NUM_MOTORS];   // 0/1
    int32_t  zeroRaw[Board::NUM_MOTORS];

    // Friction compensation, %duty added in the direction of motion by the
    // BTS7960 velocity loop (also carved from reserved: older blobs read 0 =
    // off). It cancels a gearmotor's breakaway friction so slow moves glide
    // instead of stick-slipping. BTS7960 + encoder only.
    uint8_t  frictionPct[Board::NUM_MOTORS];

    // Board model (Board::BoardModel; carved from reserved: older blobs read
    // 0 = AUTO, i.e. use the boot probe). Forces the model only when the
    // probe cannot be trusted; applies at boot, like the motor types.
    uint8_t  boardModel;
    uint8_t  reserved[13 - 6 * Board::NUM_MOTORS];  // room for future flags without a migration
    uint32_t crc;                  // CRC32 of everything above, keep last
};

class Settings {
public:
    static SettingsData d;         // live working copy; persist with save()

    static void begin();           // load; on failure apply defaults + raise fault

    // The station ID this boot runs as: d.stationId as loaded, fixed until
    // the next boot - like the motor types, and the animation program it
    // selects. Changing the setting over the RS485 console must not move the
    // station out from under the session that changed it, so the bus, the
    // display and the console all use this; a new ID applies after
    // 'cfg save' and a reboot.
    static uint8_t activeStationId()  { return _bootStationId; }
    static bool    stationIdPending() { return d.stationId != _bootStationId; }
    static bool load();            // true if flash content was valid
    static void save();            // write d to flash (multicore-safe)
    static void defaults();        // factory values into d (RAM only)

    static uint32_t crc32(const void* data, size_t len);

    // How begin() got the settings it is using. Reported on the console and
    // the UI: losing a bench-tuned configuration must never be silent, and a
    // migration is not persisted until the operator runs 'cfg save'.
    enum class LoadResult : uint8_t { LOADED, MIGRATED, DEFAULTED };
    static LoadResult loadResult()   { return _loadResult; }
    static uint16_t   migratedFrom() { return _migratedFrom; }

    // save() stalls core 1 for the flash write; the control loop consumes
    // this flag to skip its overrun fault for that deliberate stall.
    static bool consumeFlashStall();
    // For other flash writers (RemoteUpdate's LittleFS staging): call just
    // before the write, so the stall it causes is excused the same way.
    static void noteFlashStall();

private:
    static LoadResult _loadResult;
    static uint16_t   _migratedFrom;
    static uint8_t    _bootStationId;

public:
    static constexpr uint32_t kMagic   = 0x514D4332u;  // "QMC2"
    static constexpr uint16_t kVersion = 7;   // v6 blobs migrate in load()
};
