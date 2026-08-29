#pragma once
// =============================================================================
//  Settings.h — Non-volatile storage for Quad-RC (RoboClaw variant)
//
//  Key differences from Wiper_Servo_Motor variant:
//    - MotorSettings replaces BTS7960 PWM gains with RoboClaw velocity PID
//      (pushed to RoboClaw on boot via setVelocityPID()).
//    - Quadrature encoder calibration: countsPerRev and gearRatio replace
//      the AS5600 zeroOffset.
//    - Homing parameters: homingSpeedQPPS and homingBackoffCounts.
//    - Position outer-loop PID (posKp/Ki/Kd) remain on the RP2040, same as
//      the original variant — the RP2040 sends velocity commands to RoboClaw.
//
//  NVM_MAGIC and NVM_VERSION are different from the Wiper_Servo_Motor variant
//  so stale flash from the other firmware is always rejected.
// =============================================================================
#include <Arduino.h>
#include "Config.h"

static constexpr uint32_t NVM_MAGIC   = 0x52435144u;  // "RCQD" — distinct from WPID
static constexpr uint8_t  NVM_VERSION = 1;
static constexpr int      NVM_ADDR    = 0;
static constexpr int      NVM_SIZE    = 256;

// Motor UI type — how the rotary encoder behaves in MANUAL mode.
enum UiMotorType : uint8_t {
    UI_DUTY_PERCENT = 0,   // encoder changes raw duty directly (open-loop, no encoder needed)
    UI_VELOCITY     = 1,   // encoder changes velocity setpoint (QPPS)
    UI_POSITION     = 2,   // encoder changes position setpoint (degrees on output shaft)
};

struct NvmSettings {
    uint32_t magic;
    uint8_t  version;
    uint8_t  nodeId;       // RS485 AnimCom station ID (0x01–0xFE)
    uint8_t  rcAddr;       // RoboClaw Packet Serial address (default 0x80)
    uint8_t  _pad;

    struct MotorSettings {
        uint8_t  uiType;           // UiMotorType — encoder mode in MANUAL
        uint8_t  posPathMode;      // 0=shortest arc, 1=constrained travel
        uint8_t  _mpad[2];

        // Quadrature encoder calibration
        int32_t  countsPerRev;     // encoder counts per motor output shaft revolution
                                   // = (line count × 4) × gear ratio if encoder is on motor
                                   // For raw motor shaft: (line count × 4)
        float    gearRatio;        // motor-to-output-shaft reduction (e.g. 20.0 for 20:1 gearbox)
                                   // Used to convert output-shaft degrees to encoder counts.
                                   // countsPerOutputRev = countsPerRev × gearRatio

        // Homing sequence parameters
        int32_t  homingSpeedQPPS;  // slow creep speed toward endstop (positive = toward End-A)
        int32_t  homingBackoffCounts;  // encoder counts to retreat from endstop before zeroing

        // RoboClaw velocity PID — pushed to RoboClaw EEPROM on boot.
        // Tune these via Motion Studio then copy the values here, OR use
        // the "rcpid <m> kp ki kd qpps" console command and save.
        float    rcVelKp;
        float    rcVelKi;
        float    rcVelKd;
        uint32_t rcVelMaxQPPS;     // motor free-run speed (QPPS) — scales RoboClaw PID output

        // RP2040 position outer-loop PID
        // Output of this loop is a velocity setpoint (deg/s) fed to RoboClaw.
        float    posKp, posKi, posKd;
        float    traverseVel;      // default traverse speed for position commands (deg/s)
        float    posMin, posMax;   // constrained travel limits on output shaft (deg)
    } motor[NUM_MOTORS];
};

class Settings {
public:
    static NvmSettings s;   // working copy in RAM; persist with save()

    static void begin();    // load from flash or apply defaults
    static bool load();     // returns true if flash data was valid
    static void save();     // write s to flash
    static void defaults(); // reset s to factory defaults (RAM only)
};
