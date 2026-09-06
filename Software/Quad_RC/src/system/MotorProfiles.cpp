#include "MotorProfiles.h"
#include <string.h>

// =============================================================================
//  rc-wheelchair
//  Roboclaw 2x45A + buffered quadrature encoder + home switch,
//  driving a 12 V wheelchair gearmotor.
//
//  Bench-verified on the test fixture (Sept 2026). The velocity PID and QPPS
//  come from a Motion Studio autotune of that motor; a different motor needs
//  its own autotune even if everything else matches.
//
//  Derived numbers: 1600 x 21.5 = 34400 counts/output rev = 95.56 counts/deg.
//  8600 QPPS free-run = ~90 deg/s, hence the 85 deg/s clamp. Homing at
//  10 deg/s needs ~19 s for a 180 deg axis, hence the 60 s timeout.
// =============================================================================
static const MotorProfile kProfiles[] = {
{
    .name    = "rc-wheelchair",
    .summary = "Roboclaw + quadrature encoder + home switch, 12V wheelchair gearmotor",
    .settings = {
        .motorType   = (uint8_t)MotorType::ROBOCLAW,
        .encoderType = (uint8_t)EncoderType::QUADRATURE,
        .endstopType = (uint8_t)EndstopType::LIMIT_SWITCH,
        .homeOnStart = 0,                  // armed deliberately, after bring-up
        .homeDir     = (uint8_t)HomeDir::CCW,
        .invert      = 0,
        .jogMode     = (uint8_t)JogMode::VELOCITY,
        .idleHold    = 0,                  // coast

        .homeSpeedDps         = 10.0f,
        .homeTimeoutS         = 60.0f,
        .homeDistanceLimitDeg = 400.0f,
        .homeOffsetDeg        = 10.0f,

        .countsPerRev = 1600,              // 400 PPR x 4 edges
        .gearRatio    = 21.5f,

        .velKp = 2.087f, .velKi = 0.269f, .velKd = 0.0f,
        .velMaxQpps = 8600,

        .posKp = 3.0f, .posKi = 0.0f, .posKd = 0.0f,

        .travelMinDeg = 0.0f, .travelMaxDeg = 180.0f,
        .traverseVelDps = 10.0f,

        .accelDps2 = 150.0f,
        .maxVelDps = 85.0f,
    },
},

// =============================================================================
//  bts-wiper
//  BTS7960 half-bridge pair + AS5600 magnetic encoder + home switch,
//  driving a 12 V windshield wiper gearmotor.
//
//  Bench-tuned on the test fixture (Sept 2026). Both original assumptions
//  held: the AS5600 magnet is on the OUTPUT shaft, so 4096 counts is one
//  output revolution and gearRatio is 1.0. If a build instead puts the magnet
//  on the motor shaft ahead of the gearbox, set gearRatio to the real
//  reduction - typically 60-90:1 for a wiper.
//
//  velKp/Ki/Kd are PICO gains here (deg/s error -> duty percent), NOT
//  Roboclaw gains; the two are not interchangeable between backends.
//  velMaxQpps is unused by the BTS backend and left at a nominal value.
//
//  invert and encInvert are WIRING-specific, not motor-specific: they record
//  how this fixture's motor leads and magnet happen to be oriented. Re-verify
//  them per build with an open-loop duty jog (guide step 6) - a different
//  wiper motor may need neither, or only one.
// =============================================================================
{
    .name    = "bts-wiper",
    .summary = "BTS7960 + AS5600 encoder + home switch, 12V wiper motor (bench-tuned)",
    .settings = {
        .motorType   = (uint8_t)MotorType::BTS7960,
        .encoderType = (uint8_t)EncoderType::AS5600,
        .endstopType = (uint8_t)EndstopType::LIMIT_SWITCH,
        .homeOnStart = 0,
        .homeDir     = (uint8_t)HomeDir::CCW,
        .invert      = 1,                  // wiring-specific, see note above
        .jogMode     = (uint8_t)JogMode::VELOCITY,
        .idleHold    = 0,                  // note: coast brakes on BTS wiring
        .encInvert   = 1,                  // wiring-specific, see note above

        .homeSpeedDps         = 10.0f,
        .homeTimeoutS         = 60.0f,
        .homeDistanceLimitDeg = 400.0f,
        .homeOffsetDeg        = 10.0f,

        .countsPerRev = 4096,              // AS5600 is 12-bit, one turn
        .gearRatio    = 1.0f,              // magnet on the output shaft

        .velKp = 1.10f, .velKi = 0.10f, .velKd = 0.0f,   // Pico gains, duty %
        .velMaxQpps = 4096,                // unused on this backend

        .posKp = 3.0f, .posKi = 0.50f, .posKd = 0.0f,

        .travelMinDeg = 0.0f, .travelMaxDeg = 180.0f,
        .traverseVelDps = 180.0f,

        .accelDps2 = 200.0f,
        .maxVelDps = 360.0f,
    },
},
};

uint8_t motorProfiles_count() {
    return (uint8_t)(sizeof(kProfiles) / sizeof(kProfiles[0]));
}

const MotorProfile* motorProfiles_at(uint8_t index) {
    return (index < motorProfiles_count()) ? &kProfiles[index] : nullptr;
}

const MotorProfile* motorProfiles_find(const char* name) {
    for (const MotorProfile& p : kProfiles) {
        if (strcasecmp(p.name, name) == 0) return &p;
    }
    return nullptr;
}
