#include "Settings.h"
#include <EEPROM.h>

NvmSettings Settings::s;

void Settings::begin() {
    EEPROM.begin(NVM_SIZE);
    if (!load()) {
        defaults();
        Serial.println("[NVM] No valid Quad-RC settings found — factory defaults applied");
        Serial.println("[NVM] Type 'save' to persist, 'rcpid' to configure RoboClaw PID");
    }
}

bool Settings::load() {
    NvmSettings tmp;
    EEPROM.get(NVM_ADDR, tmp);
    if (tmp.magic != NVM_MAGIC || tmp.version != NVM_VERSION) return false;
    s = tmp;
    return true;
}

void Settings::save() {
    s.magic   = NVM_MAGIC;
    s.version = NVM_VERSION;
    EEPROM.put(NVM_ADDR, s);
    EEPROM.commit();
}

void Settings::defaults() {
    s.magic   = NVM_MAGIC;
    s.version = NVM_VERSION;
    s.nodeId  = NODE_ID;
    s.rcAddr  = ROBOCLAW_ADDR;
    s._pad    = 0;

    for (uint8_t m = 0; m < NUM_MOTORS; m++) {
        NvmSettings::MotorSettings& ms = s.motor[m];
        ms.uiType      = UI_VELOCITY;
        ms.posPathMode = 1;          // POS_PATH_CONSTRAINED
        ms._mpad[0]    = 0;
        ms._mpad[1]    = 0;

        // Encoder calibration — 500 CPR quadrature × 4 edges = 2000 counts/rev.
        // MUST be configured for your actual encoder via "cpr <m> <n>" command.
        ms.countsPerRev = 2000;
        ms.gearRatio    = 1.0f;

        // Homing — defaults safe for initial testing; tune per mechanism.
        ms.homingSpeedQPPS     = 500;     // slow creep toward endstop
        ms.homingBackoffCounts = 200;     // back off 200 counts after endstop triggers

        // RoboClaw velocity PID starting values.
        // IMPORTANT: These must be tuned for your motor using Motion Studio
        // or the "rcpid" console command before the motor will run stably.
        ms.rcVelKp      = 1.0f;
        ms.rcVelKi      = 0.5f;
        ms.rcVelKd      = 0.25f;
        ms.rcVelMaxQPPS = 5000;   // adjust to your motor's actual free-run QPPS

        // Position outer-loop PID (RP2040 side).
        ms.posKp       = 3.0f;
        ms.posKi       = 0.0f;
        ms.posKd       = 0.0f;
        ms.traverseVel = 90.0f;
        ms.posMin      = 0.0f;
        ms.posMax      = 355.0f;
    }
}
