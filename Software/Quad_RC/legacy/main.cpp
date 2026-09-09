/*
  Quad-RC Motor Controller — RoboClaw Variant
  ============================================
  Closed-loop motor controller for two brushed DC motors driven by a
  RoboClaw 2x30A via Packet Serial (UART1).  Quadrature encoders feed
  directly into the RoboClaw; the RP2040 reads position and velocity
  back via serial and runs the position outer-loop PID.

  Hardware (board rev V2 — see Config.h, this pinout will NOT work on V1):
    RoboClaw 2x30A : UART1 TX=GPIO8, RX=GPIO9 (115200 baud Packet Serial,
                     native hardware UART1 pins). Both directions are native
                     3.3V logic on the RoboClaw's serial port — no level
                     shifting needed.
    Quadrature enc : Wired to RoboClaw ENC1A/B, ENC2A/B (not RP2040)
    Endstops       : GPIO10 (M0), GPIO11 (M1) — RP2040 AND RoboClaw S3/S4
                     (hardware stop). One switch per motor; the V1 far-end
                     (End-B) switch has been removed.
    RoboClaw Enable: GPIO28, MCU-driven output, 3.3V logic (new on V2).
                     HIGH = motion enabled, LOW = motion disabled. Driven
                     HIGH only while there should actually be motion: in
                     STATE_MANUAL with a motor selected AND actively being
                     jogged (g_manualEdit), or AnimCom RUN_AUTO/MANUAL. LOW
                     otherwise — including the manual menu with nothing
                     selected/running, STATE_DISABLED, STATE_CONFIG, and
                     AnimCom STOP.
    AnimCom RS485  : UART0 TX=GPIO16, RX=GPIO17, DE=GPIO15
    RS485 J1+J2    : Two physical connectors in parallel on same A/B bus
    Local UI       : Encoder CLK=GPIO12, DT=GPIO13, SW=GPIO14
                     SPI TFT SCK=GPIO18, MOSI=GPIO19, DC=GPIO20, CS=GPIO21, RST=GPIO22
    RC Servos      : S0=GPIO26, S1=GPIO27 (50 Hz)
    Status LED     : on-module LED (LED_BUILTIN)

  Control modes (per motor):
    MANUAL   — raw duty sent to RoboClaw (bypasses RoboClaw velocity PID)
    VELOCITY — velocity setpoint in QPPS sent to RoboClaw (RoboClaw PID drives motor)
    POSITION — RP2040 position outer-loop PID → velocity setpoint → RoboClaw

  Homing sequence (triggered by "home <m>" console command):
    1. Motor creeps toward End-A at homingSpeedQPPS.
    2. RoboClaw stops motor immediately via S3/S4 hardware input.
    3. RP2040 detects End-A via GPIO, clears velocity command.
    4. Motor backs off by homingBackoffCounts encoder counts.
    5. Encoder reset to zero — motor is now calibrated.

  Core assignment:
    Core 0 — 200 Hz control loop, AnimCom poll, console input, homing state machine
    Core 1 — Display refresh (5 Hz), serial status print (2 Hz)

  Console commands  (m = motor index: 0 or 1):
    v  <m> <deg/s>       Velocity mode — target speed
    va <m> <deg/s2>      Velocity ramp acceleration
    p  <m> <deg> [vel]   Position mode — move to output-shaft angle
    pv <m> <deg/s>       Position traverse velocity
    pmode <m> <0|1>      Path: 0=shortest arc, 1=constrained
    plim <m> <lo> <hi>   Constrained travel limits (deg)
    raw <m> <duty>       Manual mode — signed duty -32767..+32767
    stop [m]             Coast motor (or all motors)
    home <m>             Home motor m to End-A endstop, then zero encoder
    gains [m]            Print position PID gains
    pkp/pki/pkd <m> <v>  Position PID gains
    rcpid <m> kp ki kd   Push velocity PID to RoboClaw (also type 'save' to persist)
    cpr <m> <n>          Set encoder counts per motor shaft revolution
    gear <m> <ratio>     Set gear ratio (motor shaft : output shaft)
    zero <m>             Reset encoder to zero (without homing, RAM only)
    servo <s> <0-180>    RC servo angle
    servor <s> <deg/s>   RC servo ramp rate
    freeze               Dump DataLogger CSV to console
    resume               Resume DataLogger recording
    save                 Persist all settings to flash
    load                 Reload from flash
    defaults             Factory defaults (RAM only)
    stream on/off        Enable/disable 2 Hz status print
    config               Print all configuration
    nodeid [id]          Get/set RS485 station ID
    bootload             Reboot to BOOTSEL (UF2) flash mode
*/

#include <Arduino.h>
#include <Servo.h>
#include "Config.h"
#include "RoboClawDriver.h"
#include "EndstopMonitor.h"
#include "LocalUI.h"
#include "PIDController.h"
#include "DataLogger.h"
#include "Settings.h"
#include "Display.h"
#include "AnimComSlave.h"
#include "StationAnim.h"

// ---------------------------------------------------------------------------
// RoboClaw driver instance
// ---------------------------------------------------------------------------
static RoboClawDriver g_rc;

// ---------------------------------------------------------------------------
// AnimCom RS485 slave
// ---------------------------------------------------------------------------
static AnimComSlave g_animcom;

static volatile uint8_t  g_animState         = ANIMCOM_STATE_STOP;
static volatile uint8_t  g_animPattern        = 0;
static volatile uint8_t  g_animShowIntensity  = 100;

static constexpr uint32_t MANUAL_CMD_TIMEOUT_MS = 400;
static volatile uint32_t  g_lastManualCmdMs[NUM_MOTORS] = {0, 0};

// ---------------------------------------------------------------------------
// Unit conversion helpers — encoder counts ↔ output shaft degrees / deg/s
// ---------------------------------------------------------------------------

// Output shaft encoder resolution: countsPerRev × gearRatio counts per 360°.
static inline float countsPerOutputDeg(uint8_t m) {
    return (Settings::s.motor[m].countsPerRev * Settings::s.motor[m].gearRatio) / 360.0f;
}

static inline float countsToDeg(uint8_t m, int32_t counts) {
    float cpd = countsPerOutputDeg(m);
    return (cpd > 0.0f) ? (float)counts / cpd : 0.0f;
}

static inline int32_t degToCounts(uint8_t m, float deg) {
    return (int32_t)(deg * countsPerOutputDeg(m));
}

static inline int32_t dpsToQPPS(uint8_t m, float dps) {
    return (int32_t)(dps * countsPerOutputDeg(m));
}

static inline float qppsToDps(uint8_t m, int32_t qpps) {
    float cpd = countsPerOutputDeg(m);
    return (cpd > 0.0f) ? (float)qpps / cpd : 0.0f;
}

// ---------------------------------------------------------------------------
// UI state machine
// ---------------------------------------------------------------------------
static volatile bool     g_inMenu   = false;
static volatile uint8_t  g_menuSel  = STATE_ANIMCOM;
static volatile AppState g_appState = STATE_ANIMCOM;

enum CfgItem : uint8_t {
    CFG_NODE_ID    = 0,
    CFG_M0_TYPE    = 1,
    CFG_M0_TRAVVEL = 2,
    CFG_M0_MAXQPPS = 3,
    CFG_M1_TYPE    = 4,
    CFG_M1_TRAVVEL = 5,
    CFG_M1_MAXQPPS = 6,
    CFG_SAVE       = 7,
    CFG_EXIT       = 8,
};
static volatile uint8_t g_cfgSel  = 0;
static volatile bool    g_cfgEdit = false;

static constexpr uint8_t MANUAL_NUM_ITEMS = 5;
static constexpr uint8_t MANUAL_EXIT_IDX  = 4;
static volatile uint8_t  g_manualSel  = 0;
static volatile bool     g_manualEdit = false;

// ---------------------------------------------------------------------------
// RC servos
// ---------------------------------------------------------------------------
static Servo  g_servo[NUM_SERVOS];
static volatile float g_servoTarget  [NUM_SERVOS] = {90.0f, 90.0f};
static volatile float g_servoActual  [NUM_SERVOS] = {90.0f, 90.0f};
static volatile float g_servoRampRate[NUM_SERVOS] = {90.0f, 90.0f};

// ---------------------------------------------------------------------------
// Per-motor control state
// ---------------------------------------------------------------------------
enum ControlMode : uint8_t { MANUAL = 0, VELOCITY = 1, POSITION = 2 };
enum PosPathMode : uint8_t { POS_PATH_SHORTEST = 0, POS_PATH_CONSTRAINED = 1 };

static volatile ControlMode g_mode        [NUM_MOTORS] = {MANUAL,               MANUAL};
static volatile float       g_targetVel   [NUM_MOTORS] = {0.0f,                 0.0f};
static volatile float       g_commandedVel[NUM_MOTORS] = {0.0f,                 0.0f};
static volatile float       g_velAccel    [NUM_MOTORS] = {200.0f,               200.0f};
static volatile float       g_targetPos   [NUM_MOTORS] = {0.0f,                 0.0f};
static volatile float       g_commandedPos[NUM_MOTORS] = {0.0f,                 0.0f};
static volatile float       g_traverseVel [NUM_MOTORS] = {90.0f,                90.0f};
static volatile PosPathMode g_posPathMode [NUM_MOTORS] = {POS_PATH_CONSTRAINED, POS_PATH_CONSTRAINED};
static volatile float       g_posMin      [NUM_MOTORS] = {0.0f,                 0.0f};
static volatile float       g_posMax      [NUM_MOTORS] = {355.0f,               355.0f};
static volatile float       g_measVel     [NUM_MOTORS] = {0.0f,                 0.0f};
static volatile float       g_measPosAbs  [NUM_MOTORS] = {0.0f,                 0.0f};
static volatile int32_t     g_encCounts   [NUM_MOTORS] = {0,                    0};
static volatile int32_t     g_lastQPPS    [NUM_MOTORS] = {0,                    0};  // last velocity cmd to RoboClaw
static volatile float       g_posError    [NUM_MOTORS] = {0.0f,                 0.0f};
static volatile bool        g_rcFault     [NUM_MOTORS] = {false,                false};
static volatile bool        g_streamEnabled = true;

// ---------------------------------------------------------------------------
// Diagnostics page cache — RoboClaw status/battery are polled from core 0
// (the only core allowed to talk to g_rc over UART1) and cached here for
// core 1's display to read. Endstop GPIOs and AnimCom counters are read
// live/direct since those aren't UART-serialized.
// ---------------------------------------------------------------------------
static volatile uint16_t g_rcStatusReg   = 0;
static volatile bool     g_rcStatusValid = false;
static volatile uint16_t g_rcBattMv      = 0;
static volatile bool     g_rcBattValid   = false;

// ---------------------------------------------------------------------------
// Homing state machine
// ---------------------------------------------------------------------------
enum HomingState : uint8_t {
    HOMING_IDLE       = 0,
    HOMING_SEARCHING,      // creeping toward End-A at homingSpeedQPPS
    HOMING_BACKING_OFF,    // endstop triggered; backing off by homingBackoffCounts
    HOMING_ZEROING,        // reached backoff; resetting encoder
    HOMING_COMPLETE,
    HOMING_FAILED,
};

static volatile HomingState g_homingState[NUM_MOTORS] = {HOMING_IDLE, HOMING_IDLE};
static int32_t g_homingStartCount[NUM_MOTORS] = {0, 0};   // encoder count when backing off began

// ---------------------------------------------------------------------------
// Position PID — RP2040 outer loop; RoboClaw handles velocity inner loop.
// Output = velocity setpoint in deg/s, converted to QPPS before sending.
// ---------------------------------------------------------------------------
static constexpr float POS_VEL_LIMIT = 360.0f;

static PIDController g_posPid[NUM_MOTORS] = {
    PIDController(3.0f, 0.0f, 0.0f, -POS_VEL_LIMIT, POS_VEL_LIMIT),
    PIDController(3.0f, 0.0f, 0.0f, -POS_VEL_LIMIT, POS_VEL_LIMIT)
};

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
static void rcCoastAll() {
    g_rc.coastBoth();
    for (uint8_t m = 0; m < NUM_MOTORS; m++) {
        g_mode[m] = MANUAL;
        g_posPid[m].reset();
        g_lastQPPS[m] = 0;
    }
}

static void coastAll() {
    rcCoastAll();
    g_animState = ANIMCOM_STATE_STOP;
}

// ---------------------------------------------------------------------------
// Apply NVM settings to runtime state and push PID constants to RoboClaw.
// ---------------------------------------------------------------------------
static void applySettings() {
    g_animcom.setNodeId(Settings::s.nodeId);

    for (uint8_t m = 0; m < NUM_MOTORS; m++) {
        const NvmSettings::MotorSettings& ms = Settings::s.motor[m];
        g_posPid[m].kp   = ms.posKp;
        g_posPid[m].ki   = ms.posKi;
        g_posPid[m].kd   = ms.posKd;
        g_traverseVel[m] = ms.traverseVel;
        g_posPathMode[m] = (PosPathMode)ms.posPathMode;
        g_posMin[m]      = ms.posMin;
        g_posMax[m]      = ms.posMax;
        g_velAccel[m]    = 200.0f;   // not stored separately; keep at default

        // Push velocity PID to RoboClaw — non-fatal if RoboClaw not yet ready.
        g_rc.setVelocityPID(m, ms.rcVelKp, ms.rcVelKi, ms.rcVelKd, ms.rcVelMaxQPPS);
    }
}

static void captureSettings() {
    for (uint8_t m = 0; m < NUM_MOTORS; m++) {
        NvmSettings::MotorSettings& ms = Settings::s.motor[m];
        ms.posKp       = g_posPid[m].kp;
        ms.posKi       = g_posPid[m].ki;
        ms.posKd       = g_posPid[m].kd;
        ms.traverseVel = g_traverseVel[m];
        ms.posPathMode = (uint8_t)g_posPathMode[m];
        ms.posMin      = g_posMin[m];
        ms.posMax      = g_posMax[m];
    }
}

// ---------------------------------------------------------------------------
// AnimCom pattern application (identical role to Wiper_Servo_Motor variant)
// ---------------------------------------------------------------------------
static void applyAnimRunPattern(uint32_t nowMs)
{
    if (g_inMenu || g_appState != STATE_ANIMCOM) return;
    if (g_animState != ANIMCOM_STATE_RUN_AUTO) return;

    if (stationAnim_hasHandler(Settings::s.nodeId)) {
        float   posMin[NUM_MOTORS], posMax[NUM_MOTORS];
        uint8_t outMode[NUM_MOTORS];
        float   outTargetPos[NUM_MOTORS], outTargetVel[NUM_MOTORS];
        float   outServoTarget[NUM_SERVOS];

        for (uint8_t m = 0; m < NUM_MOTORS; m++) {
            posMin[m]       = Settings::s.motor[m].posMin;
            posMax[m]       = Settings::s.motor[m].posMax;
            outMode[m]      = (uint8_t)g_mode[m];
            outTargetPos[m] = g_targetPos[m];
            outTargetVel[m] = (g_mode[m] == POSITION) ? g_traverseVel[m]
                            : (g_mode[m] == MANUAL)    ? 0.0f
                            :                            g_targetVel[m];
        }
        for (uint8_t s = 0; s < NUM_SERVOS; s++) outServoTarget[s] = g_servoTarget[s];

        stationAnim_update(Settings::s.nodeId, nowMs, g_animShowIntensity,
                           posMin, posMax,
                           outMode, outTargetPos, outTargetVel, outServoTarget);

        for (uint8_t m = 0; m < NUM_MOTORS; m++) {
            g_mode[m]      = (ControlMode)outMode[m];
            g_targetPos[m] = outTargetPos[m];
            if ((ControlMode)outMode[m] == POSITION) {
                if (outTargetVel[m] > 0.0f) g_traverseVel[m] = outTargetVel[m];
            } else if ((ControlMode)outMode[m] == MANUAL) {
                int32_t qpps = dpsToQPPS(m, constrain(outTargetVel[m], -POS_VEL_LIMIT, POS_VEL_LIMIT));
                g_rc.setVelocity(m, qpps);
                g_lastQPPS[m] = qpps;
            } else {
                g_targetVel[m] = outTargetVel[m];
            }
        }
        for (uint8_t s = 0; s < NUM_SERVOS; s++) g_servoTarget[s] = outServoTarget[s];
        return;
    }

    // Generic sine-wave patterns for units without a dedicated handler.
    if (g_animShowIntensity == 0) return;
    const float intensityFactor = (float)g_animShowIntensity / 100.0f;
    const float theta = ((float)nowMs * intensityFactor) * (2.0f * PI / 6000.0f);
    const float sin0 = sinf(theta);
    const float sin1 = sinf(theta + (PI * 0.5f));

    switch (g_animPattern) {
    case 2:
        g_mode[0] = POSITION; g_mode[1] = POSITION;
        g_targetPos[0] = 90.0f + 70.0f * sin0;
        g_targetPos[1] = 180.0f + 120.0f * sin1;
        g_servoTarget[0] = constrain(90.0f + 45.0f * sin1, 0.0f, 180.0f);
        g_servoTarget[1] = constrain(90.0f - 45.0f * sin0, 0.0f, 180.0f);
        break;
    default:
        g_mode[0] = VELOCITY; g_mode[1] = VELOCITY;
        g_targetVel[0] = 180.0f * sin0;
        g_targetVel[1] = 120.0f * sin1;
        g_servoTarget[0] = constrain(90.0f + 60.0f * sin0, 0.0f, 180.0f);
        g_servoTarget[1] = constrain(90.0f + 60.0f * sin1, 0.0f, 180.0f);
        break;
    }
}

// ---------------------------------------------------------------------------
// AnimCom callbacks
// ---------------------------------------------------------------------------
static void onAnimControlState(uint8_t state, uint8_t pattern, uint8_t show_intensity)
{
    g_animState         = state;
    g_animPattern       = pattern;
    g_animShowIntensity = show_intensity;

    if (g_appState != STATE_ANIMCOM || g_inMenu) return;

    if (state == ANIMCOM_STATE_STOP) {
        rcCoastAll();
        for (uint8_t s = 0; s < NUM_SERVOS; s++) g_servoTarget[s] = 90.0f;
    }
}

static void onAnimManualSingle(uint8_t ch, uint8_t cmd_type, int32_t value)
{
    if (g_appState != STATE_ANIMCOM || g_inMenu) return;

    if (ch < NUM_MOTORS) {
        g_lastManualCmdMs[ch] = millis();

        switch (cmd_type) {
        case ANIMCOM_CMD_SPEED_PERCENT: {
            int8_t pct = (int8_t)(value & 0xFF);
            if (Settings::s.motor[ch].uiType == UI_DUTY_PERCENT) {
                int16_t duty = (int16_t)((float)pct * (32767.0f / 100.0f));
                g_mode[ch] = MANUAL;
                g_rc.setDuty(ch, duty);
                g_lastQPPS[ch] = 0;
            } else {
                float dps = (float)pct * 3.6f;
                g_targetVel[ch] = dps;
                if (g_mode[ch] != VELOCITY) g_posPid[ch].reset();
                g_mode[ch] = VELOCITY;
            }
            break;
        }
        case ANIMCOM_CMD_SPEED_DEG_PER_SEC: {
            float dps = (float)(int16_t)(value & 0xFFFF);
            g_targetVel[ch] = dps;
            if (g_mode[ch] != VELOCITY) g_posPid[ch].reset();
            g_mode[ch] = VELOCITY;
            break;
        }
        case ANIMCOM_CMD_POSITION_DEG: {
            float deg = (float)(int16_t)(value & 0xFFFF);
            g_targetPos[ch] = deg;
            if (g_mode[ch] != POSITION) {
                g_posPid[ch].reset();
                g_commandedPos[ch] = g_measPosAbs[ch];
            }
            g_mode[ch] = POSITION;
            break;
        }
        default:
            break;
        }

    } else if (ch < NUM_MOTORS + NUM_SERVOS) {
        uint8_t si = ch - NUM_MOTORS;
        if (cmd_type == ANIMCOM_CMD_SPEED_PERCENT) {
            int8_t pct = (int8_t)(value & 0xFF);
            g_servoTarget[si] = constrain(90.0f + (float)pct * 0.9f, 0.0f, 180.0f);
        } else if (cmd_type == ANIMCOM_CMD_POSITION_DEG) {
            g_servoTarget[si] = constrain((float)(int16_t)(value & 0xFFFF), 0.0f, 180.0f);
        }
    }
}

static void onAnimTriggerEffect(uint8_t effect_type, uint8_t effect_id, uint16_t effect_param)
{
    if (effect_type == ANIMCOM_EFFECT_AUDIO_PLAY) {
        Serial.printf("[AnimCom] AUDIO_PLAY track=%d param=%d\n", effect_id, effect_param);
    }
}

static void onAnimWatchdog()
{
    if (g_appState != STATE_ANIMCOM || g_inMenu) return;
    rcCoastAll();
    for (uint8_t s = 0; s < NUM_SERVOS; s++) g_servoTarget[s] = 90.0f;

    if (stationAnim_hasHandler(Settings::s.nodeId)) {
        g_animState         = ANIMCOM_STATE_RUN_AUTO;
        g_animPattern       = 0;
        g_animShowIntensity = stationAnim_defaultShowIntensity(Settings::s.nodeId);
    } else {
        g_animState         = ANIMCOM_STATE_STOP;
        g_animPattern       = 0;
        g_animShowIntensity = 100;
    }
}

// ---------------------------------------------------------------------------
// Core 1 — display (5 Hz) + serial status (2 Hz)
// ---------------------------------------------------------------------------
void setup1() {}

void loop1() {
    static uint32_t lastSerialMs = 0;
    static uint32_t lastDispMs   = 0;
    uint32_t now = millis();

    if (g_streamEnabled && now - lastSerialMs >= 500) {
        lastSerialMs = now;
        for (uint8_t m = 0; m < NUM_MOTORS; m++) {
            ControlMode mode   = g_mode[m];
            float       vel    = g_measVel[m];
            float       absPos = g_measPosAbs[m];
            float       tgtVel = g_targetVel[m];
            float       cmdVel = g_commandedVel[m];
            float       tgtPos = g_targetPos[m];
            float       posErr = g_posError[m];
            int32_t     qpps   = g_lastQPPS[m];
            HomingState homing = g_homingState[m];

            Serial.print("M"); Serial.print(m);

            if (homing != HOMING_IDLE) {
                const char* hs = (homing == HOMING_SEARCHING)  ? "HOMING:SEARCH" :
                                 (homing == HOMING_BACKING_OFF) ? "HOMING:BACKOFF" :
                                 (homing == HOMING_ZEROING)     ? "HOMING:ZERO" :
                                 (homing == HOMING_COMPLETE)    ? "HOMED" : "HOMING:FAIL";
                Serial.print(" "); Serial.print(hs);
                Serial.print("  Enc:"); Serial.print((long)g_encCounts[m]);
                Serial.print("  Pos:"); Serial.print(absPos, 1); Serial.println("deg");
                continue;
            }

            if (mode == POSITION) {
                Serial.print(" POS");
                Serial.print("  Abs:"); Serial.print(absPos, 1); Serial.print("deg");
                Serial.print("  Tgt:"); Serial.print(tgtPos, 1); Serial.print("deg");
                Serial.print("  Err:"); Serial.print(posErr, 1); Serial.print("deg");
            } else {
                Serial.print(mode == VELOCITY ? " VEL" : " MAN");
                Serial.print("  Pos:"); Serial.print(absPos, 1); Serial.print("deg");
                Serial.print("  Vel:"); Serial.print(vel, 1);    Serial.print("d/s");
                if (mode == VELOCITY) {
                    Serial.print("  Cmd:"); Serial.print(cmdVel, 1); Serial.print("d/s");
                    Serial.print("  Tgt:"); Serial.print(tgtVel, 1); Serial.print("d/s");
                }
            }
            Serial.print("  QPPS:"); Serial.print(qpps);
            if (g_rcFault[m]) Serial.print("  [RC FAULT]");
            Serial.println();
        }
    }

    if (now - lastDispMs >= 200) {
        lastDispMs = now;

        if (g_inMenu) {
            Display::drawMenu(g_menuSel);
        } else if (g_appState == STATE_CONFIG) {
            ConfigDisplayState cfg;
            cfg.selectedItem = g_cfgSel;
            cfg.editMode     = g_cfgEdit;
            cfg.nodeId       = Settings::s.nodeId;
            for (uint8_t m = 0; m < NUM_MOTORS; m++) {
                cfg.mType[m]    = Settings::s.motor[m].uiType;
                cfg.velLimit[m] = (float)Settings::s.motor[m].rcVelMaxQPPS;
                cfg.travVel[m]  = Settings::s.motor[m].traverseVel;
            }
            Display::drawConfig(cfg);
        } else if (g_appState == STATE_DIAG) {
            DiagDisplayState diag;
            for (uint8_t m = 0; m < NUM_MOTORS; m++) {
                diag.endstopTripped[m] = EndstopMonitor::isTripped(m);
                diag.encCounts[m]      = g_encCounts[m];
                diag.measPosAbs[m]     = g_measPosAbs[m];
                diag.measVel[m]        = g_measVel[m];
                diag.rcFault[m]        = g_rcFault[m];
            }
            diag.rcStatusReg   = g_rcStatusReg;
            diag.rcStatusValid = g_rcStatusValid;
            diag.rcErrorCount  = g_rc.errorCount();
            diag.rcBattMv      = g_rcBattMv;
            diag.rcBattValid   = g_rcBattValid;
            diag.animLinked    = g_animcom.isLinked();
            diag.animNodeId    = g_animcom.getNodeId();
            diag.animRxFrames  = g_animcom.getRxFrames();
            diag.animCrcErrors = g_animcom.getCrcErrors();
            diag.animGapCount  = g_animcom.getGapCount();
            Display::drawDiag(diag);
        } else {
            DisplayState ds;
            for (uint8_t si = 0; si < NUM_SERVOS; si++) {
                ds.servoActual[si] = (int)roundf(g_servoActual[si]);
                ds.servoTarget[si] = (int)roundf(g_servoTarget[si]);
            }
            for (uint8_t m = 0; m < NUM_MOTORS; m++) {
                ds.mode[m]           = (uint8_t)g_mode[m];
                ds.encoderOffline[m] = g_rcFault[m];
                ds.measVel[m]        = g_measVel[m];
                ds.measPosAbs[m]     = g_measPosAbs[m];
                ds.targetVel[m]      = g_targetVel[m];
                ds.commandedVel[m]   = g_commandedVel[m];
                ds.targetPos[m]      = g_targetPos[m];
                ds.posError[m]       = g_posError[m];
                // Scale QPPS to ±4999 for the duty display field.
                uint32_t maxQ = Settings::s.motor[m].rcVelMaxQPPS;
                ds.duty[m] = (maxQ > 0)
                    ? (int16_t)constrain((int32_t)g_lastQPPS[m] * 4999 / (int32_t)maxQ, -4999L, 4999L)
                    : 0;
            }
            ds.animState         = g_animState;
            ds.animPattern       = g_animPattern;
            ds.animShowIntensity = g_animShowIntensity;
            ds.manualSel         = (g_appState == STATE_DISABLED) ? 4 : g_manualSel;
            ds.manualEdit        = (g_appState == STATE_DISABLED) ? false : g_manualEdit;
            Display::update(g_appState, ds);
        }
    }

    delay(20);
}

// ---------------------------------------------------------------------------
// Core 0 — setup
// ---------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    for (uint8_t i = 0; i < 20 && !Serial; i++) delay(50);

    pinMode(STATUS_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, LOW);

    // RoboClaw enable line — MCU-driven output, 3.3V logic, HIGH = motion enabled.
    // Start disabled (LOW) until controlLoop() establishes the real app state.
    pinMode(ROBOCLAW_ESTOP_PIN, OUTPUT);
    digitalWrite(ROBOCLAW_ESTOP_PIN, LOW);

    // Load settings early so RoboClaw address is initialized from NVM.
    Settings::begin();   // loads NVM or applies defaults

    // RoboClaw via UART1 (Serial2 on arduino-pico).
    g_rc.begin(Serial2, ROBOCLAW_BAUD, Settings::s.rcAddr);

    EndstopMonitor::begin();
    LocalUI::begin();

    const uint8_t servoPins[NUM_SERVOS] = { SERVO_0_PIN, SERVO_1_PIN };
    for (uint8_t i = 0; i < NUM_SERVOS; i++) g_servo[i].attach(servoPins[i]);

    Display::begin();
    DataLogger::begin();
    applySettings();     // push PID to RoboClaw, apply runtime state

    // Read initial encoder positions from RoboClaw.
    for (uint8_t m = 0; m < NUM_MOTORS; m++) {
        int32_t cnt = 0;
        if (g_rc.readEncoder(m, cnt)) {
            g_encCounts[m]   = cnt;
            g_measPosAbs[m]  = countsToDeg(m, cnt);
            g_commandedPos[m]= g_measPosAbs[m];
        }
    }

    if (stationAnim_hasHandler(Settings::s.nodeId)) {
        g_animState         = ANIMCOM_STATE_RUN_AUTO;
        g_animPattern       = 0;
        g_animShowIntensity = stationAnim_defaultShowIntensity(Settings::s.nodeId);
    }

    AnimComCallbacks acCb = {};
    acCb.onControlState  = onAnimControlState;
    acCb.onManualSingle  = onAnimManualSingle;
    acCb.onTriggerEffect = onAnimTriggerEffect;
    acCb.onWatchdog      = onAnimWatchdog;
    g_animcom.begin(acCb);
    g_animcom.setNodeId(Settings::s.nodeId);
    for (uint8_t m = 0; m < NUM_MOTORS; m++) g_lastManualCmdMs[m] = 0;

    Serial.println("[INFO] Quad-RC controller ready (RoboClaw 2x30A)");
    Serial.println("[INFO] Type 'help' for commands, 'help setup' for first-time tuning");
    Serial.println("[WARN] Run 'home 0' and 'home 1' before entering closed-loop modes");
}

// ---------------------------------------------------------------------------
// Homing state machine — called each control loop tick.
// ---------------------------------------------------------------------------
static void updateHoming(uint8_t m, float dt)
{
    (void)dt;
    switch (g_homingState[m]) {

    case HOMING_SEARCHING:
        // RoboClaw S3/S4 stops the motor in hardware the instant End-A trips.
        // We poll the GPIO here to know when to stop the command and transition.
        if (EndstopMonitor::isTripped(m)) {
            g_rc.coast(m);   // clear any residual velocity command
            g_lastQPPS[m] = 0;
            // Record current encoder count as the backoff start reference.
            int32_t cnt = 0;
            g_rc.readEncoder(m, cnt);
            g_homingStartCount[m] = cnt;
            g_homingState[m] = HOMING_BACKING_OFF;
            Serial.printf("[HOME M%d] Endstop reached — backing off %ld counts\n",
                          m, (long)Settings::s.motor[m].homingBackoffCounts);
        }
        break;

    case HOMING_BACKING_OFF: {
        int32_t cnt = 0;
        if (!g_rc.readEncoder(m, cnt)) break;
        g_encCounts[m] = cnt;
        int32_t travelled = cnt - g_homingStartCount[m];

        if (abs(travelled) >= abs(Settings::s.motor[m].homingBackoffCounts)) {
            g_rc.coast(m);
            g_lastQPPS[m]  = 0;
            g_homingState[m] = HOMING_ZEROING;
        }
        break;
    }

    case HOMING_ZEROING:
        g_rc.resetEncoders();
        g_encCounts[m]    = 0;
        g_measPosAbs[m]   = 0.0f;
        g_commandedPos[m] = 0.0f;
        g_targetPos[m]    = 0.0f;
        g_posPid[m].reset();
        g_mode[m] = MANUAL;
        g_homingState[m] = HOMING_COMPLETE;
        Serial.printf("[HOME M%d] Complete — encoder zero set\n", m);
        break;

    case HOMING_COMPLETE:
    case HOMING_FAILED:
    case HOMING_IDLE:
    default:
        break;
    }
}

static void startHoming(uint8_t m)
{
    if (g_homingState[m] == HOMING_SEARCHING || g_homingState[m] == HOMING_BACKING_OFF) {
        Serial.printf("[HOME M%d] Already in progress\n", m);
        return;
    }
    g_mode[m] = MANUAL;
    g_posPid[m].reset();
    g_homingState[m] = HOMING_SEARCHING;

    int32_t qpps = -(int32_t)Settings::s.motor[m].homingSpeedQPPS;  // negative = toward End-A
    g_rc.setVelocity(m, qpps);
    g_lastQPPS[m] = qpps;

    Serial.printf("[HOME M%d] Searching at %ld QPPS toward End-A\n", m, (long)qpps);
}

// ---------------------------------------------------------------------------
// Control loop — 200 Hz gate
// ---------------------------------------------------------------------------
static void controlLoop(uint32_t now)
{
    static uint32_t lastMs         = 0;
    static uint8_t  prevMode[NUM_MOTORS] = {MANUAL, MANUAL};

    if (now - lastMs < CTRL_LOOP_PERIOD_MS) return;
    float dt = (now - lastMs) * 0.001f;
    lastMs = now;

    applyAnimRunPattern(now);

    // --- RoboClaw enable line (board rev V2, GPIO28, 3.3V, driven by MCU) ---
    // HIGH = motion enabled, LOW = motion disabled. Enabled ONLY while there
    // should actually be motion:
    //   - STATE_MANUAL: only once a motor is selected AND actively being
    //     jogged (g_manualEdit true) — NOT while just scrolling the manual
    //     selection menu with nothing selected/running.
    //   - STATE_ANIMCOM: only in RUN_AUTO or MANUAL sub-state (a live run
    //     command), not STOP.
    // Disabled in every other case (STATE_DISABLED, STATE_CONFIG, manual
    // menu without an active selection, AnimCom STOP).
    bool motionEnabled =
        (g_appState == STATE_MANUAL && g_manualEdit) ||
        (g_appState == STATE_ANIMCOM &&
         (g_animState == ANIMCOM_STATE_RUN_AUTO || g_animState == ANIMCOM_STATE_MANUAL));
    digitalWrite(ROBOCLAW_ESTOP_PIN, motionEnabled ? HIGH : LOW);

    // --- Diagnostics page cache: poll RoboClaw status/battery at 2 Hz ---
    static uint32_t lastRcDiagMs = 0;
    if (now - lastRcDiagMs >= 500) {
        lastRcDiagMs = now;
        bool sv = false;
        uint16_t st = g_rc.readStatus(sv);
        g_rcStatusReg = st; g_rcStatusValid = sv;
        bool bv = false;
        uint16_t mv = g_rc.readMainBatteryMv(bv);
        g_rcBattMv = mv; g_rcBattValid = bv;
    }

    for (uint8_t m = 0; m < NUM_MOTORS; m++) {

        // --- Homing state machine ---
        if (g_homingState[m] != HOMING_IDLE &&
            g_homingState[m] != HOMING_COMPLETE &&
            g_homingState[m] != HOMING_FAILED) {
            updateHoming(m, dt);
            continue;  // skip normal PID while homing
        }

        // --- Read encoder and velocity from RoboClaw ---
        int32_t enc = 0;
        bool encOk = g_rc.readEncoder(m, enc);
        int32_t spd = 0;
        bool spdOk = g_rc.readSpeed(m, spd);

        g_rcFault[m] = !(encOk && spdOk);
        if (g_rcFault[m]) continue;   // skip PID if comms failed

        g_encCounts[m]  = enc;
        g_measPosAbs[m] = countsToDeg(m, enc);
        g_measVel[m]    = qppsToDps(m, spd);

        // --- ANIMCOM MANUAL hold: coast if no channel command recently ---
        if (g_appState == STATE_ANIMCOM &&
            g_animState == ANIMCOM_STATE_MANUAL &&
            g_lastManualCmdMs[m] != 0 &&
            (now - g_lastManualCmdMs[m]) > MANUAL_CMD_TIMEOUT_MS) {
            if (g_mode[m] != MANUAL) {
                g_mode[m] = MANUAL;
                g_posPid[m].reset();
            }
            g_rc.coast(m);
            g_lastQPPS[m] = 0;
            continue;
        }

        // --- DISABLED / DIAG: coast motor ---
        if ((g_appState == STATE_DISABLED || g_appState == STATE_DIAG) && !g_inMenu) {
            if (g_mode[m] != MANUAL) {
                g_mode[m] = MANUAL;
                g_posPid[m].reset();
            }
            g_rc.coast(m);
            g_lastQPPS[m] = 0;
            continue;
        }

        // --- Reset PID on mode transition ---
        uint8_t curMode = g_mode[m];
        if (curMode != prevMode[m]) {
            g_posPid[m].reset();
            if (curMode == VELOCITY)      g_commandedVel[m] = g_measVel[m];
            else if (curMode == POSITION) g_commandedPos[m] = g_measPosAbs[m];
        }
        prevMode[m] = curMode;

        // --- PID update ---
        float logSetpoint = 0.0f;
        float logError    = 0.0f;
        float logPidOut   = 0.0f;
        int32_t qppsCmd   = 0;

        if (curMode == VELOCITY) {
            // Ramp commanded velocity toward target.
            float cmdVel    = g_commandedVel[m];
            float tgtVel    = g_targetVel[m];
            float remaining = tgtVel - cmdVel;
            float step      = g_velAccel[m] * dt;
            if (fabsf(remaining) <= step) cmdVel = tgtVel;
            else cmdVel += (remaining > 0.0f) ? step : -step;
            g_commandedVel[m] = cmdVel;

            // Convert deg/s to QPPS and send to RoboClaw.
            qppsCmd   = dpsToQPPS(m, cmdVel);
            logSetpoint = cmdVel;
            logError    = cmdVel - g_measVel[m];

            g_rc.setVelocity(m, qppsCmd);
            g_lastQPPS[m] = qppsCmd;

        } else if (curMode == POSITION) {
            float curAbs    = g_measPosAbs[m];
            float cmdPos    = g_commandedPos[m];
            float tgtPos    = g_targetPos[m];

            // Apply constrained limits.
            if (g_posPathMode[m] == POS_PATH_CONSTRAINED) {
                tgtPos = constrain(tgtPos, g_posMin[m], g_posMax[m]);
            }

            // Linear ramp toward target.
            float remaining = tgtPos - cmdPos;
            float step = g_traverseVel[m] * dt;
            if (fabsf(remaining) <= step) cmdPos = tgtPos;
            else cmdPos += (remaining > 0.0f) ? step : -step;
            g_commandedPos[m] = cmdPos;

            float posErr  = cmdPos - curAbs;
            g_posError[m] = posErr;

            // Position PID outputs a velocity command in deg/s.
            g_posPid[m].setSetpoint(cmdPos);
            float velCmd = g_posPid[m].update(curAbs, dt);

            // Convert to QPPS and send to RoboClaw velocity mode.
            qppsCmd = dpsToQPPS(m, velCmd);
            g_rc.setVelocity(m, qppsCmd);
            g_lastQPPS[m] = qppsCmd;

            logSetpoint = cmdPos;
            logError    = posErr;
            logPidOut   = velCmd;
        }
        // MANUAL mode: duty was set directly by command or AnimCom handler.

        // Data logger — motor 0 only.
        if (m == 0) {
            DataLogger::record(now, logSetpoint, g_measVel[0], logError,
                               logPidOut, g_encCounts[0], spd);
        }
    }

    // --- RC servo ramp ---
    for (uint8_t s = 0; s < NUM_SERVOS; s++) {
        float target = g_servoTarget[s];
        float actual = g_servoActual[s];
        float diff   = target - actual;
        float step   = g_servoRampRate[s] * dt;
        if (fabsf(diff) <= step) actual = target;
        else                     actual += (diff > 0.0f) ? step : -step;
        actual = constrain(actual, 0.0f, 180.0f);
        g_servoActual[s] = actual;
        g_servo[s].write((int)roundf(actual));
    }
}

// ---------------------------------------------------------------------------
// Console helpers
// ---------------------------------------------------------------------------
static void printMotorIdxError(const String& cmd) {
    Serial.print("[ERR] "); Serial.print(cmd);
    Serial.print(": missing or invalid motor index (0–");
    Serial.print(NUM_MOTORS - 1); Serial.println(")");
}

static bool parseMotorIdx(const String& cmdName, const String& args,
                          uint8_t& outIdx, String& outRest) {
    String a = args; a.trim();
    if (a.length() == 0) { printMotorIdxError(cmdName); return false; }
    int sp = a.indexOf(' ');
    if (sp < 0) { outIdx = (uint8_t)a.toInt(); outRest = ""; }
    else        { outIdx = (uint8_t)a.toInt(); outRest = a.substring(sp + 1); outRest.trim(); }
    if (outIdx >= NUM_MOTORS) { printMotorIdxError(cmdName); return false; }
    return true;
}

static void printGains(uint8_t m) {
    const NvmSettings::MotorSettings& ms = Settings::s.motor[m];
    Serial.printf("[M%d POS] kp=%.4f ki=%.4f kd=%.4f  traverseVel=%.1f deg/s\n",
                  m, g_posPid[m].kp, g_posPid[m].ki, g_posPid[m].kd, (float)g_traverseVel[m]);
    Serial.printf("[M%d POS] pathMode=%s  plim=[%.1f, %.1f] deg\n",
                  m,
                  (g_posPathMode[m] == POS_PATH_SHORTEST) ? "SHORTEST" : "CONSTRAINED",
                  (float)g_posMin[m], (float)g_posMax[m]);
    Serial.printf("[M%d RC-VEL] kp=%.4f ki=%.4f kd=%.4f  maxQPPS=%lu\n",
                  m, ms.rcVelKp, ms.rcVelKi, ms.rcVelKd, (unsigned long)ms.rcVelMaxQPPS);
    Serial.printf("[M%d ENC] cpr=%ld  gear=%.4f  => %.1f counts/output-deg\n",
                  m, (long)ms.countsPerRev, ms.gearRatio, countsPerOutputDeg(m));
    Serial.printf("[M%d HOME] speed=%ld QPPS  backoff=%ld counts\n",
                  m, (long)ms.homingSpeedQPPS, (long)ms.homingBackoffCounts);
}

// ---------------------------------------------------------------------------
// Help text
// ---------------------------------------------------------------------------
static void printHelp() {
    Serial.println(F(""));
    Serial.println(F("=== QUAD-RC CONTROLLER — COMMAND REFERENCE ==="));
    Serial.println(F("  m = motor index (0 or 1)"));
    Serial.println(F(""));
    Serial.println(F("HOMING (do this first after power-up)"));
    Serial.println(F("  home <m>               Home motor m to End-A, then zero encoder"));
    Serial.println(F("  zero <m>               Manually reset encoder to 0 (no movement)"));
    Serial.println(F(""));
    Serial.println(F("MOTION"));
    Serial.println(F("  v <m> <deg/s>          Velocity mode"));
    Serial.println(F("  va <m> <deg/s2>        Velocity ramp acceleration"));
    Serial.println(F("  p <m> <deg> [vel]      Position mode — output shaft angle"));
    Serial.println(F("  pv <m> <deg/s>         Position traverse speed"));
    Serial.println(F("  pmode <m> 0|1          Path: 0=SHORTEST  1=CONSTRAINED"));
    Serial.println(F("  plim <m> <min> <max>   Constrained travel limits (deg)"));
    Serial.println(F("  raw <m> <duty>         Open-loop duty -32767..+32767 to RoboClaw"));
    Serial.println(F("  stop [m]               Coast all (or just m)"));
    Serial.println(F(""));
    Serial.println(F("POSITION PID  (RP2040 outer-loop)"));
    Serial.println(F("  gains [m]              Print all gains"));
    Serial.println(F("  pkp <m> <val>          Position Kp"));
    Serial.println(F("  pki <m> <val>          Position Ki"));
    Serial.println(F("  pkd <m> <val>          Position Kd"));
    Serial.println(F(""));
    Serial.println(F("ROBOCLAW VELOCITY PID  (pushed to RoboClaw hardware)"));
    Serial.println(F("  rcpid <m> <kp> <ki> <kd>   Push velocity PID to RoboClaw"));
    Serial.println(F("  rcqpps <m> <maxQPPS>        Set RoboClaw max QPPS (full-speed)"));
    Serial.println(F(""));
    Serial.println(F("ENCODER CALIBRATION"));
    Serial.println(F("  cpr <m> <counts>       Encoder counts per motor shaft revolution"));
    Serial.println(F("                         (lineCount × 4 for full-quadrature)"));
    Serial.println(F("  gear <m> <ratio>       Gear ratio motor:output shaft (e.g. 20.0)"));
    Serial.println(F("  homesp <m> <qpps>      Homing creep speed (QPPS)"));
    Serial.println(F("  homebk <m> <counts>    Homing backoff distance (counts)"));
    Serial.println(F(""));
    Serial.println(F("SERVO"));
    Serial.println(F("  servo <s> <0-180>      RC servo angle"));
    Serial.println(F("  servor <s> <deg/s>     RC servo ramp rate"));
    Serial.println(F(""));
    Serial.println(F("CONFIGURATION"));
    Serial.println(F("  config                 Print all saved configuration"));
    Serial.println(F("  nodeid [id]            Get/set RS485 station ID"));
    Serial.println(F("  mtype <m> [0|1|2]      0=DUTY%  1=VELOCITY  2=POSITION"));
    Serial.println(F(""));
    Serial.println(F("SETTINGS"));
    Serial.println(F("  save                   Write all RAM settings to flash"));
    Serial.println(F("  load                   Reload settings from flash"));
    Serial.println(F("  defaults               Factory defaults (RAM only)"));
    Serial.println(F(""));
    Serial.println(F("DIAGNOSTICS"));
    Serial.println(F("  stream on/off          Enable/disable 2 Hz status stream"));
    Serial.println(F("  freeze                 Stop motors, dump DataLogger CSV"));
    Serial.println(F("  resume                 Resume DataLogger recording"));
    Serial.println(F("  rcstatus               Read RoboClaw status register"));
    Serial.println(F("  rcver                  Read RoboClaw firmware version"));
    Serial.println(F("  bootload               Reboot to BOOTSEL (UF2) mode"));
    Serial.println(F("================================================="));
}

static void printSetupGuide() {
    Serial.println(F(""));
    Serial.println(F("=== QUAD-RC FIRST-TIME SETUP GUIDE ==="));
    Serial.println(F(""));
    Serial.println(F("STEP 1 — CONFIGURE ENCODER COUNTS PER REV"));
    Serial.println(F("  Full-quadrature encoder with N lines = 4N counts/rev."));
    Serial.println(F("    cpr 0 <n>   e.g. cpr 0 2000  (500 line encoder)"));
    Serial.println(F("    gear 0 <r>  e.g. gear 0 20.0  (20:1 gearbox)"));
    Serial.println(F("  Rotate shaft one full output revolution by hand."));
    Serial.println(F("  Check 'Enc:' count in status stream — should equal CPR × gear."));
    Serial.println(F(""));
    Serial.println(F("STEP 2 — CONFIGURE ROBOCLAW VELOCITY PID (use Motion Studio first)"));
    Serial.println(F("  Connect to RoboClaw via USB and tune PID in Motion Studio."));
    Serial.println(F("  Copy gains here:"));
    Serial.println(F("    rcpid 0 <kp> <ki> <kd>"));
    Serial.println(F("    rcqpps 0 <maxQPPS>   (motor free-run speed at full duty)"));
    Serial.println(F(""));
    Serial.println(F("STEP 3 — HOME THE MOTOR"));
    Serial.println(F("  Ensure End-A endstop is wired to RoboClaw S3 (M1) or S4 (M2)"));
    Serial.println(F("  AND to RP2040 GPIO10/11."));
    Serial.println(F("    homesp 0 500          Slow homing speed (QPPS)"));
    Serial.println(F("    homebk 0 200          Backoff distance (counts)"));
    Serial.println(F("    home 0                Start homing sequence"));
    Serial.println(F("  Motor creeps toward End-A, stops on contact, backs off, zeros."));
    Serial.println(F(""));
    Serial.println(F("STEP 4 — TUNE POSITION PID (RP2040 outer loop)"));
    Serial.println(F("    p 0 90    Move to 90 deg"));
    Serial.println(F("    p 0 0     Return to zero"));
    Serial.println(F("  Starting point: pkp=3.0 pki=0.0 pkd=0.0"));
    Serial.println(F(""));
    Serial.println(F("STEP 5 — SET TRAVEL LIMITS AND SAVE"));
    Serial.println(F("    plim 0 0 180   Constrained limits 0-180 deg"));
    Serial.println(F("    pmode 0 1      Enable constrained mode"));
    Serial.println(F("    save"));
    Serial.println(F(""));
    Serial.println(F("STEP 6 — SET RS485 NODE ID"));
    Serial.println(F("    nodeid 0x07   Must match animation controller config"));
    Serial.println(F("    save"));
    Serial.println(F("========================================="));
}

// ---------------------------------------------------------------------------
// Console command processor
// ---------------------------------------------------------------------------
static void processCommand(const String& raw)
{
    String cmd = raw; cmd.trim();
    if (cmd.length() == 0) return;

    uint8_t m; String rest;

    if (cmd.equalsIgnoreCase("help")) {
        printHelp(); return;
    } else if (cmd.equalsIgnoreCase("help setup")) {
        printSetupGuide(); return;

    // ---- Stream -----------------------------------------------------------
    } else if (cmd.equalsIgnoreCase("stream on")) {
        g_streamEnabled = true;
        Serial.println("[INFO] Status stream enabled"); return;
    } else if (cmd.equalsIgnoreCase("stream off")) {
        g_streamEnabled = false;
        Serial.println("[INFO] Status stream disabled"); return;

    // ---- Data logger -------------------------------------------------------
    } else if (cmd.equalsIgnoreCase("freeze")) {
        for (uint8_t i = 0; i < NUM_MOTORS; i++) {
            g_mode[i] = MANUAL; g_posPid[i].reset(); g_rc.coast(i); g_lastQPPS[i] = 0;
        }
        DataLogger::freeze();
        Serial.print("# Frozen — "); Serial.print(DataLogger::count());
        Serial.print(" records ("); Serial.print(DataLogger::count() / 200.0f, 1); Serial.println("s)");
        DataLogger::dump(); return;
    } else if (cmd.equalsIgnoreCase("resume")) {
        DataLogger::resume(); Serial.println("[LOG] Recording resumed"); return;

    // ---- NVM ---------------------------------------------------------------
    } else if (cmd.equalsIgnoreCase("save")) {
        captureSettings(); Settings::save();
        Serial.println("[NVM] All settings saved to flash"); return;
    } else if (cmd.equalsIgnoreCase("load")) {
        if (Settings::load()) {
            applySettings();
            for (uint8_t i = 0; i < NUM_MOTORS; i++) g_posPid[i].reset();
            Serial.println("[NVM] Settings loaded from flash");
        } else {
            Serial.println("[NVM] No valid settings — use 'save' to store current values");
        }
        return;
    } else if (cmd.equalsIgnoreCase("defaults")) {
        Settings::defaults(); applySettings();
        for (uint8_t i = 0; i < NUM_MOTORS; i++) g_posPid[i].reset();
        Serial.println("[NVM] Factory defaults applied (RAM only — type 'save' to persist)"); return;

    // ---- System ------------------------------------------------------------
    } else if (cmd.equalsIgnoreCase("bootload")) {
        Serial.println("[SYS] Rebooting to BOOTSEL (UF2) mode");
        Serial.flush(); delay(100); rp2040.rebootToBootloader(); return;

    // ---- Stop ---------------------------------------------------------------
    } else if (cmd.equalsIgnoreCase("stop")) {
        for (uint8_t i = 0; i < NUM_MOTORS; i++) {
            g_mode[i] = MANUAL; g_posPid[i].reset(); g_rc.coast(i); g_lastQPPS[i] = 0;
        }
        Serial.println("[CMD] All motors stopped"); return;
    } else if (cmd.startsWith("stop ") || cmd.startsWith("STOP ")) {
        if (!parseMotorIdx("stop", cmd.substring(5), m, rest)) return;
        g_mode[m] = MANUAL; g_posPid[m].reset(); g_rc.coast(m); g_lastQPPS[m] = 0;
        Serial.printf("[CMD] M%d stopped\n", m); return;

    // ---- Homing ------------------------------------------------------------
    } else if (cmd.startsWith("home ") || cmd.startsWith("HOME ")) {
        if (!parseMotorIdx("home", cmd.substring(5), m, rest)) return;
        startHoming(m); return;

    // ---- Gains (print) ------------------------------------------------------
    } else if (cmd.equalsIgnoreCase("gains")) {
        for (uint8_t i = 0; i < NUM_MOTORS; i++) printGains(i);
        Serial.println("[NVM] (RAM values — type 'save' to persist)"); return;
    } else if (cmd.startsWith("gains ") || cmd.startsWith("GAINS ")) {
        if (!parseMotorIdx("gains", cmd.substring(6), m, rest)) return;
        printGains(m); return;

    // ---- Velocity -----------------------------------------------------------
    } else if (cmd.startsWith("va ") || cmd.startsWith("VA ")) {
        if (!parseMotorIdx("va", cmd.substring(3), m, rest)) return;
        if (rest.length() == 0) { Serial.println("[ERR] va: missing value"); return; }
        g_velAccel[m] = max(1.0f, rest.toFloat());
        Serial.printf("[M%d] velAccel=%.1f deg/s2\n", m, (float)g_velAccel[m]); return;

    } else if (cmd.startsWith("v ") || cmd.startsWith("V ") || cmd.startsWith("vel ")) {
        uint8_t pfx = cmd.startsWith("vel") ? 4 : 2;
        if (!parseMotorIdx("v", cmd.substring(pfx), m, rest)) return;
        if (rest.length() == 0) { Serial.println("[ERR] v: missing velocity value"); return; }
        float dps = rest.toFloat();
        g_targetVel[m] = dps;
        if (g_mode[m] != VELOCITY) { g_posPid[m].reset(); g_mode[m] = VELOCITY; }
        Serial.printf("[M%d CMD] Velocity %.1f deg/s\n", m, dps); return;

    // ---- Position -----------------------------------------------------------
    } else if (cmd.startsWith("pv ") || cmd.startsWith("PV ")) {
        if (!parseMotorIdx("pv", cmd.substring(3), m, rest)) return;
        if (rest.length() == 0) { Serial.println("[ERR] pv: missing value"); return; }
        g_traverseVel[m] = max(1.0f, rest.toFloat());
        Serial.printf("[M%d CMD] Traverse velocity %.1f deg/s\n", m, (float)g_traverseVel[m]); return;

    } else if (cmd.startsWith("pmode") || cmd.startsWith("PMODE")) {
        if (!parseMotorIdx("pmode", cmd.substring(5), m, rest)) return;
        g_posPathMode[m] = ((int)rest.toFloat() == 0) ? POS_PATH_SHORTEST : POS_PATH_CONSTRAINED;
        Serial.printf("[M%d POS] Path mode: %s\n", m,
                      g_posPathMode[m] == POS_PATH_SHORTEST ? "SHORTEST" : "CONSTRAINED"); return;

    } else if (cmd.startsWith("plim") || cmd.startsWith("PLIM")) {
        if (!parseMotorIdx("plim", cmd.substring(4), m, rest)) return;
        int sp = rest.indexOf(' ');
        if (sp <= 0) { Serial.println("[ERR] Usage: plim <m> <min> <max>"); return; }
        float lo = rest.toFloat(), hi = rest.substring(sp + 1).toFloat();
        if (hi <= lo) { Serial.println("[ERR] plim: max must be > min"); return; }
        g_posMin[m] = lo; g_posMax[m] = hi;
        Serial.printf("[M%d POS] Limits [%.1f, %.1f] deg\n", m, lo, hi); return;

    } else if (cmd.startsWith("p ") || cmd.startsWith("P ")) {
        if (!parseMotorIdx("p", cmd.substring(2), m, rest)) return;
        if (rest.length() == 0) { Serial.println("[ERR] p: missing position value"); return; }
        int sp = rest.indexOf(' ');
        float pos = rest.toFloat();
        if (g_posPathMode[m] == POS_PATH_CONSTRAINED)
            pos = constrain(pos, g_posMin[m], g_posMax[m]);
        g_targetPos[m] = pos;
        if (sp > 0) { float vel = rest.substring(sp + 1).toFloat(); if (vel >= 1.0f) g_traverseVel[m] = vel; }
        g_posPid[m].reset();
        g_commandedPos[m] = g_measPosAbs[m];
        g_mode[m] = POSITION;
        Serial.printf("[M%d CMD] Position %.1f deg @ %.1f deg/s\n", m, pos, (float)g_traverseVel[m]); return;

    // ---- Raw duty to RoboClaw -----------------------------------------------
    } else if (cmd.startsWith("raw ") || cmd.startsWith("RAW ")) {
        if (!parseMotorIdx("raw", cmd.substring(4), m, rest)) return;
        if (rest.length() == 0) { Serial.println("[ERR] raw: missing duty -32767..+32767"); return; }
        int16_t duty = (int16_t)constrain((int)rest.toFloat(), -32767, 32767);
        g_mode[m] = MANUAL; g_posPid[m].reset();
        g_rc.setDuty(m, duty); g_lastQPPS[m] = 0;
        Serial.printf("[M%d CMD] Duty %d\n", m, duty); return;

    // ---- Homing speed / backoff ---------------------------------------------
    } else if (cmd.startsWith("homesp ") || cmd.startsWith("HOMESP ")) {
        if (!parseMotorIdx("homesp", cmd.substring(7), m, rest)) return;
        if (rest.length() == 0) { Serial.println("[ERR] homesp: missing QPPS value"); return; }
        Settings::s.motor[m].homingSpeedQPPS = (int32_t)rest.toFloat();
        Serial.printf("[M%d HOME] homingSpeed=%ld QPPS (save to persist)\n", m, (long)Settings::s.motor[m].homingSpeedQPPS); return;

    } else if (cmd.startsWith("homebk ") || cmd.startsWith("HOMEBK ")) {
        if (!parseMotorIdx("homebk", cmd.substring(7), m, rest)) return;
        if (rest.length() == 0) { Serial.println("[ERR] homebk: missing counts value"); return; }
        Settings::s.motor[m].homingBackoffCounts = (int32_t)rest.toFloat();
        Serial.printf("[M%d HOME] backoff=%ld counts (save to persist)\n", m, (long)Settings::s.motor[m].homingBackoffCounts); return;

    // ---- Zero encoder manually (no movement) --------------------------------
    } else if (cmd.startsWith("zero") || cmd.startsWith("ZERO")) {
        if (!parseMotorIdx("zero", cmd.substring(4), m, rest)) return;
        g_rc.resetEncoders();
        g_encCounts[m]    = 0;
        g_measPosAbs[m]   = 0.0f;
        g_commandedPos[m] = 0.0f;
        g_targetPos[m]    = 0.0f;
        g_posPid[m].reset();
        Serial.printf("[M%d CAL] Encoder reset to zero (RAM only — run 'home' for reliable homing)\n", m); return;

    // ---- Position PID gains ------------------------------------------------
    } else if (cmd.startsWith("pkp") || cmd.startsWith("Pkp") || cmd.startsWith("PKP")) {
        if (!parseMotorIdx("pkp", cmd.substring(3), m, rest)) return;
        if (rest.length() == 0) { Serial.println("[ERR] pkp: missing value"); return; }
        g_posPid[m].kp = rest.toFloat();
        Serial.printf("[M%d POS] kp=%.4f\n", m, g_posPid[m].kp); return;
    } else if (cmd.startsWith("pki") || cmd.startsWith("Pki") || cmd.startsWith("PKI")) {
        if (!parseMotorIdx("pki", cmd.substring(3), m, rest)) return;
        if (rest.length() == 0) { Serial.println("[ERR] pki: missing value"); return; }
        g_posPid[m].ki = rest.toFloat(); g_posPid[m].reset();
        Serial.printf("[M%d POS] ki=%.4f\n", m, g_posPid[m].ki); return;
    } else if (cmd.startsWith("pkd") || cmd.startsWith("Pkd") || cmd.startsWith("PKD")) {
        if (!parseMotorIdx("pkd", cmd.substring(3), m, rest)) return;
        if (rest.length() == 0) { Serial.println("[ERR] pkd: missing value"); return; }
        g_posPid[m].kd = rest.toFloat();
        Serial.printf("[M%d POS] kd=%.4f\n", m, g_posPid[m].kd); return;

    // ---- RoboClaw velocity PID ---------------------------------------------
    } else if (cmd.startsWith("rcpid ") || cmd.startsWith("RCPID ")) {
        if (!parseMotorIdx("rcpid", cmd.substring(6), m, rest)) return;
        int s1 = rest.indexOf(' '); if (s1 <= 0) { Serial.println("[ERR] Usage: rcpid <m> <kp> <ki> <kd>"); return; }
        float kp = rest.toFloat();
        String r2 = rest.substring(s1 + 1); r2.trim();
        int s2 = r2.indexOf(' '); if (s2 <= 0) { Serial.println("[ERR] rcpid: need kp ki kd"); return; }
        float ki = r2.toFloat();
        float kd = r2.substring(s2 + 1).toFloat();
        Settings::s.motor[m].rcVelKp = kp;
        Settings::s.motor[m].rcVelKi = ki;
        Settings::s.motor[m].rcVelKd = kd;
        bool ok = g_rc.setVelocityPID(m, kp, ki, kd, Settings::s.motor[m].rcVelMaxQPPS);
        Serial.printf("[M%d RC-VEL] kp=%.4f ki=%.4f kd=%.4f  pushed=%s (save to persist)\n",
                      m, kp, ki, kd, ok ? "OK" : "FAIL"); return;

    } else if (cmd.startsWith("rcqpps ") || cmd.startsWith("RCQPPS ")) {
        if (!parseMotorIdx("rcqpps", cmd.substring(7), m, rest)) return;
        if (rest.length() == 0) { Serial.println("[ERR] rcqpps: missing QPPS value"); return; }
        uint32_t q = (uint32_t)rest.toFloat();
        Settings::s.motor[m].rcVelMaxQPPS = q;
        bool ok = g_rc.setVelocityPID(m,
            Settings::s.motor[m].rcVelKp,
            Settings::s.motor[m].rcVelKi,
            Settings::s.motor[m].rcVelKd, q);
        Serial.printf("[M%d RC-VEL] maxQPPS=%lu  pushed=%s\n", m, (unsigned long)q, ok ? "OK" : "FAIL"); return;

    // ---- Encoder calibration -----------------------------------------------
    } else if (cmd.startsWith("cpr ") || cmd.startsWith("CPR ")) {
        if (!parseMotorIdx("cpr", cmd.substring(4), m, rest)) return;
        if (rest.length() == 0) { Serial.println("[ERR] cpr: missing counts value"); return; }
        Settings::s.motor[m].countsPerRev = (int32_t)rest.toFloat();
        Serial.printf("[M%d ENC] countsPerRev=%ld  => %.1f counts/output-deg (save to persist)\n",
                      m, (long)Settings::s.motor[m].countsPerRev, countsPerOutputDeg(m)); return;

    } else if (cmd.startsWith("gear ") || cmd.startsWith("GEAR ")) {
        if (!parseMotorIdx("gear", cmd.substring(5), m, rest)) return;
        if (rest.length() == 0) { Serial.println("[ERR] gear: missing ratio value"); return; }
        float v = rest.toFloat();
        if (v <= 0.0f) { Serial.println("[ERR] gear: ratio must be > 0"); return; }
        Settings::s.motor[m].gearRatio = v;
        Serial.printf("[M%d ENC] gearRatio=%.4f  => %.1f counts/output-deg (save to persist)\n",
                      m, v, countsPerOutputDeg(m)); return;

    // ---- RC Servos ---------------------------------------------------------
    } else if (cmd.startsWith("servor ") || cmd.startsWith("SERVOR ")) {
        String args = cmd.substring(7); args.trim();
        int sp = args.indexOf(' ');
        if (sp <= 0) { Serial.println("[ERR] Usage: servor <idx> <rate>"); return; }
        uint8_t idx = (uint8_t)args.toInt();
        float   rate = args.substring(sp + 1).toFloat();
        if (idx >= NUM_SERVOS) { Serial.printf("[ERR] servor: index 0–%d\n", NUM_SERVOS - 1); return; }
        g_servoRampRate[idx] = max(1.0f, rate);
        Serial.printf("[SERVO%d] ramp %.1f deg/s\n", idx, g_servoRampRate[idx]); return;

    } else if (cmd.startsWith("servo ") || cmd.startsWith("SERVO ")) {
        String args = cmd.substring(6); args.trim();
        int sp = args.indexOf(' ');
        if (sp <= 0) { Serial.println("[ERR] Usage: servo <idx> <angle>"); return; }
        uint8_t idx   = (uint8_t)args.toInt();
        float   angle = args.substring(sp + 1).toFloat();
        if (idx >= NUM_SERVOS) { Serial.printf("[ERR] servo: index 0–%d\n", NUM_SERVOS - 1); return; }
        g_servoTarget[idx] = constrain(angle, 0.0f, 180.0f);
        Serial.printf("[SERVO%d] target %.0f deg\n", idx, g_servoTarget[idx]); return;

    // ---- Config ------------------------------------------------------------
    } else if (cmd.equalsIgnoreCase("config")) {
        static const char* kTypeNames[] = { "DUTY%", "VEL", "POS" };
        Serial.printf("[CFG] nodeId=0x%02X  rcAddr=0x%02X\n", Settings::s.nodeId, Settings::s.rcAddr);
        for (uint8_t i = 0; i < NUM_MOTORS; i++) {
            const NvmSettings::MotorSettings& ms = Settings::s.motor[i];
            uint8_t t = ms.uiType < 3 ? ms.uiType : 0;
            Serial.printf("[CFG] M%d type=%-5s  pmode=%s  plim=[%.1f,%.1f] deg\n",
                          i, kTypeNames[t],
                          ms.posPathMode ? "CONSTRAINED" : "SHORTEST",
                          ms.posMin, ms.posMax);
            Serial.printf("[CFG] M%d cpr=%ld  gear=%.4f  travVel=%.1f\n",
                          i, (long)ms.countsPerRev, ms.gearRatio, ms.traverseVel);
            Serial.printf("[CFG] M%d RC-PID=(%.4f,%.4f,%.4f) maxQPPS=%lu\n",
                          i, ms.rcVelKp, ms.rcVelKi, ms.rcVelKd, (unsigned long)ms.rcVelMaxQPPS);
            Serial.printf("[CFG] M%d posPID=(%.4f,%.4f,%.4f)  homeSpeed=%ld  backoff=%ld\n",
                          i, ms.posKp, ms.posKi, ms.posKd, (long)ms.homingSpeedQPPS, (long)ms.homingBackoffCounts);
        }
        return;

    } else if (cmd.startsWith("nodeid") || cmd.startsWith("NODEID")) {
        String args = cmd.substring(6); args.trim();
        if (args.length() == 0) {
            Serial.printf("[CFG] nodeId=0x%02X\n", Settings::s.nodeId);
        } else {
            uint8_t id = (uint8_t)strtoul(args.c_str(), nullptr, 0);
            if (id < 1 || id > 0xFE) { Serial.println("[ERR] nodeid: range 0x01–0xFE"); return; }
            Settings::s.nodeId = id; g_animcom.setNodeId(id);
            Serial.printf("[CFG] nodeId=0x%02X (save to persist)\n", id);
        }
        return;

    } else if (cmd.startsWith("mtype ") || cmd.startsWith("MTYPE ")) {
        if (!parseMotorIdx("mtype", cmd.substring(6), m, rest)) return;
        static const char* kT[] = { "DUTY%", "VELOCITY", "POSITION" };
        if (rest.length() == 0) {
            uint8_t t = Settings::s.motor[m].uiType;
            Serial.printf("[CFG] M%d type=%s\n", m, kT[t < 3 ? t : 0]);
        } else {
            uint8_t t = (uint8_t)rest.toInt();
            if (t > 2) { Serial.println("[ERR] mtype: 0=DUTY%  1=VEL  2=POS"); return; }
            Settings::s.motor[m].uiType = t;
            Serial.printf("[CFG] M%d type=%s (save to persist)\n", m, kT[t]);
        }
        return;

    // ---- RoboClaw diagnostics ----------------------------------------------
    } else if (cmd.equalsIgnoreCase("rcstatus")) {
        bool valid = false;
        uint16_t status = g_rc.readStatus(valid);
        if (valid) Serial.printf("[RC] Status=0x%04X  errors=%lu\n", status, g_rc.errorCount());
        else       Serial.printf("[RC] Status read FAILED  errors=%lu\n", g_rc.errorCount());
        return;

    } else if (cmd.equalsIgnoreCase("rcver")) {
        char ver[48] = {};
        if (g_rc.readVersion(ver, sizeof(ver))) Serial.printf("[RC] FW: %s\n", ver);
        else Serial.println("[RC] Version read FAILED");
        return;

    } else {
        Serial.print("[ERR] Unknown command: "); Serial.println(cmd);
        Serial.println("[ERR] Type 'help' for command reference");
    }
}

// ---------------------------------------------------------------------------
// Console input assembler
// ---------------------------------------------------------------------------
static String g_serialBuf;

static void handleConsoleInput() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            processCommand(g_serialBuf);
            g_serialBuf = "";
        } else if (g_serialBuf.length() < 64) {
            g_serialBuf += c;
        }
    }
}

// ---------------------------------------------------------------------------
// Core 0 — main loop
// ---------------------------------------------------------------------------
void loop()
{
    uint32_t now = millis();
    g_animcom.poll();
    handleConsoleInput();

    int16_t encDelta = -LocalUI::encoderDelta();
    bool    btnPress = LocalUI::buttonPressed();

    if (g_inMenu) {
        if (encDelta != 0) {
            int8_t sel = (int8_t)g_menuSel + (encDelta > 0 ? 1 : -1);
            if (sel < 0)                     sel = (int8_t)NUM_APP_STATES - 1;
            if (sel >= (int8_t)NUM_APP_STATES) sel = 0;
            g_menuSel = (uint8_t)sel;
        }
        if (btnPress) {
            AppState entering = (AppState)g_menuSel;
            g_appState   = entering;
            g_inMenu     = false;
            g_manualSel  = 0;
            g_manualEdit = false;
            g_cfgSel     = 0;
            g_cfgEdit    = false;
            if (entering == STATE_ANIMCOM) {
                for (uint8_t i = 0; i < NUM_MOTORS; i++) g_lastManualCmdMs[i] = 0;
            }
            if (entering == STATE_DISABLED) {
                coastAll();
                for (uint8_t s = 0; s < NUM_SERVOS; s++) g_servoTarget[s] = 90.0f;
            }
            if (entering == STATE_DIAG) {
                coastAll();
            }
        }

    } else if (g_appState == STATE_CONFIG) {
        if (encDelta != 0) {
            int8_t d = (encDelta > 0) ? 1 : -1;
            if (!g_cfgEdit) {
                int8_t sel = (int8_t)g_cfgSel + d;
                if (sel < 0)                       sel = (int8_t)NUM_CFG_ITEMS - 1;
                if (sel >= (int8_t)NUM_CFG_ITEMS)  sel = 0;
                g_cfgSel = (uint8_t)sel;
            } else {
                switch ((CfgItem)g_cfgSel) {
                case CFG_NODE_ID: {
                    int16_t v = (int16_t)Settings::s.nodeId + d;
                    if (v < 1) v = 0xFE; if (v > 0xFE) v = 1;
                    Settings::s.nodeId = (uint8_t)v; g_animcom.setNodeId(Settings::s.nodeId); break;
                }
                case CFG_M0_TYPE: { int8_t v = (int8_t)Settings::s.motor[0].uiType + d; if (v < 0) v = 2; if (v > 2) v = 0; Settings::s.motor[0].uiType = (uint8_t)v; break; }
                case CFG_M0_TRAVVEL: { float v = Settings::s.motor[0].traverseVel + d * 5.0f; Settings::s.motor[0].traverseVel = constrain(v, 5.0f, 720.0f); g_traverseVel[0] = Settings::s.motor[0].traverseVel; break; }
                case CFG_M0_MAXQPPS: { int32_t v = (int32_t)Settings::s.motor[0].rcVelMaxQPPS + d * 100; if (v < 100) v = 100; Settings::s.motor[0].rcVelMaxQPPS = (uint32_t)v; break; }
                case CFG_M1_TYPE: { int8_t v = (int8_t)Settings::s.motor[1].uiType + d; if (v < 0) v = 2; if (v > 2) v = 0; Settings::s.motor[1].uiType = (uint8_t)v; break; }
                case CFG_M1_TRAVVEL: { float v = Settings::s.motor[1].traverseVel + d * 5.0f; Settings::s.motor[1].traverseVel = constrain(v, 5.0f, 720.0f); g_traverseVel[1] = Settings::s.motor[1].traverseVel; break; }
                case CFG_M1_MAXQPPS: { int32_t v = (int32_t)Settings::s.motor[1].rcVelMaxQPPS + d * 100; if (v < 100) v = 100; Settings::s.motor[1].rcVelMaxQPPS = (uint32_t)v; break; }
                default: break;
                }
            }
        }
        if (btnPress) {
            if ((CfgItem)g_cfgSel == CFG_SAVE) {
                captureSettings(); Settings::save();
                Serial.printf("[NVM] Config saved — nodeId=0x%02X\n", Settings::s.nodeId);
                coastAll(); g_inMenu = true;
            } else if ((CfgItem)g_cfgSel == CFG_EXIT) {
                if (!Settings::load()) Settings::defaults();
                applySettings();
                for (uint8_t i = 0; i < NUM_MOTORS; i++) g_posPid[i].reset();
                g_inMenu = true;
            } else if (g_cfgEdit) {
                g_cfgEdit = false;
            } else {
                g_cfgEdit = true;
            }
        }

    } else if (g_appState == STATE_MANUAL) {
        if (!g_manualEdit) {
            if (encDelta != 0) {
                int8_t sel = (int8_t)g_manualSel + (encDelta > 0 ? 1 : -1);
                if (sel < 0)                        sel = MANUAL_EXIT_IDX;
                if (sel > (int8_t)MANUAL_EXIT_IDX)  sel = 0;
                g_manualSel = (uint8_t)sel;
            }
            if (btnPress) {
                if (g_manualSel == MANUAL_EXIT_IDX) { coastAll(); g_inMenu = true; }
                else                                 g_manualEdit = true;
            }
        } else {
            if (encDelta != 0) {
                int8_t d   = (encDelta > 0) ? 1 : -1;
                uint8_t sel = g_manualSel;
                if (sel < NUM_MOTORS) {
                    uint8_t uiType = Settings::s.motor[sel].uiType;
                    if (uiType == UI_DUTY_PERCENT) {
                        // Adjust raw duty in steps of 655 (~2% of 32767).
                        int32_t cur = (g_mode[sel] == MANUAL) ? (g_lastQPPS[sel] != 0 ? 0 : 0) : 0;
                        // Track duty separately via a small local cache.
                        static int16_t manualDuty[NUM_MOTORS] = {0, 0};
                        manualDuty[sel] = (int16_t)constrain((int32_t)manualDuty[sel] + d * 655, -32767, 32767);
                        g_mode[sel] = MANUAL; g_rc.setDuty(sel, manualDuty[sel]); g_lastQPPS[sel] = 0;
                    } else if (uiType == UI_VELOCITY) {
                        g_targetVel[sel] += d * 5.0f;
                        if (g_mode[sel] != VELOCITY) { g_posPid[sel].reset(); g_mode[sel] = VELOCITY; }
                    } else {
                        g_targetPos[sel] += d * 1.0f;
                        if (g_posPathMode[sel] == POS_PATH_CONSTRAINED)
                            g_targetPos[sel] = constrain(g_targetPos[sel], g_posMin[sel], g_posMax[sel]);
                        if (g_mode[sel] != POSITION) { g_posPid[sel].reset(); g_commandedPos[sel] = g_measPosAbs[sel]; g_mode[sel] = POSITION; }
                    }
                } else if (sel < NUM_MOTORS + NUM_SERVOS) {
                    uint8_t si = sel - NUM_MOTORS;
                    g_servoTarget[si] = constrain(g_servoTarget[si] + d * 1.0f, 0.0f, 180.0f);
                }
            }
            if (btnPress) {
                g_manualEdit = false;
                // Stop motor movement on exit from edit mode for safety.
                if (g_manualSel < NUM_MOTORS) {
                    g_mode[g_manualSel] = MANUAL;
                    g_posPid[g_manualSel].reset();
                    g_rc.coast(g_manualSel);
                    g_lastQPPS[g_manualSel] = 0;
                }
            }
        }

    } else if (g_appState == STATE_ANIMCOM && !g_inMenu) {
        // Button press while in ANIMCOM enters menu.
        if (btnPress) { g_inMenu = true; }
    } else if (g_appState == STATE_DISABLED && !g_inMenu) {
        if (btnPress) { g_inMenu = true; }
    } else if (g_appState == STATE_DIAG && !g_inMenu) {
        if (btnPress) { g_inMenu = true; }
    }

    controlLoop(now);
}
