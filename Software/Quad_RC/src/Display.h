#pragma once
// =============================================================================
//  Display.h — ST7735S 128×160 colour TFT display driver (Quad-RC variant)
//
//  Identical to Wiper_Servo_Motor variant.  Semantic differences in DisplayState:
//    duty[m]          — QPPS velocity command sent to RoboClaw (scaled ±4999)
//    encoderOffline[m]— true when RoboClaw communication fails for that motor
// =============================================================================

#include <Arduino.h>
#include "Config.h"

enum AppState : uint8_t {
    STATE_DISABLED = 0,
    STATE_MANUAL   = 1,
    STATE_ANIMCOM  = 2,
    STATE_CONFIG   = 3,
    STATE_DIAG     = 4,
    NUM_APP_STATES = 5,

    STATE_TS_SPEED     = 5,
    STATE_TS_POSITION  = 6,
    STATE_TS_ANIMATION = 7,
};

#ifdef TEST_STAND
static constexpr uint8_t  TS_NUM_MENU_ITEMS = 3;
static constexpr uint16_t TS_MENU_ITEM_H    = 48;
#endif

static constexpr uint8_t NUM_CFG_ITEMS = 9;

struct ConfigDisplayState {
    uint8_t selectedItem;
    bool    editMode;
    uint8_t nodeId;
    uint8_t mType[NUM_MOTORS];
    float   velLimit[NUM_MOTORS];
    float   travVel[NUM_MOTORS];
};

// ---------------------------------------------------------------------------
// Raw diagnostics page — endstop GPIOs, RoboClaw comms/encoders, AnimCom link.
// Populated straight from live sources each refresh; not cached/filtered.
// ---------------------------------------------------------------------------
struct DiagDisplayState {
    bool     endstopTripped[NUM_MOTORS];   // live EndstopMonitor::isTripped() read
    int32_t  encCounts[NUM_MOTORS];
    float    measPosAbs[NUM_MOTORS];
    float    measVel[NUM_MOTORS];
    bool     rcFault[NUM_MOTORS];          // last readEncoder/readSpeed failed

    uint16_t rcStatusReg;
    bool     rcStatusValid;
    uint32_t rcErrorCount;
    uint16_t rcBattMv;
    bool     rcBattValid;

    bool     animLinked;
    uint8_t  animNodeId;
    uint32_t animRxFrames;
    uint32_t animCrcErrors;
    uint32_t animGapCount;
};

struct DisplayState {
    uint8_t mode[NUM_MOTORS];
    bool    encoderOffline[NUM_MOTORS];   // RoboClaw comms fault in RC variant
    float   measVel[NUM_MOTORS];          // deg/s from RoboClaw
    float   measPosAbs[NUM_MOTORS];       // output shaft degrees (from encoder counts)
    float   targetVel[NUM_MOTORS];
    float   commandedVel[NUM_MOTORS];
    float   targetPos[NUM_MOTORS];
    float   posError[NUM_MOTORS];
    int16_t duty[NUM_MOTORS];             // QPPS cmd scaled to ±4999 in RC variant

    int     servoActual[NUM_SERVOS];
    int     servoTarget[NUM_SERVOS];

    uint8_t animState;
    uint8_t animPattern;
    uint8_t animShowIntensity;

    uint8_t manualSel;
    bool    manualEdit;
};

class Display {
public:
    static void begin();
    static void drawMenu(uint8_t selectedIdx);
    static void update(AppState state, const DisplayState& ds);
    static void drawConfig(const ConfigDisplayState& cfg);
    static void drawDiag(const DiagDisplayState& ds);

private:
    static void _drawMotorSection(uint8_t m, uint16_t ybase, const DisplayState& ds);
    static void _drawServoRow(uint8_t idx, uint16_t ybar, const DisplayState& ds);
    static void _drawStatusBar(AppState state, const DisplayState& ds);
#ifdef TEST_STAND
    static void _drawTsStatus(AppState state, const DisplayState& ds);
#endif
    static void _txtAt(int16_t x, int16_t y, uint8_t sz, uint16_t fg, const char* str);
    static void _colorBar(uint16_t y, uint16_t h, uint16_t bg, const char* label);

    static bool _ready;
};
