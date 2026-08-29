#include "Display.h"
#include "AnimComProtocol.h"
#include <Adafruit_ST7735.h>
#include <Adafruit_GFX.h>
#include <SPI.h>

bool Display::_ready = false;

static constexpr uint16_t C_BG       = 0x0000;
static constexpr uint16_t C_WHITE    = 0xFFFF;
static constexpr uint16_t C_LGRAY    = 0xC618;
static constexpr uint16_t C_DGRAY    = 0x39E7;
static constexpr uint16_t C_HEADER   = 0x000D;
static constexpr uint16_t C_MANUAL   = 0xFFE0;
static constexpr uint16_t C_VELOCITY = 0x07E0;
static constexpr uint16_t C_POSITION = 0x07FF;
static constexpr uint16_t C_SERVO    = 0xF81F;
static constexpr uint16_t C_DISABLED = 0xF800;
static constexpr uint16_t C_ANIMCOM  = 0x07FF;
static constexpr uint16_t C_DIAG     = 0xFD20;
static constexpr uint16_t C_OK       = 0x07E0;
static constexpr uint16_t C_FAULT    = 0xF800;

static constexpr uint16_t SCR_W = 128;
static constexpr uint16_t SCR_H = 160;

static constexpr uint16_t Y_HDR         =   0;  static constexpr uint16_t H_HDR       = 16;
static constexpr uint16_t Y_M0          =  16;  static constexpr uint16_t H_MOTOR     = 44;
static constexpr uint16_t Y_DIV0        =  60;  static constexpr uint16_t H_DIV       =  2;
static constexpr uint16_t Y_M1          =  62;
static constexpr uint16_t Y_DIV1        = 106;
static constexpr uint16_t Y_S0_BAR      = 108;  static constexpr uint16_t H_SRV_BAR   = 12;
static constexpr uint16_t Y_S0_VAL      = 120;
static constexpr uint16_t Y_S1_BAR      = 128;
static constexpr uint16_t Y_S1_VAL      = 140;
static constexpr uint16_t Y_STATUS_BAR  = 148;  static constexpr uint16_t H_STATUS_BAR = 12;

static constexpr uint8_t MO_BAR_H   = 12;
static constexpr uint8_t MO_VAL_Y   = 12;
static constexpr uint8_t MO_LINE1_Y = 28;
static constexpr uint8_t MO_LINE2_Y = 36;

static constexpr uint16_t MENU_HDR_H  = 16;
static constexpr uint16_t MENU_ITEM_H = 28;   // 5 items * 28 + 16 header = 156, fits 160px screen
static constexpr uint16_t MENU_ITEM_Y = 16;

static Adafruit_ST7735 tft(&SPI, DISP_CS_PIN, DISP_DC_PIN, DISP_RST_PIN);
static GFXcanvas16     canvas(SCR_W, SCR_H);

static inline void hband(uint16_t y, uint16_t h, uint16_t color) {
    canvas.fillRect(0, y, SCR_W, h, color);
}

void Display::_txtAt(int16_t x, int16_t y, uint8_t sz, uint16_t fg, const char* str) {
    char padded[24];
    snprintf(padded, sizeof(padded), (sz == 1) ? "%-21s" : "%-10s", str);
    canvas.setTextSize(sz);
    canvas.setTextColor(fg, C_BG);
    canvas.setCursor(x, y);
    canvas.print(padded);
}

void Display::_colorBar(uint16_t y, uint16_t h, uint16_t bg, const char* label) {
    hband(y, h, bg);
    canvas.setTextSize(1);
    canvas.setTextColor(C_BG, bg);
    canvas.setCursor(3, y + (h - 8) / 2);
    canvas.print(label);
}

void Display::_drawMotorSection(uint8_t m, uint16_t yb, const DisplayState& ds) {
    char buf[22];

    uint16_t    barCol;
    const char* barLabel;
    switch (ds.mode[m]) {
        case 2:  barCol = C_POSITION; barLabel = m ? "M2 POSITION" : "M1 POSITION"; break;
        case 1:  barCol = C_VELOCITY; barLabel = m ? "M2 VELOCITY" : "M1 VELOCITY"; break;
        default: barCol = C_MANUAL;   barLabel = m ? "M2 MANUAL  " : "M1 MANUAL  "; break;
    }
    bool mSel  = (ds.manualSel == m);
    bool mEdit = mSel && ds.manualEdit;
    if (mEdit)     barCol = C_VELOCITY;
    else if (mSel) barCol = C_WHITE;
    char labelBuf[14];
    snprintf(labelBuf, sizeof(labelBuf), "%s%s", mSel ? ">" : " ", barLabel);
    _colorBar(yb + 0, MO_BAR_H, barCol, labelBuf);

    bool encFault = ds.encoderOffline[m] && (ds.mode[m] != 0);
    if (encFault) {
        _txtAt(2, yb + MO_VAL_Y, 2, C_DISABLED, "RC FAULT");
    } else {
        switch (ds.mode[m]) {
            case 2:  snprintf(buf, sizeof(buf), "%.1fdeg", ds.measPosAbs[m]);  break;
            case 1:  snprintf(buf, sizeof(buf), "%.1fd/s", ds.measVel[m]);     break;
            default: snprintf(buf, sizeof(buf), "Q%+d",    (int)ds.duty[m]);   break;
        }
        _txtAt(2, yb + MO_VAL_Y, 2, C_WHITE, buf);
    }

    if (encFault) {
        _txtAt(2, yb + MO_LINE1_Y, 1, C_DISABLED, "RoboClaw fault");
        _txtAt(2, yb + MO_LINE2_Y, 1, C_LGRAY,    "");
    } else {
        switch (ds.mode[m]) {
            case 2:
                snprintf(buf, sizeof(buf), "Tgt:%.1f E:%+.1f", ds.targetPos[m], ds.posError[m]);
                _txtAt(2, yb + MO_LINE1_Y, 1, C_LGRAY, buf);
                snprintf(buf, sizeof(buf), "V:%.1fd/s", ds.measVel[m]);
                _txtAt(2, yb + MO_LINE2_Y, 1, C_LGRAY, buf);
                break;
            case 1:
                snprintf(buf, sizeof(buf), "Cmd:%.1fd/s", ds.commandedVel[m]);
                _txtAt(2, yb + MO_LINE1_Y, 1, C_LGRAY, buf);
                snprintf(buf, sizeof(buf), "Abs:%.1fdeg", ds.measPosAbs[m]);
                _txtAt(2, yb + MO_LINE2_Y, 1, C_LGRAY, buf);
                break;
            default:
                snprintf(buf, sizeof(buf), "Abs:%.1fdeg", ds.measPosAbs[m]);
                _txtAt(2, yb + MO_LINE1_Y, 1, C_LGRAY, buf);
                _txtAt(2, yb + MO_LINE2_Y, 1, C_LGRAY, "");
                break;
        }
    }
}

void Display::_drawServoRow(uint8_t idx, uint16_t ybar, const DisplayState& ds) {
    char buf[22];
    bool sSel  = (ds.manualSel == (uint8_t)(NUM_MOTORS + idx));
    bool sEdit = sSel && ds.manualEdit;
    uint16_t barCol = sEdit ? C_VELOCITY : sSel ? C_WHITE : C_SERVO;
    char label[12];
    snprintf(label, sizeof(label), "%sS%d SERVO", sSel ? ">" : " ", idx + 1);
    _colorBar(ybar, H_SRV_BAR, barCol, label);
    if (ds.servoActual[idx] != ds.servoTarget[idx]) {
        snprintf(buf, sizeof(buf), "%d->%ddeg", ds.servoActual[idx], ds.servoTarget[idx]);
    } else {
        snprintf(buf, sizeof(buf), "%ddeg", ds.servoActual[idx]);
    }
    _txtAt(2, ybar + H_SRV_BAR, 1, C_WHITE, buf);
}

void Display::_drawStatusBar(AppState state, const DisplayState& ds) {
    char buf[22];
    uint16_t barCol;

    switch (state) {
        case STATE_DISABLED:
            hband(Y_STATUS_BAR, H_STATUS_BAR, C_WHITE);
            canvas.setTextSize(1);
            canvas.setTextColor(C_BG, C_WHITE);
            canvas.setCursor(3, Y_STATUS_BAR + (H_STATUS_BAR - 8) / 2);
            canvas.print("> EXIT");
            return;
        case STATE_MANUAL: {
            bool exitSel  = (ds.manualSel == 4);
            bool exitEdit = exitSel && ds.manualEdit;
            barCol = exitSel ? (exitEdit ? C_VELOCITY : C_WHITE) : C_DGRAY;
            uint16_t fg = exitSel ? C_BG : C_LGRAY;
            hband(Y_STATUS_BAR, H_STATUS_BAR, barCol);
            canvas.setTextSize(1);
            canvas.setTextColor(fg, barCol);
            canvas.setCursor(3, Y_STATUS_BAR + (H_STATUS_BAR - 8) / 2);
            canvas.print(exitSel ? "> EXIT" : "  EXIT");
            return;
        }
        case STATE_ANIMCOM:
            barCol = C_ANIMCOM;
            switch (ds.animState) {
                case ANIMCOM_STATE_RUN_AUTO:
                    snprintf(buf, sizeof(buf), "RS485:P%d@%d%%  BTN:MENU", ds.animPattern, ds.animShowIntensity);
                    break;
                case ANIMCOM_STATE_MANUAL:
                    snprintf(buf, sizeof(buf), "RS485:MANUAL  BTN:MENU");
                    break;
                default:
                    snprintf(buf, sizeof(buf), "RS485:IDLE  BTN:MENU");
                    break;
            }
            break;
        case STATE_TS_SPEED:
            barCol = C_VELOCITY;
            snprintf(buf, sizeof(buf), "Enc:spd  Btn:menu");
            break;
        case STATE_TS_POSITION:
            barCol = C_POSITION;
            snprintf(buf, sizeof(buf), "Enc:pos  Btn:menu");
            break;
        case STATE_TS_ANIMATION:
            barCol = C_ANIMCOM;
            snprintf(buf, sizeof(buf), "Spd:%d%%  Enc:adj  Btn:menu", ds.animShowIntensity);
            break;
        default:
            barCol = C_DGRAY;
            snprintf(buf, sizeof(buf), "BTN:MENU");
            break;
    }
    _colorBar(Y_STATUS_BAR, H_STATUS_BAR, barCol, buf);
}

void Display::begin() {
    SPI.setSCK(DISP_SCK_PIN);
    SPI.setTX(DISP_MOSI_PIN);
    SPI.begin();
    tft.initR(INITR_BLACKTAB);
    tft.setSPISpeed(DISP_SPI_FREQ);
    tft.setRotation(0);
    tft.fillScreen(C_BG);
    _ready = true;
}

void Display::drawMenu(uint8_t selectedIdx) {
    if (!_ready) return;

    struct Item { uint16_t color; const char* label; };

#ifdef TEST_STAND
    hband(0, MENU_HDR_H, C_HEADER);
    canvas.setTextSize(1);
    canvas.setTextColor(C_WHITE, C_HEADER);
    canvas.setCursor(4, (MENU_HDR_H - 8) / 2);
    canvas.print("TEST STAND");

    static const Item kItems[TS_NUM_MENU_ITEMS] = {
        { C_VELOCITY, "SPEED    " },
        { C_POSITION, "POSITION " },
        { C_ANIMCOM,  "ANIMATE  " },
    };

    for (uint8_t i = 0; i < TS_NUM_MENU_ITEMS; i++) {
        uint16_t iy  = MENU_ITEM_Y + i * TS_MENU_ITEM_H;
        bool     sel = (i == selectedIdx);
        uint16_t bg  = sel ? kItems[i].color : C_DGRAY;
        hband(iy, TS_MENU_ITEM_H, bg);
        uint16_t ty = iy + (TS_MENU_ITEM_H - 16) / 2;
        uint16_t fg = sel ? C_BG : C_WHITE;
        canvas.setTextSize(2);
        canvas.setTextColor(fg, bg);
        canvas.setCursor(4, ty);  canvas.print(sel ? ">" : " ");
        canvas.setCursor(22, ty); canvas.print(kItems[i].label);
    }
#else
    hband(0, MENU_HDR_H, C_HEADER);
    canvas.setTextSize(1);
    canvas.setTextColor(C_WHITE, C_HEADER);
    canvas.setCursor(4, (MENU_HDR_H - 8) / 2);
    canvas.print("QUAD-RC CONTROLLER");

    static const Item kItems[NUM_APP_STATES] = {
        { C_DISABLED, "DISABLED" },
        { C_VELOCITY, "MANUAL"   },
        { C_ANIMCOM,  "ANIMCOM"  },
        { C_MANUAL,   "CONFIG"   },
        { C_DIAG,     "DIAG"     },
    };

    for (uint8_t i = 0; i < NUM_APP_STATES; i++) {
        uint16_t iy  = MENU_ITEM_Y + i * MENU_ITEM_H;
        bool     sel = (i == selectedIdx);
        uint16_t bg  = sel ? kItems[i].color : C_DGRAY;
        hband(iy, MENU_ITEM_H, bg);
        uint16_t ty = iy + (MENU_ITEM_H - 16) / 2;
        uint16_t fg = sel ? C_BG : C_WHITE;
        canvas.setTextSize(2);
        canvas.setTextColor(fg, bg);
        canvas.setCursor(4, ty);  canvas.print(sel ? ">" : " ");
        canvas.setCursor(22, ty); canvas.print(kItems[i].label);
    }
#endif

    tft.drawRGBBitmap(0, 0, canvas.getBuffer(), SCR_W, SCR_H);
}

#ifdef TEST_STAND
static constexpr uint16_t TS_INPUT_BAR_Y  = 16;
static constexpr uint16_t TS_INPUT_BODY_Y = 28;
static constexpr uint16_t TS_INPUT_BODY_H = 36;
static constexpr uint16_t TS_INPUT_VAL_Y  = 30;
static constexpr uint16_t TS_INPUT_UNIT_Y = 56;
static constexpr uint16_t TS_DIV0_Y       = 64;
static constexpr uint16_t TS_MEAS_BAR_Y   = 66;
static constexpr uint16_t TS_DIV1_Y       = 110;
static constexpr uint16_t TS_EXTRA_Y      = 112;

void Display::_drawTsStatus(AppState state, const DisplayState& ds) {
    char buf[22];

    hband(Y_HDR, H_HDR, C_HEADER);
    canvas.setTextSize(1);
    canvas.setTextColor(C_WHITE, C_HEADER);
    canvas.setCursor(3, Y_HDR + (H_HDR - 8) / 2);
    switch (state) {
        case STATE_TS_SPEED:     canvas.print("TS SPEED      <MENU"); break;
        case STATE_TS_POSITION:  canvas.print("TS POSITION   <MENU"); break;
        default:                 canvas.print("TS ANIMATE    <MENU"); break;
    }

    uint16_t    inputColor;
    const char* inputBarLabel;
    char        inputNumBuf[6];

    switch (state) {
        case STATE_TS_SPEED:
            inputColor = C_VELOCITY; inputBarLabel = "TARGET SPEED";
            snprintf(inputNumBuf, sizeof(inputNumBuf), "%+.0f", ds.targetVel[0]);
            break;
        case STATE_TS_POSITION:
            inputColor = C_POSITION; inputBarLabel = "TARGET ANGLE";
            snprintf(inputNumBuf, sizeof(inputNumBuf), "%+.0f", ds.targetPos[0]);
            break;
        default:
            inputColor = C_ANIMCOM; inputBarLabel = "SWEEP SPEED";
            snprintf(inputNumBuf, sizeof(inputNumBuf), "%d%%", (int)ds.animShowIntensity);
            break;
    }

    _colorBar(TS_INPUT_BAR_Y, MO_BAR_H, inputColor, inputBarLabel);
    hband(TS_INPUT_BODY_Y, TS_INPUT_BODY_H, C_BG);
    canvas.setTextSize(3);
    canvas.setTextColor(C_WHITE, C_BG);
    canvas.setCursor(4, TS_INPUT_VAL_Y);
    canvas.print(inputNumBuf);
    canvas.setTextSize(1);
    canvas.setTextColor(C_LGRAY, C_BG);
    canvas.setCursor(4, TS_INPUT_UNIT_Y);
    if (state == STATE_TS_SPEED)         canvas.print("deg/s");
    else if (state == STATE_TS_POSITION) canvas.print("degrees");
    else { snprintf(buf, sizeof(buf), "= %.0f deg/s", (float)ds.animShowIntensity * 3.6f); canvas.print(buf); }

    hband(TS_DIV0_Y, H_DIV, C_DGRAY);

    const char* measLabel = (state == STATE_TS_SPEED) ? "MEASURED VEL" :
                            (state == STATE_TS_POSITION) ? "MEASURED POS" : "POSITION";
    _colorBar(TS_MEAS_BAR_Y, MO_BAR_H, C_DGRAY, measLabel);

    if (ds.encoderOffline[0]) {
        _txtAt(2, TS_MEAS_BAR_Y + MO_VAL_Y,   2, C_DISABLED, "RC FAULT");
        _txtAt(2, TS_MEAS_BAR_Y + MO_LINE1_Y, 1, C_DISABLED, "RoboClaw fault");
    } else {
        switch (state) {
            case STATE_TS_SPEED:
                snprintf(buf, sizeof(buf), "%+.1fd/s", ds.measVel[0]);
                _txtAt(2, TS_MEAS_BAR_Y + MO_VAL_Y,   2, C_WHITE, buf);
                snprintf(buf, sizeof(buf), "Abs: %+.1fdeg", ds.measPosAbs[0]);
                _txtAt(2, TS_MEAS_BAR_Y + MO_LINE1_Y, 1, C_LGRAY, buf);
                break;
            case STATE_TS_POSITION:
                snprintf(buf, sizeof(buf), "%+.1fdeg", ds.measPosAbs[0]);
                _txtAt(2, TS_MEAS_BAR_Y + MO_VAL_Y,   2, C_WHITE, buf);
                snprintf(buf, sizeof(buf), "Vel: %+.1fd/s", ds.measVel[0]);
                _txtAt(2, TS_MEAS_BAR_Y + MO_LINE1_Y, 1, C_LGRAY, buf);
                break;
            default:
                snprintf(buf, sizeof(buf), "%+.1fdeg", ds.measPosAbs[0]);
                _txtAt(2, TS_MEAS_BAR_Y + MO_VAL_Y,   2, C_WHITE, buf);
                snprintf(buf, sizeof(buf), "Target: %+.0fdeg", ds.targetPos[0]);
                _txtAt(2, TS_MEAS_BAR_Y + MO_LINE1_Y, 1, C_LGRAY, buf);
                break;
        }
    }
    _txtAt(2, TS_MEAS_BAR_Y + MO_LINE2_Y, 1, C_BG, "");

    hband(TS_DIV1_Y, H_DIV, C_DGRAY);
    hband(TS_EXTRA_Y, Y_STATUS_BAR - TS_EXTRA_Y, C_BG);

    switch (state) {
        case STATE_TS_SPEED:
            snprintf(buf, sizeof(buf), "Cmd: %+.1fd/s", ds.commandedVel[0]);
            _txtAt(2, TS_EXTRA_Y,     1, C_LGRAY, buf);
            snprintf(buf, sizeof(buf), "QPPS: %+d", (int)ds.duty[0]);
            _txtAt(2, TS_EXTRA_Y + 8, 1, C_LGRAY, buf);
            break;
        case STATE_TS_POSITION:
            snprintf(buf, sizeof(buf), "Err: %+.1fdeg", ds.posError[0]);
            _txtAt(2, TS_EXTRA_Y,     1, C_LGRAY, buf);
            snprintf(buf, sizeof(buf), "Vel: %+.1fd/s", ds.measVel[0]);
            _txtAt(2, TS_EXTRA_Y + 8, 1, C_LGRAY, buf);
            break;
        default:
            snprintf(buf, sizeof(buf), "Sweeping to %+.0fdeg", ds.targetPos[0]);
            _txtAt(2, TS_EXTRA_Y,     1, C_LGRAY, buf);
            snprintf(buf, sizeof(buf), "Vel: %+.1fd/s", ds.measVel[0]);
            _txtAt(2, TS_EXTRA_Y + 8, 1, C_LGRAY, buf);
            break;
    }

    _drawStatusBar(state, ds);
}
#endif

void Display::update(AppState state, const DisplayState& ds) {
    if (!_ready) return;

#ifdef TEST_STAND
    if (state == STATE_TS_SPEED || state == STATE_TS_POSITION || state == STATE_TS_ANIMATION) {
        _drawTsStatus(state, ds);
        tft.drawRGBBitmap(0, 0, canvas.getBuffer(), SCR_W, SCR_H);
        return;
    }
#endif

    hband(Y_HDR, H_HDR, C_HEADER);
    canvas.setTextSize(1);
    canvas.setTextColor(C_WHITE, C_HEADER);
    canvas.setCursor(3, Y_HDR + (H_HDR - 8) / 2);
    switch (state) {
        case STATE_DISABLED:     canvas.print("DISABLED      <MENU"); break;
        case STATE_MANUAL:       canvas.print("MANUAL        <MENU"); break;
        case STATE_ANIMCOM:      canvas.print("ANIMCOM       <MENU"); break;
        case STATE_CONFIG:       canvas.print("CONFIG        <MENU"); break;
        default:                 canvas.print("?             <MENU"); break;
    }

    _drawMotorSection(0, Y_M0, ds);
    hband(Y_DIV0, H_DIV, C_DGRAY);
    _drawMotorSection(1, Y_M1, ds);
    hband(Y_DIV1, H_DIV, C_DGRAY);

    _drawServoRow(0, Y_S0_BAR, ds);
    _drawServoRow(1, Y_S1_BAR, ds);

    _drawStatusBar(state, ds);

    tft.drawRGBBitmap(0, 0, canvas.getBuffer(), SCR_W, SCR_H);
}

static constexpr uint16_t CFG_HDR_H  = 16;
static constexpr uint16_t CFG_ITEM_H = 16;
static const char* const kMTypeLabels[3] = { "DTY%", "VEL ", "POS " };

void Display::drawConfig(const ConfigDisplayState& cfg) {
    if (!_ready) return;

    hband(0, CFG_HDR_H, C_HEADER);
    canvas.setTextSize(1);
    canvas.setTextColor(C_WHITE, C_HEADER);
    canvas.setCursor(3, (CFG_HDR_H - 8) / 2);
    canvas.print("CONFIG  Btn:edit/OK  ");

    static const char* const kLabels[NUM_CFG_ITEMS] = {
        "Station ID",
        "M0 Type   ",
        "M0 TravVel",
        "M0 MaxQPPS",
        "M1 Type   ",
        "M1 TravVel",
        "M1 MaxQPPS",
        ">>> SAVE  ",
        ">>> EXIT  ",
    };

    for (uint8_t i = 0; i < NUM_CFG_ITEMS; i++) {
        uint16_t iy  = CFG_HDR_H + i * CFG_ITEM_H;
        bool     sel = (i == cfg.selectedItem);
        bool     ed  = sel && cfg.editMode;
        uint16_t bg  = ed ? C_VELOCITY : sel ? C_DGRAY : C_BG;

        hband(iy, CFG_ITEM_H, bg);
        canvas.setTextSize(1);
        canvas.setTextColor(C_WHITE, bg);
        canvas.setCursor(2,  iy + (CFG_ITEM_H - 8) / 2); canvas.print(sel ? ">" : " ");
        canvas.setCursor(10, iy + (CFG_ITEM_H - 8) / 2); canvas.print(kLabels[i]);

        char val[10] = {};
        switch (i) {
            case 0: snprintf(val, sizeof(val), "0x%02X", cfg.nodeId); break;
            case 1: snprintf(val, sizeof(val), "%s", kMTypeLabels[cfg.mType[0] < 3 ? cfg.mType[0] : 0]); break;
            case 2: snprintf(val, sizeof(val), "%4.0f", cfg.travVel[0]);  break;
            case 3: snprintf(val, sizeof(val), "%4.0f", cfg.velLimit[0]); break;
            case 4: snprintf(val, sizeof(val), "%s", kMTypeLabels[cfg.mType[1] < 3 ? cfg.mType[1] : 0]); break;
            case 5: snprintf(val, sizeof(val), "%4.0f", cfg.travVel[1]);  break;
            case 6: snprintf(val, sizeof(val), "%4.0f", cfg.velLimit[1]); break;
            default: break;
        }
        canvas.setCursor(76, iy + (CFG_ITEM_H - 8) / 2);
        canvas.print(val);
    }

    tft.drawRGBBitmap(0, 0, canvas.getBuffer(), SCR_W, SCR_H);
}

static constexpr uint16_t DIAG_HDR_H  = 16;
static constexpr uint16_t DIAG_ROW_H  = 9;

static void diagSection(uint16_t y, const char* label) {
    canvas.setTextSize(1);
    canvas.setTextColor(C_DGRAY, C_BG);
    canvas.setCursor(1, y);
    canvas.print(label);
}

static void diagRow(uint16_t y, uint16_t fg, const char* text) {
    canvas.setTextSize(1);
    canvas.setTextColor(fg, C_BG);
    canvas.setCursor(6, y);
    canvas.print(text);
}

void Display::drawDiag(const DiagDisplayState& ds) {
    if (!_ready) return;
    char buf[24];

    hband(0, DIAG_HDR_H, C_HEADER);
    canvas.setTextSize(1);
    canvas.setTextColor(C_WHITE, C_HEADER);
    canvas.setCursor(3, (DIAG_HDR_H - 8) / 2);
    canvas.print("DIAGNOSTICS   <MENU");

    hband(DIAG_HDR_H, SCR_H - DIAG_HDR_H, C_BG);
    uint16_t y = DIAG_HDR_H + 1;

    diagSection(y, "ENDSTOPS (GPIO10/11)"); y += DIAG_ROW_H;
    for (uint8_t m = 0; m < NUM_MOTORS; m++) {
        snprintf(buf, sizeof(buf), "M%d: %s", m, ds.endstopTripped[m] ? "TRIPPED" : "clear");
        diagRow(y, ds.endstopTripped[m] ? C_FAULT : C_OK, buf); y += DIAG_ROW_H;
    }

    diagSection(y, "ENCODERS (via RoboClaw)"); y += DIAG_ROW_H;
    for (uint8_t m = 0; m < NUM_MOTORS; m++) {
        snprintf(buf, sizeof(buf), "M%d: %-7ld %.1fdeg", m, (long)ds.encCounts[m], ds.measPosAbs[m]);
        diagRow(y, C_WHITE, buf); y += DIAG_ROW_H;
    }

    diagSection(y, "ROBOCLAW SERIAL (GPIO8/9)"); y += DIAG_ROW_H;
    snprintf(buf, sizeof(buf), "Comms: M0:%s  M1:%s",
             ds.rcFault[0] ? "FAULT" : "OK", ds.rcFault[1] ? "FAULT" : "OK");
    diagRow(y, (ds.rcFault[0] || ds.rcFault[1]) ? C_FAULT : C_OK, buf); y += DIAG_ROW_H;

    if (ds.rcStatusValid) snprintf(buf, sizeof(buf), "Status: 0x%04X", ds.rcStatusReg);
    else                  snprintf(buf, sizeof(buf), "Status: READ FAIL");
    diagRow(y, ds.rcStatusValid && ds.rcStatusReg == 0 ? C_OK : C_FAULT, buf); y += DIAG_ROW_H;

    snprintf(buf, sizeof(buf), "Errors: %lu", (unsigned long)ds.rcErrorCount);
    diagRow(y, ds.rcErrorCount == 0 ? C_LGRAY : C_FAULT, buf); y += DIAG_ROW_H;

    if (ds.rcBattValid) snprintf(buf, sizeof(buf), "Batt: %.1fV", ds.rcBattMv / 1000.0f);
    else                snprintf(buf, sizeof(buf), "Batt: READ FAIL");
    diagRow(y, ds.rcBattValid ? C_LGRAY : C_FAULT, buf); y += DIAG_ROW_H;

    diagSection(y, "ANIMCOM RS485 (GPIO15-17)"); y += DIAG_ROW_H;
    snprintf(buf, sizeof(buf), "Link: %s  Node:0x%02X", ds.animLinked ? "UP" : "DOWN", ds.animNodeId);
    diagRow(y, ds.animLinked ? C_OK : C_FAULT, buf); y += DIAG_ROW_H;

    snprintf(buf, sizeof(buf), "Rx:%-6lu Crc:%-4lu Gap:%lu",
             (unsigned long)ds.animRxFrames, (unsigned long)ds.animCrcErrors, (unsigned long)ds.animGapCount);
    diagRow(y, C_LGRAY, buf); y += DIAG_ROW_H;

    tft.drawRGBBitmap(0, 0, canvas.getBuffer(), SCR_W, SCR_H);
}
