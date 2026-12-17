#pragma once
// =============================================================================
//  Board.h — Quad Motor Controller board definitions (Quad RC V2 + Quad V1)
//
//  THE single authority for pins, buses, and rates. No other file may name a
//  GPIO number. Sources: Hardware/Kicad/Quad_RC (Quad RC V2) and the Quad V1 schematic.
//
//  Both board personalities (Roboclaw / BTS7960) are wired to the same PCB;
//  which pins are actually driven is decided at runtime from NVM settings.
// =============================================================================
#include <Arduino.h>

namespace Board {

// --- High-power motor channels ----------------------------------------------
constexpr uint8_t NUM_MOTORS = 2;   // M1/M2: Roboclaw or BTS7960
constexpr uint8_t NUM_SERVOS = 2;   // M3/M4: RC hobby servos

// --- BTS7960 PWM (BTS config only; level-shifted 3.3->5 V, pulldowns) --------
//     Two PWMs per motor: [fwd, rev] drive intensity + direction.
constexpr uint8_t BTS_PWM_FWD[NUM_MOTORS] = {0, 2};   // MOT1_PWM1, MOT2_PWM1
constexpr uint8_t BTS_PWM_REV[NUM_MOTORS] = {1, 3};   // MOT1_PWM2, MOT2_PWM2
constexpr uint32_t BTS_PWM_FREQ_HZ = 20000;           // above audible

// --- AS5600 magnetic encoders (BTS config only) ------------------------------
//     One encoder per dedicated I2C bus (AS5600 has a fixed I2C address).
//     Motor 1 -> I2C0 (Wire), Motor 2 -> I2C1 (Wire1).
constexpr uint8_t AS5600_SDA[NUM_MOTORS] = {4, 6};
constexpr uint8_t AS5600_SCL[NUM_MOTORS] = {5, 7};
constexpr uint32_t AS5600_I2C_HZ = 400000;

// --- Roboclaw packet serial (Roboclaw config only) ---------------------------
//     UART1 (Serial2 on earlephilhower core), 3.3 V native, no level shift.
constexpr uint8_t  ROBOCLAW_TX = 8;    // -> Roboclaw S1 (its RX)
constexpr uint8_t  ROBOCLAW_RX = 9;    // <- Roboclaw S2 (its TX)
constexpr uint32_t ROBOCLAW_BAUD = 115200;  // Roboclaw must be provisioned to match
constexpr uint8_t  ROBOCLAW_DEFAULT_ADDR = 0x80;
// Reply timeout is deliberately shorter than the 5 ms control tick so one
// failed transaction can't cascade into loop overruns.
constexpr uint32_t ROBOCLAW_REPLY_TIMEOUT_MS = 4;
// Idle line held after the UART starts, before the first packet, so the
// Roboclaw abandons anything half-received before a reboot (gentle start).
constexpr uint32_t ROBOCLAW_START_QUIET_MS = 50;

// --- Roboclaw E-stop output --------------------------------------------------
//     LOW halts all Roboclaw motion (function must be enabled in Motion
//     Studio). Firmware boots with this LOW and raises it only in states that
//     legitimately command motion. Owned by system/StateMachine — drivers and
//     screens never touch it.
constexpr uint8_t ESTOP_OUT = 28;
constexpr bool    ESTOP_HALT_LEVEL = LOW;

// --- Endstop inputs ----------------------------------------------------------
//     Normally-open switches to GND, pulled up on the board; LOW = triggered.
//     The pins differ by board model - use endstopPin(m), never these tables
//     directly.
//
//     Quad RC V2: one switch per motor. The same switch also feeds the Roboclaw
//     hardware limit inputs (S4 = motor 1, S5 = motor 2; S3 carries the
//     E-stop line).
//     Quad V1: two switches per motor, A (home end) and B (far end), 10k
//     pull-ups; GPIO8/9 are motor 1's, so the Roboclaw UART must never start.
constexpr uint8_t ENDSTOP_RCV2[NUM_MOTORS] = {10, 11};
constexpr uint8_t ENDSTOP_V1_A[NUM_MOTORS] = {8, 10};
constexpr uint8_t ENDSTOP_V1_B[NUM_MOTORS] = {9, 11};
constexpr uint8_t PIN_NONE = 0xFF;

// --- Board model ---------------------------------------------------------------
//     One firmware image runs on both carrier boards (same Pico, mostly the
//     same pins - see docs/board_revisions.md):
//       QUAD_RC_V2 - Quad RC V2: BTS7960 and Roboclaw stacks both fitted
//       QUAD_V1    - the original Quad V1 board (2026_Quad_Motor_Controller
//                    project): BTS7960 + AS5600 only, no Roboclaw,
//                    isolated opto RS485, 4 endstop inputs
//     Identified at boot by BOARD_ID_PIN (GPIO28): on the Quad RC V2 it is the
//     Roboclaw E-stop line with ~3.2k to GND; on the Quad V1 it is not
//     connected, so it follows the Pico's own pull-up. The 'board' setting
//     can force a model; AUTO (the default) uses the probe.
enum class BoardModel : uint8_t { AUTO = 0, QUAD_RC_V2 = 1, QUAD_V1 = 2 };   // NVM: append only
constexpr uint8_t BOARD_ID_PIN = 28;

void       probe();                        // first thing in setup(), before ESTOP_OUT is driven
void       resolve(uint8_t configured);    // once, after Settings load; fixed until reboot
BoardModel detected();                     // what the probe found
BoardModel model();                        // what this boot runs as
uint8_t    probeBits();                    // bit0 = read with pull-up, bit1 = with pull-down
const char* modelName(BoardModel m);
inline bool hasRoboclaw() { return model() == BoardModel::QUAD_RC_V2; }
inline uint8_t endstopPin(uint8_t m) {
    return model() == BoardModel::QUAD_V1 ? ENDSTOP_V1_A[m] : ENDSTOP_RCV2[m];
}
inline uint8_t endstopFarPin(uint8_t m) {          // far-end (B) switch, Quad V1 only
    return model() == BoardModel::QUAD_V1 ? ENDSTOP_V1_B[m] : PIN_NONE;
}

// --- Local UI: rotary encoder + pushbutton -----------------------------------
constexpr uint8_t KNOB_A   = 12;
constexpr uint8_t KNOB_B   = 13;
constexpr uint8_t KNOB_BTN = 14;   // LOW = pressed

// --- AnimCom RS485 (UART0, isolated transceiver, half duplex slave) ----------
constexpr uint8_t  RS485_DE = 15;   // HIGH = drive bus (replies only); LOW = listen
constexpr uint8_t  RS485_TX = 16;   // also SPI0's default MISO - see Tft::begin()
constexpr uint8_t  RS485_RX = 17;
constexpr uint32_t RS485_BAUD = 115200;

// --- TFT display: ST7735S 128x160, SPI0, write-only --------------------------
constexpr uint8_t  TFT_SCK  = 18;
constexpr uint8_t  TFT_MOSI = 19;
constexpr uint8_t  TFT_DC   = 20;
constexpr uint8_t  TFT_CS   = 21;
constexpr uint8_t  TFT_RST  = 22;
constexpr uint32_t TFT_SPI_HZ = 8000000;
constexpr uint16_t TFT_W = 128;
constexpr uint16_t TFT_H = 160;

// --- RC servo outputs (50 Hz hobby PWM) --------------------------------------
constexpr uint8_t SERVO[NUM_SERVOS] = {26, 27};

// --- Status LED --------------------------------------------------------------
constexpr uint8_t STATUS_LED = LED_BUILTIN;

// --- Timing ------------------------------------------------------------------
constexpr uint32_t CONTROL_PERIOD_MS = 5;      // 200 Hz control loop (core 1)
constexpr uint32_t UI_PERIOD_MS      = 50;     // 20 Hz display refresh (core 0)
constexpr uint32_t ANIMCOM_SILENCE_TIMEOUT_MS = 5000;  // master gone -> OFFLINE_LOCAL

} // namespace Board
