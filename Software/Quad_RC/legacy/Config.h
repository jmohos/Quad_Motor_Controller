#pragma once
// =============================================================================
//  Config.h — RP2040 Quad-RC Motor Controller (RoboClaw variant)
//
//  *** REQUIRES BOARD REV V2 ***
//  This pinout (RoboClaw serial on GPIO8/9, single endstop per motor on
//  GPIO10/11, RoboClaw enable line on GPIO28) matches the V2 schematic only.
//  Do NOT flash this onto a V1 board — GPIO4/5 and GPIO9/11 are wired
//  differently there and this pinout will not work.
//
//  Hardware differences from Wiper_Servo_Motor variant:
//    Motor driver  : RoboClaw 2x30A via UART1 Packet Serial (hardware UART1,
//                    native TX/RX pins — no level-shift-direction workarounds)
//    Encoders      : Quadrature encoders wired directly into RoboClaw
//                    (RP2040 reads position/velocity back from RoboClaw)
//    Endstops      : Single switch per motor, dual-wired — RP2040 GPIO
//                    (homing state machine) AND RoboClaw S3/S4 (immediate
//                    hardware stop). The far-end (End-B) switch from the V1
//                    design has been removed to free GPIO for RoboClaw serial.
//    Enable line   : Dedicated RoboClaw enable output, GPIO28, 3.3V logic,
//                    MCU-driven. HIGH = motion enabled, LOW = disabled.
//                    New in V2 — not present on V1.
//    RS485 #2      : Second RS485 connector wired in parallel with J1 A/B
//                    (single transceiver, two physical ports for daisy-chaining)
//
//  Unchanged from Wiper_Servo_Motor:
//    AnimCom RS485 : UART0, 115200 baud, RS485 slave
//    Local UI      : Rotary encoder + ST7735S TFT display (SPI0)
//    RC Servos     : GPIO26/27
//    Status LED    : on-module LED (LED_BUILTIN), not a routable GPIO
// =============================================================================
#include <Arduino.h>

// ---------------------------------------------------------------------------
// RoboClaw 2x30A — UART1 Packet Serial interface (board rev V2 pinout)
//   TX = GPIO8  (MCU_TX_RC_RX) → RoboClaw S1 (RoboClaw's RX pin)
//   RX = GPIO9  (MCU_RX_RC_TX) ← RoboClaw S2 (RoboClaw's TX pin)
//
//   The RoboClaw's serial port is native 3.3V logic in both directions on
//   this hardware — NO level shifting is needed on TX or RX.
//
//   GPIO8/GPIO9 are the RP2040's native hardware UART1 TX/RX pins, so this
//   runs on the real UART1 peripheral (Serial2) — no PIO software serial
//   needed.
//
//   RoboClaw must be configured in Motion Studio to match ROBOCLAW_BAUD
//   (115200) — the RoboClaw factory default of 38400 will NOT work as-is.
//
//   ROBOCLAW_ADDR: default packet serial address 0x80 (128).
//   If multiple RoboClaw units are on a shared serial bus, assign unique
//   addresses via Motion Studio and store per-unit address in NVM.
// ---------------------------------------------------------------------------
#define ROBOCLAW_TX_PIN    8
#define ROBOCLAW_RX_PIN    9
#define ROBOCLAW_BAUD      115200
#define ROBOCLAW_ADDR      0x80   // default RoboClaw packet serial address
#define ROBOCLAW_TIMEOUT   10     // ms to wait for response bytes

#define NUM_MOTORS         2

// ---------------------------------------------------------------------------
// RoboClaw enable line (board rev V2 — new, not present on V1)
//   MCU-driven OUTPUT, native 3.3V logic — no level shifting needed.
//   HIGH = motion enabled, LOW = motion disabled.
//   Firmware drives this HIGH only while there should actually be motion:
//   STATE_MANUAL with a motor selected AND actively being jogged
//   (g_manualEdit true), or STATE_ANIMCOM with animState RUN_AUTO or
//   MANUAL. LOW otherwise — including the manual menu with nothing
//   selected/running, STATE_DISABLED, STATE_CONFIG, and AnimCom STOP.
//   See controlLoop() in main.cpp.
// ---------------------------------------------------------------------------
#define ROBOCLAW_ESTOP_PIN  28

// ---------------------------------------------------------------------------
// Endstop switches — active-low, configured INPUT_PULLUP
//   Board rev V2: ONE switch per motor (the V1 far-end/End-B switch has
//   been removed). Far-end protection now relies on this homing switch plus
//   firmware travel-range tracking from encoder position.
//
//  DUAL WIRING STRATEGY:
//    Each endstop switch is connected to BOTH an RP2040 GPIO AND the
//    corresponding RoboClaw S-pin (S3 for M0, S4 for M1).
//
//    RoboClaw side (hardware immediate stop):
//      Configure S3 as M1 forward limit in Motion Studio.
//      Configure S4 as M2 forward limit in Motion Studio.
//      When the switch opens/closes (active-low = normally-closed wiring),
//      RoboClaw immediately stops that motor in hardware — zero software latency.
//
//    RP2040 side (homing state machine):
//      The RP2040 reads the same switch through its GPIO to know when the
//      endstop has been reached, so it can stop commanding velocity and
//      proceed to the backoff/zeroing steps.
//
//    Wiring: Each switch has three connections:
//      1. GND (common)
//      2. RP2040 GPIOx  (INPUT_PULLUP — reads LOW when switch triggers)
//      3. RoboClaw Sx   (configure as active-low limit in Motion Studio)
// ---------------------------------------------------------------------------
#define ENDSTOP_M0_PIN   10    // Motor 0 — homing/limit switch (connected to RoboClaw S3)
#define ENDSTOP_M1_PIN   11    // Motor 1 — homing/limit switch (connected to RoboClaw S4)

// ---------------------------------------------------------------------------
// AnimCom RS485 serial interface (UART0, RS485 transceiver)
//   Identical to Wiper_Servo_Motor variant — same pins, same protocol.
//   DE driven LOW = receive-only slave.
//
//   J1 and J2 are two physical connectors wired to the same A/B/GND bus.
//   J2 allows daisy-chaining to the next node without a T-tap adapter.
//   Only one RS485 transceiver chip is needed; both connectors share it.
// ---------------------------------------------------------------------------
#define RS485_DE_PIN  15
#define RS485_TX_PIN  16
#define RS485_RX_PIN  17
#define RS485_BAUD   115200

// Default RS485 node ID — change per unit via "nodeid" console command + save.
#define NODE_ID      0x03

// ---------------------------------------------------------------------------
// Local UI — rotary encoder + pushbutton (identical to Wiper_Servo_Motor)
// ---------------------------------------------------------------------------
#define ENC_CLK_PIN   12
#define ENC_DT_PIN    13
#define ENC_SW_PIN    14

// ---------------------------------------------------------------------------
// Local UI — SPI TFT display (SPI0, identical to Wiper_Servo_Motor)
// ---------------------------------------------------------------------------
#define DISP_SCK_PIN    18
#define DISP_MOSI_PIN   19
#define DISP_DC_PIN     20
#define DISP_CS_PIN     21
#define DISP_RST_PIN    22
#define DISP_SPI_FREQ   8000000UL

// ---------------------------------------------------------------------------
// Safety watchdog — coast all motors if no AnimCom frame in this window.
// ---------------------------------------------------------------------------
#define WATCHDOG_TIMEOUT_MS  5000

// ---------------------------------------------------------------------------
// Status LED
// ---------------------------------------------------------------------------
#define STATUS_LED_PIN  LED_BUILTIN

// ---------------------------------------------------------------------------
// RC Servo outputs — standard 50 Hz PWM (identical to Wiper_Servo_Motor)
// ---------------------------------------------------------------------------
#define SERVO_0_PIN  26
#define SERVO_1_PIN  27
#define NUM_SERVOS   2

// ---------------------------------------------------------------------------
// Control loop timing
// ---------------------------------------------------------------------------
#define CTRL_LOOP_PERIOD_MS  5    // 200 Hz control loop

// ---------------------------------------------------------------------------
// GPIO0-3: BTS7960 PWM (BTS7960 mode only — unused in RoboClaw builds, but
//          permanently reserved so the same board layout supports both).
//          Level shifted 3.3V -> 5V on the schematic for more robust signal
//          margins into the BTS7960 driver inputs.
// GPIO4-7: AS5600 I2C encoders (BTS7960 mode only, same reservation). Native
//          3.3V logic, no level shifting.
// GPIO28 note: shared with ROBOCLAW_ESTOP_PIN above — no longer a free pin
//          on board rev V2 (it was the spare/ADC-capable pin on V1).
// ---------------------------------------------------------------------------
