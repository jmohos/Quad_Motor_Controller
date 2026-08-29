# Quad-RC — Unified Pin Configuration (BTS7960 + RoboClaw dual-build)

**Board rev: V2.** This pinout requires the V2 schematic/PCB revision. It is
**not** compatible with V1 boards — RoboClaw serial, the endstops, and the
new RoboClaw enable line all move to different GPIOs.

**MCU:** Raspberry Pi Pico (RP2040). Only GPIO0–22 and GPIO26–28 are available
on the module's header/castellated pins. GPIO23 (SMPS mode), GPIO24 (VBUS
sense), GPIO25 (onboard LED), and GPIO29 (VSYS/3 sense) are wired internally
on the Pico module itself and are not available to the carrier board.

**Board strategy:** one PCB, both driver stacks (BTS7960+AS5600 and RoboClaw)
are populated simultaneously. No GPIO is time-shared between the two modes —
each pin has exactly one permanent function regardless of which driver stack
is actually in use on a given unit.

---

## 1. Full pin table (board rev V2)

| GPIO | Function | Direction (at Pico) | Voltage domain | Level shift needed? | Mode | Notes |
|---|---|---|---|---|---|---|
| 0 | MOT1_PWM1 (BTS7960 IN1) | Output | 3.3 V → 5 V | **Yes**, 3.3→5 V | BTS only | PWM slice 0A. Shifted for more robust signal margins into the BTS7960 driver. |
| 1 | MOT1_PWM2 (BTS7960 IN2) | Output | 3.3 V → 5 V | **Yes**, 3.3→5 V | BTS only | PWM slice 0B |
| 2 | MOT2_PWM1 (BTS7960 IN1) | Output | 3.3 V → 5 V | **Yes**, 3.3→5 V | BTS only | PWM slice 1A |
| 3 | MOT2_PWM2 (BTS7960 IN2) | Output | 3.3 V → 5 V | **Yes**, 3.3→5 V | BTS only | PWM slice 1B |
| 4 | MOT1_ENCODER_SDA (I2C0) | Bidir | 3.3 V | No | BTS only | Native I2C0 SDA pin |
| 5 | MOT1_ENCODER_SCL (I2C0) | Output | 3.3 V | No | BTS only | Native I2C0 SCL pin |
| 6 | MOT2_ENCODER_SDA (I2C1) | Bidir | 3.3 V | No | BTS only | Native I2C1 SDA pin |
| 7 | MOT2_ENCODER_SCL (I2C1) | Output | 3.3 V | No | BTS only | Native I2C1 SCL pin |
| 8 | MCU_TX_RC_RX — RoboClaw serial TX | Output | 3.3 V | No | RoboClaw only | Native hardware UART1 TX pin. Feeds RoboClaw S1 (RX). RoboClaw's serial port is native 3.3V logic — no buffer needed on this line. |
| 9 | MCU_RX_RC_TX — RoboClaw serial RX | Input | 3.3 V | No | RoboClaw only | Native hardware UART1 RX pin. Fed by RoboClaw S2 (TX). Native 3.3V logic — no buffer needed. |
| 10 | RoboClaw Motor 1 endstop | Input | 3.3 V (5 V node?) | **TBD — see §3** | Shared | Dual-wired in parallel to RoboClaw S3 |
| 11 | RoboClaw Motor 2 endstop | Input | 3.3 V (5 V node?) | **TBD — see §3** | Shared | Dual-wired in parallel to RoboClaw S4 |
| 12 | UI Encoder A | Input | 3.3 V | No | Shared | |
| 13 | UI Encoder B | Input | 3.3 V | No | Shared | |
| 14 | UI Button | Input | 3.3 V | No | Shared | |
| 15 | RS485_DE | Output | 3.3 V | No | Shared | |
| 16 | RS485_TX (UART0) | Output | 3.3 V | No | Shared | Native UART0 TX pin |
| 17 | RS485_RX (UART0) | Input | 3.3 V | No | Shared | Native UART0 RX pin |
| 18 | DISPLAY_SCK | Output | 3.3 V | No | Shared | Native SPI0 SCK pin |
| 19 | DISPLAY_MOSI | Output | 3.3 V | No | Shared | Native SPI0 TX pin |
| 20 | DISPLAY_DC | Output | 3.3 V | No | Shared | Plain GPIO |
| 21 | DISPLAY_CS | Output | 3.3 V | No | Shared | Plain GPIO |
| 22 | DISPLAY_RST | Output | 3.3 V | No | Shared | Plain GPIO |
| — | Status LED | — | — | No | Shared | On-module LED, not a routable carrier-board signal |
| 26 | SERVO1_PWM | Output | 3.3 V | No | Shared | PWM slice 5A |
| 27 | SERVO2_PWM | Output | 3.3 V | No | Shared | PWM slice 5B |
| 28 | RoboClaw enable line | **Output** (MCU-driven) | 3.3 V | No | RoboClaw only | New in V2. HIGH = motion enabled, LOW = disabled. Native 3.3V logic, no shifting. Was the spare/ADC-capable pin in the V1 plan — no longer available as a future analog spare. |

**Removed vs. the earlier V1-era proposal:** End-B (far-end) endstop input on
both motors. Far-end protection relies on the remaining homing switch
(End-A) plus firmware travel-range tracking from commanded position.

---

## 2. RoboClaw serial — native hardware UART1

GPIO8 and GPIO9 are the RP2040's native hardware UART1 TX/RX pins, so
`MCU_TX_RC_RX`/`MCU_RX_RC_TX` map directly onto `Serial2` in arduino-pico —
no PIO software serial needed. The RoboClaw's serial interface is native
3.3V logic in both directions on this hardware, so **no level shifting is
required** on either line. Baud rate is **115200** (the RoboClaw's
factory-default 38400 must be changed to match in Motion Studio, along with
address 0x80 and the S3/S4 limit-switch configuration).

---

## 3. RoboClaw enable line (GPIO28)

New in board rev V2. This is an MCU-driven **output**, not an input — the
Pico actively drives it based on firmware state, rather than reading an
external switch:

- **HIGH (3.3 V) = motion enabled**
- **LOW (GND) = motion disabled**

Firmware (`controlLoop()` in `main.cpp`) drives this line HIGH only while
there should actually be motion, and LOW otherwise:

| App state | Enable line |
|---|---|
| `STATE_MANUAL`, motor/servo selected AND actively being jogged (`g_manualEdit` true) | HIGH |
| `STATE_MANUAL`, scrolling the selection menu with nothing selected/running (`g_manualEdit` false) | **LOW** |
| `STATE_ANIMCOM` + `ANIMCOM_STATE_RUN_AUTO` | HIGH |
| `STATE_ANIMCOM` + `ANIMCOM_STATE_MANUAL` | HIGH |
| `STATE_ANIMCOM` + `ANIMCOM_STATE_STOP` | LOW |
| `STATE_DISABLED` | LOW |
| `STATE_CONFIG` | LOW |

The `STATE_MANUAL` case is deliberately split: just being in the manual menu
isn't a movement state by itself — motion is only enabled once the user has
selected a motor/servo and pressed the button to enter live-jog (edit) mode.

Native 3.3V logic on both the Pico and RoboClaw sides — no level shifting
needed on this signal.

---

## 4. Level-shifting summary

| Signal | Direction | Level shift needed? | Notes |
|---|---|---|---|
| BTS7960 PWM (GPIO0-3) | 3.3 V → 5 V | **Yes** | Shifted for more robust signal margins into the BTS7960 driver inputs (BTS mode only). |
| RoboClaw serial TX/RX (GPIO8/9) | 3.3 V both ends | No | RoboClaw's serial port is native 3.3V logic in both directions on this hardware. |
| RoboClaw enable line (GPIO28) | 3.3 V both ends | No | MCU-driven output, native 3.3V logic. |
| Endstops (RoboClaw S3/S4 → GPIO10/GPIO11) | Possibly 5 V → 3.3 V | **TBD — open, see below** | The switch node is pulled up to 5 V by the RoboClaw's internal S-pin pullup; whether that needs an active buffer or a simple series resistor is still unresolved. |
| AS5600 I2C, RS485, rotary encoder, display, servos | 3.3 V both ends | No | |

### Open item — endstop level-shift direction (carried over, unresolved)

The RoboClaw S3/S4 endstop node is pulled up to 5 V on the RoboClaw side, so
the signal needs to come *down* to a safe 3.3 V level for the Pico GPIO.
Resolve by either:

- Routing the endstop through a 5 V→3.3 V buffer (e.g. 74LVC245), or
- Using the original design notes' simpler series-resistor approach
  (10 kΩ in series with the GPIO, relying on the RP2040's input protection
  diodes), if a full buffer isn't wanted for this signal.

