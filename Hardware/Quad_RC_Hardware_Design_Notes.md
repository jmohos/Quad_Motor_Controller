# Quad-RC Hardware Design Notes

**Project:** 2026 Quad Motor Controller — RoboClaw Variant (Quad-RC)
**Compared against:** 2026_Quad_Motor_Controller (BTS7960 + AS5600 variant)
**Target MCU:** Raspberry Pi Pico (RP2040)
**Target motor driver:** BasicMicro RoboClaw 2x30A
**Motor supply:** 12 VDC or 24 VDC

> **BOARD REV V2 NOTICE:** The pin assignment table below (§2) and the
> RoboClaw UART pin/baud details in §3 describe the **original V1** layout
> and are superseded on board rev V2. For the current, authoritative pinout
> (RoboClaw serial on GPIO8/9 at 115200 baud, single endstop per motor on
> GPIO10/11, new RoboClaw e-stop on GPIO28) see
> `Quad_RC_Pin_Configuration.md` in this same folder. This document is kept
> for the V1 power/RS485/mechanical design rationale, which is unchanged.

---

## Table of Contents

1. [What Changed vs. the BTS7960 Variant](#1-what-changed-vs-the-bts7960-variant)
2. [RP2040 Pin Assignment](#2-rp2040-pin-assignment)
3. [RoboClaw Interface — UART and Logic Levels](#3-roboclaw-interface--uart-and-logic-levels)
4. [Endstop Wiring — Dual Connection to RP2040 and RoboClaw](#4-endstop-wiring--dual-connection-to-rp2040-and-roboclaw)
5. [Quadrature Encoder Connections and Pullups](#5-quadrature-encoder-connections-and-pullups)
6. [RS485 Bus — Termination Jumper and Second Connector](#6-rs485-bus--termination-jumper-and-second-connector)
7. [Power Architecture for 12 / 24 VDC Input](#7-power-architecture-for-12--24-vdc-input)
8. [PCB Integration Suggestions](#8-pcb-integration-suggestions)

---

## 1. What Changed vs. the BTS7960 Variant

### Removed


| Component                                  | Notes                                                        |
| ------------------------------------------ | ------------------------------------------------------------ |
| 2× BTS7960 H-bridge driver modules        | Replaced by the RoboClaw 2x30A integrated H-bridge           |
| 2× AS5600 magnetic encoder PCBs           | Replaced by quadrature encoders wired directly into RoboClaw |
| 2× diametrically-magnetised shaft magnets | Required by AS5600; no longer needed                         |
| I2C wiring to encoder boards               | AS5600 used I2C on GPIO4-7; those pins are now UART          |

### Added


| Component                                 | Notes                                                             |
| ----------------------------------------- | ----------------------------------------------------------------- |
| RoboClaw 2x30A                            | Handles both motors, built-in quadrature decoder and velocity PID |
| 2× quadrature encoders (one per motor)   | Wired to RoboClaw, NOT to RP2040                                  |
| 3.3 V → 5 V level shifter (RX line only) | RoboClaw UART TX is 5 V logic; RP2040 GPIO is not 5 V tolerant    |
| Second RS485 connector (J2)               | Parallel to J1 on same A/B/GND bus; enables daisy-chain           |
| RS485 120 Ω termination jumper           | Solder-bridge or 2-pin header to enable/disable bus termination   |
| Buck converter 12/24 V → 5 V             | Powers logic rail; motor power goes directly to RoboClaw          |
| Reverse-polarity protection MOSFET        | P-channel on motor supply positive rail                           |
| TVS diode on power input                  | Clamps inductive transients from motors                           |
| Bulk input capacitors                     | Stabilises motor power rail during current spikes                 |

---

## 2. RP2040 Pin Assignment

> **Superseded on board rev V2** — see `Quad_RC_Pin_Configuration.md`. Table
> below reflects the original V1 layout only.

All GPIO are 3.3 V logic. The RP2040 is **not** 5 V tolerant on any GPIO.


| GPIO | Function     | Direction | Signal Level     | Notes                                                             |
| ---- | ------------ | --------- | ---------------- | ----------------------------------------------------------------- |
| 0    | —           | —        | —               | **Freed** (was BTS7960 M0 RPWM)                                   |
| 1    | —           | —        | —               | **Freed** (was BTS7960 M0 LPWM)                                   |
| 2    | —           | —        | —               | **Freed** (was BTS7960 M1 RPWM)                                   |
| 3    | —           | —        | —               | **Freed** (was BTS7960 M1 LPWM)                                   |
| 4    | ROBOCLAW_TX  | Output    | 3.3 V            | UART1 TX → RoboClaw S1. 3.3 V high is accepted by RoboClaw       |
| 5    | ROBOCLAW_RX  | Input     | **5 V → 3.3 V** | UART1 RX ← RoboClaw S2.**Requires level shift — see Section 3** |
| 6    | —           | —        | —               | **Freed** (was AS5600 I2C1 SDA)                                   |
| 7    | —           | —        | —               | **Freed** (was AS5600 I2C1 SCL)                                   |
| 8    | ENDSTOP_M0_A | Input     | 3.3 V            | M0 homing endstop — also wired to RoboClaw S3                    |
| 9    | ENDSTOP_M0_B | Input     | 3.3 V            | M0 far-end endstop — RP2040 only                                 |
| 10   | ENDSTOP_M1_A | Input     | 3.3 V            | M1 homing endstop — also wired to RoboClaw S4                    |
| 11   | ENDSTOP_M1_B | Input     | 3.3 V            | M1 far-end endstop — RP2040 only                                 |
| 12   | ENC_CLK      | Input     | 3.3 V            | Rotary encoder clock (local UI)                                   |
| 13   | ENC_DT       | Input     | 3.3 V            | Rotary encoder data (local UI)                                    |
| 14   | ENC_SW       | Input     | 3.3 V            | Rotary encoder pushbutton (local UI)                              |
| 15   | RS485_DE     | Output    | 3.3 V            | RS485 transceiver driver enable (active HIGH)                     |
| 16   | RS485_TX     | Output    | 3.3 V            | UART0 TX → RS485 transceiver DI                                  |
| 17   | RS485_RX     | Input     | 3.3 V            | UART0 RX ← RS485 transceiver RO                                  |
| 18   | SPI_SCK      | Output    | 3.3 V            | TFT display SPI clock                                             |
| 19   | SPI_MOSI     | Output    | 3.3 V            | TFT display SPI data                                              |
| 20   | TFT_DC       | Output    | 3.3 V            | TFT data/command select                                           |
| 21   | TFT_CS       | Output    | 3.3 V            | TFT chip select (active LOW)                                      |
| 22   | TFT_RST      | Output    | 3.3 V            | TFT reset (active LOW)                                            |
| 25   | STATUS_LED   | Output    | 3.3 V            | Onboard LED                                                       |
| 26   | SERVO_0      | Output    | 3.3 V            | RC servo 0 — 50 Hz PWM, 1-2 ms pulse                             |
| 27   | SERVO_1      | Output    | 3.3 V            | RC servo 1 — 50 Hz PWM, 1-2 ms pulse                             |

GPIO 0-3 and 6-7 are freed by removing the BTS7960 and AS5600. These may be routed to test points or a spare header on the PCB.

---

## 3. RoboClaw Interface — UART and Logic Levels

> **Superseded on board rev V2** — pins are now GPIO8 (TX) / GPIO9 (RX) at
> 115200 baud, using the RP2040's native hardware UART1. See
> `Quad_RC_Pin_Configuration.md`. The 5V/3.3V logic-level-mismatch discussion
> below no longer applies on V2 hardware: the RoboClaw's serial interface on
> this board is native 3.3V logic in both directions, so **no level
> shifting, resistor divider, or buffer chip is needed on TX or RX at all.**

### Communication Parameters


| Parameter         | Value                           |
| ----------------- | ------------------------------- |
| Protocol          | BasicMicro Packet Serial        |
| Baud rate         | 38400                           |
| Address           | 0x80 (default)                  |
| RP2040 peripheral | UART1 (Serial2 in arduino-pico) |
| TX pin            | GPIO4                           |
| RX pin            | GPIO5                           |

### Logic Level Mismatch

The RoboClaw 2x30A uses **5 V logic** on its serial I/O pins.

**GPIO4 → RoboClaw S1 (TX from RP2040):**
The RP2040 drives 3.3 V logic. The RoboClaw PIC-based logic interprets anything above ~2.0 V as a HIGH. No level shifter is required on this line.

**RoboClaw S2 → GPIO5 (RX to RP2040):**
The RoboClaw transmits at 5 V logic. The RP2040 GPIO maximum input is 3.3 V — **5 V will damage the chip**. A resistor voltage divider is the simplest solution:

```
RoboClaw S2 ──┬── 1 kΩ ──┬── GPIO5 (RP2040)
              │           │
             GND        2 kΩ
                          │
                         GND
```

Output voltage at GPIO5: 5 V × 2000 / (1000 + 2000) = **3.33 V** — within spec.
At 38400 baud the RC time constant of the divider (driving GPIO5 input capacitance ~5 pF) is negligible.

For the PCB, place R1 (1 kΩ 0402) and R2 (2 kΩ 0402) in the signal path between RoboClaw S2 connector and GPIO5. Label the net `RC_RX_3V3`.

Alternatively, a BSS138-based bidirectional level shifter (e.g., SparkFun-style) provides a cleaner solution if other 5 V ↔ 3.3 V signals are needed in the future.

### RoboClaw Packet Serial Pre-Configuration (Motion Studio)

Before first use, the RoboClaw must be configured via BasicMicro Motion Studio over USB:

1. Set communication mode to **Packet Serial**
2. Set address to **0x80**
3. Set baud rate to **38400**
4. Configure **S3 as M1 Forward Limit Switch** (stops M1 when active LOW)
5. Configure **S4 as M2 Forward Limit Switch** (stops M2 when active LOW)
6. Perform initial velocity PID auto-tune per motor
7. Save configuration to RoboClaw internal flash

These settings are stored in RoboClaw NVM and survive power cycles. The RP2040 firmware pushes velocity PID constants at boot via Packet Serial (`rcpid` command), but the Packet Serial mode, address, and S3/S4 limit configuration must already be set in Motion Studio.

---

## 4. Endstop Wiring — Dual Connection to RP2040 and RoboClaw

> **Partially superseded on board rev V2** — the End-B (far-end) switch
> described below has been removed; V2 has one switch per motor, on GPIO10
> (M0) and GPIO11 (M1). The dual-wiring concept (RP2040 GPIO + RoboClaw Sx in
> parallel) and the level-shifting question are unchanged and still open —
> see `Quad_RC_Pin_Configuration.md` §3.

Each **End-A** (homing end) switch is wired to two places simultaneously:

1. **RP2040 GPIO** (INPUT_PULLUP, 3.3 V) — used by the homing state machine to detect contact and transition states
2. **RoboClaw Sx input** — used for **hardware-level immediate stop** with zero software latency

When the switch closes, the RoboClaw halts the motor within its own control loop cycle (< 1 ms) regardless of what the RP2040 firmware is doing. The RP2040 GPIO detects the event on the next firmware poll and completes the homing state transition.

**End-B** (far-end safety) connects only to the RP2040 GPIO. The RoboClaw does not need it because the RP2040 firmware commands a coast before the motor can physically reach the far-end limit.

### Schematic (per motor)

```
                    ┌─────────────────────────── 3.3 V (via GPIO INPUT_PULLUP)
                    │
Switch NO ──────────┼── GPIO8 (M0 End-A, RP2040)
     │              │
    GND             └─────────────────────────── RoboClaw S3 pin
                                                  (S3 is internally pulled up to 5 V on RoboClaw)

Switch NO ──────────── GPIO9 (M0 End-B, RP2040 only)
     │
    GND

Switch NO ──────────┬── GPIO10 (M1 End-A, RP2040)
     │              └── RoboClaw S4
    GND

Switch NO ──────────── GPIO11 (M1 End-B, RP2040 only)
     │
    GND
```

### Important Notes

- Use normally-open (NO) switches; firmware uses INPUT_PULLUP so the line is HIGH at rest and LOW when tripped.
- RoboClaw S3/S4 are internally pulled up to 5 V. The switch connects the pin to GND when tripped. The dual wiring to both RP2040 and RoboClaw is fine — both see the GND-pull when the switch closes. The 3.3 V RP2040 pullup and the 5 V RoboClaw pullup share the line; because the switch grounds the line, there is no conflict between the two pullup voltages when the switch is open (the higher 5 V pullup dominates, but the RP2040 GPIO clamps at 3.3 V through its internal protection diodes). To avoid this ambiguity cleanly, place a **10 kΩ series resistor** between the RP2040 GPIO pin and the shared switch node. This limits current through the GPIO protection diode when the RoboClaw holds the line at 5 V.

```
RoboClaw S3 ──────┬────── Switch NO ──── GND
                  │
                10 kΩ  (series protection resistor on PCB)
                  │
              GPIO8 (RP2040, INPUT_PULLUP)
```

---

## 5. Quadrature Encoder Connections and Pullups

Quadrature encoders connect **directly to the RoboClaw**, not to the RP2040. The RP2040 reads position and velocity back from the RoboClaw over UART.

### RoboClaw Encoder Pin Connections


| Motor | Signal    | RoboClaw Pin | Notes                        |
| ----- | --------- | ------------ | ---------------------------- |
| M0    | Channel A | ENC1A        |                              |
| M0    | Channel B | ENC1B        |                              |
| M0    | +V supply | +5V or +3.3V | Match encoder supply voltage |
| M0    | GND       | GND          |                              |
| M1    | Channel A | ENC2A        |                              |
| M1    | Channel B | ENC2B        |                              |
| M1    | +V supply | +5V or +3.3V | Match encoder supply voltage |
| M1    | GND       | GND          |                              |

### Encoder Output Types and Pullup Requirements


| Encoder Output Type              | Pullup Required? | Recommended Value | Pullup Voltage                   |
| -------------------------------- | ---------------- | ----------------- | -------------------------------- |
| Push-pull (totem pole) TTL/CMOS  | No               | —                | —                               |
| Open-collector / open-drain      | **Yes**          | 4.7 kΩ           | Match encoder Vcc (3.3 V or 5 V) |
| Differential (RS422 line driver) | No               | —                | Receiver handles it              |

The RoboClaw 2x30A encoder inputs have **internal 3.3 V pullups** on most hardware revisions. For encoders with push-pull output at 3.3 V or 5 V, no external components are needed. For **open-collector encoders**, the internal pullups may be insufficient at high count rates; add external pullup resistors on the PCB.

### Recommended PCB Pullup Footprint

Place four **DNP** (do not populate) 0402 resistor pads on the PCB for external pullups on ENC1A, ENC1B, ENC2A, ENC2B:

- **R_ENC1A:** 4.7 kΩ 0402, between ENC1A signal line and 3.3 V (or 5 V) encoder supply
- **R_ENC1B:** 4.7 kΩ 0402, between ENC1B signal line and encoder supply
- **R_ENC2A:** 4.7 kΩ 0402, between ENC2A signal line and encoder supply
- **R_ENC2B:** 4.7 kΩ 0402, between ENC2B signal line and encoder supply

Mark these DNP at the factory; populate only if using open-collector encoders. Place them as close as possible to the encoder input connector to minimise the unloaded stub.

### Encoder Connector (per motor, suggested)

Use a 4-pin JST-XH or Molex KK 2.54 mm connector:


| Pin | Signal            |
| --- | ----------------- |
| 1   | +V (3.3 V or 5 V) |
| 2   | GND               |
| 3   | Channel A         |
| 4   | Channel B         |

Add a small 100 nF decoupling capacitor between +V and GND at each encoder connector to filter encoder supply noise.

### Counts Per Revolution Calibration

The firmware `countsPerRev` setting must be configured to match the installed encoder:

```
countsPerRev = (encoder line count) × 4    ← full quadrature decoding in RoboClaw
```

Examples:


| Encoder               | Line Count | countsPerRev |
| --------------------- | ---------- | ------------ |
| US Digital E6         | 500        | 2000         |
| Yumo E6B2             | 600        | 2400         |
| Generic optical       | 1000       | 4000         |
| AMT103 (configurable) | 2048       | 8192         |

Set via firmware console: `cpr 0 2000` then `save`.

---

## 6. RS485 Bus — Termination Jumper and Second Connector

### Bus Overview

The AnimCom RS485 interface is **unchanged** from the BTS7960 variant. The transceiver (e.g., SP3485, MAX3485, THVD2450) connects to RP2040 GPIO15-17. Two physical connectors (J1, J2) share the same A, B, and GND bus lines.

Recommended RS485 transceiver: **SP3485EN** or **THVD2450** — both are 3.3 V supply, 3.3 V logic, and directly compatible with RP2040 without level shifting.

### 120 Ω Termination Jumper

In an RS485 network, termination resistors are placed at the **two physical ends of the cable**. Devices in the middle of the chain must not be terminated. A solder-selectable or header-selectable termination resistor allows the same PCB to serve as either a terminated end-node or a mid-chain node.

**Recommended implementation:**

Place a 3-pad solder bridge / 2-pin header arrangement between the A and B bus lines:

```
RS485_A ────── R_TERM (120 Ω 0402) ─────── JP1 Pin 1
                                            JP1 Pin 2 ─── RS485_B
```

- **JP1** is a standard 2.54 mm 2-pin header.
- When a **shorting jumper is installed on JP1**, the 120 Ω resistor is connected across A and B — termination **enabled**.
- When the **jumper is removed**, the termination resistor is disconnected — termination **disabled**.
- This device is the **end of the chain**: install jumper.
- This device is **mid-chain**: remove jumper.

An alternative for production assemblies where a jumper header is undesirable: use a **0402 DNP 120 Ω** resistor footprint directly between A and B. Populate it only on the units at each end of the RS485 network.

### Failsafe Bias Resistors

An RS485 bus with no active driver (all devices in receive mode) presents a floating differential line, which can cause noise-induced framing errors. Add a failsafe bias resistor pair at one location on the bus (typically the master node, but it is acceptable here):

- **R_BIAS_A:** 560 Ω between RS485_A and +5 V (or +3.3 V if bus is 3.3 V transceiver)
- **R_BIAS_B:** 560 Ω between RS485_B and GND

These guarantee a defined idle-HIGH differential when no transmitter is active. Only one node on the network should provide bias resistors.

Make the bias resistors DNP as well; populate only if this node is the bus master or if the master does not provide bias.

### Second RS485 Connector (J2 — Daisy Chain)

J2 is wired **in parallel** with J1 on the same A, B, and GND traces. No additional transceiver IC is needed. Both connectors present the same bus to external wiring. This allows:

- One cable entering the enclosure on J1 from the upstream device
- A second cable leaving on J2 to the next downstream device
- No T-tap adapters or external bus distribution box required

**Connector suggestion:** Use Phoenix Contact MC 1.5/3-ST-3.81 (or equivalent 3.81 mm pitch 3-pin pluggable terminal blocks) on both J1 and J2.

```
          A ─────────────────────────────── A
          B ─────────────────────────────── B
         GND ──────────────────────────── GND
          │                                  │
         J1 (IN)                         J2 (OUT / next device)
          │                                  │
  120Ω termination             120Ω termination jumper
  jumper (JP1)                 NOT needed here — JP1 handles it
```

**PCB trace notes:**

- Keep A and B traces as a matched-length differential pair.
- Place a small common-mode filter (e.g., a 1 kΩ series resistor on each of A and B at the PCB edge connector) to reduce susceptibility to cable-coupled noise.
- Add a TVS diode pair (e.g., PRTR5V0U2X) between A/B and GND for ESD protection at both J1 and J2.

---

## 7. Power Architecture for 12 / 24 VDC Input

### Architecture Overview

```
External Supply (12 V or 24 V)
         │
         ▼
  ┌──────────────┐
  │  Fuse F1     │  ← 30 A automotive blade or ANL fuse
  │  30 A        │
  └──────┬───────┘
         │
         ▼
  ┌──────────────┐
  │ Reverse      │  ← P-channel MOSFET Q1
  │ Polarity     │    e.g., IRF4905, SQP80P03-09L
  │ Protection   │
  └──────┬───────┘
         │
         ├──── TVS D1 (bidirectional, 33 V clamp)
         │     e.g., SMBJ33CA, P6KE33CA
         │     (clamps motor back-EMF spikes; handles both 12 V and 24 V)
         │
         ├──── C_BULK (2200 µF / 50 V electrolytic, low-ESR)
         │     + C_FILM (10 µF / 50 V film in parallel)
         │     (bulk energy storage for motor current spikes)
         │
         ├──────────────────────────────────── MOTOR PWR (to RoboClaw MOTOR+ terminal)
         │                                      6-34 V, up to 30 A per channel
         │
         ▼
  ┌──────────────┐
  │ DC-DC Buck   │  12/24 V → 5 V @ 3 A
  │ Converter    │  e.g., TPS54360, LMR33630, or RECOM R-78E5.0-1.0
  └──────┬───────┘
         │ 5 V
         ├──── C_OUT (100 µF / 10 V electrolytic + 10 µF ceramic)
         │
         ├──────────────────────────────────── 5 V LOGIC RAIL
         │                                      RoboClaw logic power (5 V pin)
         │                                      RS485 transceiver VCC (if 5 V type)
         │                                      Level shifter high side
         │
         ▼
  (RP2040 Pico VSYS pin accepts 1.8–5.5 V)
  5 V → Pico VSYS → internal RT6150 buck-boost → 3.3 V for RP2040 core + GPIO
         │
         └── 3.3 V also available on Pico 3V3(OUT) pin for:
              TFT display (3.3 V supply + logic)
              RS485 transceiver VCC (if 3.3 V type, e.g., SP3485)
              Encoder pullup supply (if 3.3 V encoders)
              Endstop pullup supply
              Rotary encoder UI pullups
```

### Component Selection Details

#### F1 — Main Fuse


| Supply | Suggested Fuse        | Holder                             |
| ------ | --------------------- | ---------------------------------- |
| 12 V   | 30 A automotive blade | Littelfuse ATO inline holder       |
| 24 V   | 20 A automotive blade | Same (lower current at same power) |

Place the fuse as close as possible to the positive supply terminal. Use a fuseholder with a finger-safe cover.

#### Q1 — Reverse Polarity Protection

A **P-channel MOSFET** in the positive rail is preferred over a series Schottky diode because it has much lower forward voltage drop (important at 30 A motor currents, where a diode would dissipate 15+ W).

**Circuit:**

```
 VIN+ ─── Q1 Source
 Q1 Gate ─── 10 kΩ ─── VIN+ (gate pull-up keeps Q1 off)
           └─── Zener 12 V (or 15 V) ─── VIN− (gate clamped at Vgs(max))
 Q1 Drain ─── VMOTOR+ (protected supply)
 Q1 Body diode: Source→Drain (correct polarity — Q1 is ON when Vgs is negative)
```

Under normal polarity: Gate is pulled to VIN− through R (10 kΩ) and Zener, making Vgs negative — Q1 conducts through its channel (low Rds(on)).
Under reverse polarity: Gate is pulled positive relative to Source — Q1 turns off. Body diode also blocks.

**Suggested part:** IRF4905 (TO-220, Rds(on) 20 mΩ, 74 A) or SQP80P03-09L (D²PAK for PCB mount).

At 30 A total load: Power dissipation = 30² × 0.020 Ω = **18 W** peak (IRF4905). Use a D²PAK device on a copper pour with thermal vias for the PCB version.

#### D1 — TVS Transient Suppressor

Motor inductance can generate significant voltage spikes when the H-bridge switches (or when cables are unplugged under load). The TVS clamps these before they damage the RoboClaw's input capacitors or the logic rail converter.

- Use a **bidirectional** TVS so both polarities are clamped.
- Select clamp voltage above your supply: 33 V clamp handles both 12 V and 24 V supplies with headroom.
- **Suggested part:** SMBJ33CA (SMB package, 33 V, 600 W peak) or P6KE33CA (axial, 600 W).
- Place as close as possible to the motor power terminals / RoboClaw screw terminals.

#### C_BULK — Motor Rail Bulk Capacitance

Large electrolytic capacitors on the motor rail absorb the current spikes during motor acceleration and prevent the supply voltage from drooping and triggering the RoboClaw's low-voltage cutout.

- **2200 µF, 50 V** low-ESR electrolytic (Panasonic FR or Nichicon PW series)
- Add a **10 µF, 50 V film capacitor** in parallel for high-frequency bypassing
- At 24 V operation, this provides approximately 26 mJ of stored energy — adequate for typical brushed DC motor start-up transients

#### DC-DC Buck Converter

The logic rail must supply:

- RoboClaw logic: ~200 mA
- RP2040 + flash: ~100 mA typical
- TFT display (ST7735): ~30 mA
- RS485 transceiver: ~10 mA
- RC servos: up to 500 mA each under load = 1 A total
- Headroom and future peripherals: 500 mA

**Minimum output current: 2 A. Recommend 3 A.**


| Option             | Input Range         | Output          | Efficiency | Form Factor                      |
| ------------------ | ------------------- | --------------- | ---------- | -------------------------------- |
| TPS54360 (TI)      | 4.5-60 V            | adj, set to 5 V | ~92%       | SOIC-8, requires inductor + caps |
| LMR33630 (TI)      | 3.8-36 V (24 V max) | 5 V fixed       | ~90%       | SOT-23-6, requires inductor      |
| RECOM R-78E5.0-1.0 | 7-28 V              | 5 V / 1 A       | ~97%       | SIP-3 module, drop-in            |
| RECOM R-78E5.0-2.0 | 7-28 V              | 5 V / 2 A       | ~97%       | SIP-3 module, drop-in            |

**Recommendation for custom PCB:** TPS54360 — supports 4.5–60 V input (covers both 12 V and 24 V with full margin), 3.5 A output, and is a mature design with TI's WEBENCH calculator.

**Note:** If the input is always 12 V and servos are lightly loaded, the RECOM R-78E5.0-2.0 SIP module is the simplest drop-in solution with no external components.

#### RoboClaw Logic Power

The RoboClaw 2x30A can be powered from:

1. Its USB connector (5 V, from PC during setup with Motion Studio)
2. An external 5 V supply on the **5 V logic pins** on the RoboClaw terminal block

On the custom PCB, connect the 5 V buck output to the RoboClaw's 5 V logic input terminal. Do not rely on USB for production power. Place a **100 µF / 10 V** electrolytic and a **100 nF** ceramic decoupling capacitor near the RoboClaw logic supply pins.

### Power Input Connector

Use a connector rated for the full motor current:

- XT60 (60 A rated, common in RC/robotics) — good for both 12 V and 24 V
- Anderson Powerpole 30/45 A — field-serviceable
- 3.5 mm screw terminal block (for panel-mount)

Provide **separate** motor power and logic power terminals if the enclosure will have the logic powered during RoboClaw configuration without motor power connected.

---

## 8. PCB Integration Suggestions

### Board Layout Concept

```
┌─────────────────────────────────────────────────────────────┐
│  QUAD-RC CONTROLLER PCB                                     │
│                                                             │
│  ┌──────────┐  ┌──────────────────────┐  ┌──────────────┐  │
│  │  Power   │  │   Raspberry Pi Pico  │  │  TFT Display │  │
│  │  Section │  │   (2.54mm headers    │  │  Connector   │  │
│  │  F1,Q1   │  │    or direct solder) │  │  + Rotary    │  │
│  │  D1,Buck │  │                      │  │    Encoder   │  │
│  └──────────┘  └──────────────────────┘  └──────────────┘  │
│                                                             │
│  ┌───────────────────────────────────────────────────────┐  │
│  │          RoboClaw 2x30A                               │  │
│  │          (Direct solder or 2.54 mm header strip)      │  │
│  │          Motor terminals (screw terminals, 10 A rated) │  │
│  └───────────────────────────────────────────────────────┘  │
│                                                             │
│  J_ENC0 ──── ENC0 connector (4-pin JST-XH)                 │
│  J_ENC1 ──── ENC1 connector (4-pin JST-XH)                 │
│  J_ESTOP ─── Endstop connector (5-pin: M0A, M0B, M1A, M1B, GND) │
│  J_SERVO ─── RC servo headers (3-pin standard, x2)          │
│  J1_RS485 ── RS485 IN (3-pin pluggable terminal)            │
│  J2_RS485 ── RS485 OUT (3-pin pluggable terminal)           │
│  JP1 ──────── RS485 termination jumper (2-pin 2.54mm)       │
│  J_PWR ────── XT60 or screw terminal (VIN+, VIN-)           │
│                                                             │
└─────────────────────────────────────────────────────────────┘
```

### PCB Design Notes

**Power traces:**

- Motor current (up to 30 A per channel) flows only through the RoboClaw's own internal traces and screw terminals. Route the main supply (VIN+ and VIN−) to the RoboClaw's motor terminals with wide PCB traces (min 5 mm wide for 30 A, or use copper bus bars / terminal lugs if the RoboClaw mounts to the board).
- Logic current (< 3 A total) can use standard 0.5 mm traces.
- Use separate ground planes for the motor power section and logic section, joined at a single point near the input capacitors (star ground topology).

**RoboClaw mounting:**

- The RoboClaw 2x30A is a large module (~100 × 55 mm). Two options:
  1. **Through-hole header pins**: Solder 2.54 mm male headers to the PCB; RoboClaw plugs in. Easy to swap, but the motor screw terminals are on the RoboClaw module itself.
  2. **Piggyback mount**: Mount RoboClaw on standoffs above the main PCB; run wires to terminal blocks on the main PCB.
- The RoboClaw has its own aluminium heatsink face. Ensure 20 mm of airspace above the RoboClaw for convection cooling. At 30 A / 24 V, active cooling (small fan) may be required for sustained loads.

**Signal routing:**

- Keep encoder signal lines (ENC1A/B, ENC2A/B) away from motor current traces. Route on opposite side of the board from motor power or behind a ground plane.
- Keep RS485 A/B traces as a differential pair with equal length; target 100 Ω differential impedance on a standard 2-layer board (approximately 0.25 mm trace width, 0.25 mm gap on 1.6 mm FR4).

**Test points:**

- TP_5V, TP_3V3, TP_GND — logic rail voltages
- TP_RC_TX, TP_RC_RX — RoboClaw serial (before and after level-shift resistors)
- TP_RS485_A, TP_RS485_B — bus differential lines
- TP_VIN — protected motor supply voltage

**Spare GPIO header:**

- Route GPIO0-3 and GPIO6-7 to a 2×4 pin unpopulated header (JP_SPARE) for future expansion. Label each pin.

### Enclosure Notes

- Minimum internal volume: approximately 160 × 120 × 60 mm to house the RoboClaw module, PCB, connectors, and cabling.
- Panel cutouts: XT60 power, J1/J2 RS485, encoder connectors, motor cable exit glands.
- Mount the TFT display, rotary encoder, and status LED on the front panel; run a ribbon or flex cable to the PCB.
- Motor power cables (high current) should enter/exit through separate cable glands from the signal cables to minimise noise coupling.

---

*Document version: 1.0 — Initial hardware design notes for Quad-RC PCB development.*
*Review before PCB layout: verify RoboClaw 2x30A pinout against current production revision datasheet.*
