# Quad Motor Controller

A 4-channel motor controller for animated show features — parade float figures that
rotate, elevate, and spin at controlled speeds and positions, synchronized over an
RS485 bus by a central animation controller.

Each board (Raspberry Pi Pico / RP2040) drives:

- **Motors 1–2** — high-power DC motors via either a **Roboclaw 2x45A** (packet
  serial, quadrature encoders) or dual **BTS7960** drivers (PWM, AS5600 magnetic
  encoders). Same PCB; wiring and non-volatile configuration select the mode.
- **Motors 3–4** — standard RC hobby servos.

Local operator interface: ST7735 TFT + rotary encoder knob.

## Repository layout

| Folder | Contents |
|---|---|
| `Hardware/` | KiCad schematic + PCB design, pin configuration docs, gerbers |
| `Software/Quad_RC/` | RP2040 firmware (PlatformIO, Arduino/earlephilhower core) |
| `3D_Parts/` | Printable enclosure, lid, display mount (STL/3MF) |
| `Parts/` | Vendor datasheets, manuals, Roboclaw configuration |

## Firmware

The firmware is undergoing a clean rewrite — architecture and phased plan in
[`Software/Quad_RC/docs/software_architecture_plan.md`](Software/Quad_RC/docs/software_architecture_plan.md),
requirements in [`Software/Quad_RC/docs/design_notes.txt`](Software/Quad_RC/docs/design_notes.txt).

Build: open `Software/Quad_RC/` with PlatformIO; environment `rpipico_rc`
(`rpipico_rc_teststand` for the bench test stand).
