# Quad Motor Controller — Firmware

RP2040 firmware for the Quad Motor Controller board: four animated-show
channels driven from an RS485 animation controller, with a local display and
knob for standalone operation.

- **Motors 1–2** — high power, via a **Roboclaw** (packet serial, quadrature
  encoders) or dual **BTS7960** drivers (PWM, AS5600 encoders)
- **Motors 3–4** — RC hobby servos
- **One binary for both**: the board's personality is stored in flash, not
  chosen at compile time, so every board runs the same image

```
pio run                 build
pio run -t upload       flash
pio device monitor      console at 115200 - the prompt appears on connect
```

## Documentation

| Document                                                            | Read it for                                      |
|---------------------------------------------------------------------|--------------------------------------------------|
| [operator_card.md](docs/operator_card.md)                           | one page for someone standing at a figure        |
| [motor_setup_guide.md](docs/motor_setup_guide.md)                   | configuring a board from bare to first motion    |
| [test_checklist.md](docs/test_checklist.md)                         | what to verify before trusting a board in a show |
| [ui_design.md](docs/ui_design.md)                                   | the display and knob interface                   |
| [software_architecture_plan.md](docs/software_architecture_plan.md) | why the code is shaped the way it is             |
| [design_notes.txt](docs/design_notes.txt)                           | the original requirements                        |

## Layout

```
src/
├── board/Board.h      every pin, bus and rate - the ONLY pin definitions
├── drivers/           talk to silicon, no policy
├── motion/            closed-loop policy per channel, homing, supervision
├── system/            state machine, faults, settings, cross-core buses
├── animation/         station programs and the engine that plays them
├── comms/             RS485 slave and the USB console
└── ui/                display and knob
legacy/                pre-rewrite firmware, not compiled - porting reference
```

Dependencies run one way: `ui`/`comms`/`animation` → `system` → `motion` →
`drivers` → `board`. A driver reports a failure; `Faults` decides whether it
is critical; `StateMachine` decides to stop.

## Safety behaviour worth knowing

- The **state machine alone** owns the Roboclaw E-stop line. It is low in
  BOOT and FAULT and whenever a critical fault is active.
- A **directional interlock** refuses motion into an endstop that is already
  made, below every policy layer, so no code path can drive into a hard stop.
- **Runaway supervision** stops a motor whose measured motion contradicts its
  command — a missing, miswired, or reversed encoder.
- A **watchdog covering both cores** resets the board if the control loop
  stops, since a hung loop would otherwise leave the Roboclaw driving on its
  last command. Prove it with `hang` on the console.
- **Losing the animation controller is not a fault.** The station either
  keeps performing or holds, per `autorun`.

## Settings

Stored in flash with a version and CRC. **Every past schema version
migrates** — boards are reflashed at different times, and dropping a
migration would silently discard a bench-tuned configuration. The console
says on connect whether settings were loaded, migrated, or reset; a migration
is not persisted until `cfg save`.

Complete per-hardware configurations live in
[`src/system/MotorProfiles.cpp`](src/system/MotorProfiles.cpp) and load with
`preset <name> m1`.
