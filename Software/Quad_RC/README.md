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

These work over the Pico's **USB** port only. `pio device monitor` on a
USB-RS485 adapter shows nothing useful - for RS485, see below.

## Console and programming over RS485

A board can also be reached through its RS485 port, with no USB cable: the
full console, and loading a new program. Each station has its own RS485 run
back to the animation controller's splitter; for maintenance you move that
cable to a laptop's USB-RS485 adapter, and the laptop stands in for the
controller. (The controller itself sends only two of the requests: events,
while the show runs, and the tablet's DIAGNOSTICS check.)

### Before the first time

- **Each board needs one USB flash** of firmware from commit `4dfdde4` or
  later (Upload button, USB cable). Older firmware cannot be programmed over
  RS485 (`e28c3be` onwards has the console only; before that, neither).
- **Use a PlatformIO terminal** in VS Code (Ctrl+Shift+P → *PlatformIO: New
  Terminal*), in this folder. It puts `pio` and PlatformIO's `python`, which
  has pyserial, on the PATH, and every command below assumes it.

  In a plain terminal, `python` is some other Python (or none) and
  the scripts fail. There, replace `python` with the full path:
  `& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe"` on Windows
  (PowerShell), `~/.platformio/penv/bin/python` on a Mac; `pio` likewise
  with `...\Scripts\pio.exe` or `~/.platformio/penv/bin/pio`.
- On a Mac the port is named like `/dev/cu.usbserial-XXXX` rather than
  `COM17`.
- **Find the adapter's COM port:**

  ```
  python -m serial.tools.list_ports -v
  ```

  A CP210x adapter shows as `Silicon Labs CP210x USB to UART Bridge (COMxx)`;
  an FTDI cable as `USB Serial Port (COMxx)`, `VID:PID=0403:6014`. The
  examples below use `COM17` - change it to yours.

### At the station

1. Unplug the station's RS485 cable from the splitter and plug it into the
   adapter.
2. You need the station's ID (its `station` setting) - the number in its
   [config file](configs/README.md). If you don't know it, ask the board:

   ```
   python scripts/rs485_console.py COM17 --find
   ```

   Or pass `--station auto` to either script below to find it and carry on.
   It tries IDs 3-9 first (the Quad stations), so a station there answers
   at once; a full sweep of 1-254 takes about 15 s.

### Console

```
python scripts/rs485_console.py COM17 --station 5                              # interactive
python scripts/rs485_console.py COM17 --station 5 -c "status" -c "cfg show"    # run, print, exit
```

Interactive works like the USB monitor; `exit` or Ctrl+C leaves. The station
does not echo keystrokes - you see what you type in the terminal, and the
output after Enter. Every console command works.

### Programming

```
pio run                                                                                       # 1. build
python scripts/rs485_console.py COM17 --station 5 -c "cfg set autorun off" -c "manual off"   # 2. stop the show
python scripts/rs485_flash.py COM17 --station 5                                               # 3. send the last build
```

The load takes about 20 s, then the station reboots and the tool reports the
new version about 4 s later. Move the cable back to the splitter when done.

Step 2 stops the show with the station still: with the cable on the laptop
the station hears no master, and with `autorun` off it holds instead of
performing locally. The station refuses a load while a show step runs, so
this step matters. The change is not saved (do **not** `cfg save` here): the
reboot restores the station's own `autorun`, and it comes back in its normal
mode.

Why not `manual on`: on firmware reporting `2.1.0+4fc3149` or older, a show
that was running when `manual on` was given still counts as running, and
the load is refused with `begin refused: busy`. Later firmware fixes that,
but step 2 as written works on every version.

- **Every motor coasts** from the moment the station accepts the image until
  it reboots (flash writes pause the control loop). Park anything that needs
  holding torque first - the crane's anvil, for one.
- The station checks the image - length, CRC, and that it is this firmware -
  before staging it, and installs it on reboot. A power cut at any point
  leaves it runnable.
- **There is no rollback.** A build that cannot run RS485 needs USB to
  recover, so prove every build on a bench board over USB first.

### Changing a station's ID

```
python scripts/rs485_console.py COM17 --station 5 -c "cfg set station 7" -c "cfg save" -c "reboot"
```

The new ID takes effect at the reboot, not when it is set: until then the
station keeps answering on its old ID (and `status` shows both), so the same
session can save it. Afterwards, connect with `--station 7`. The same holds
over USB and from the knob's Settings screen.

### Gotchas

- PlatformIO's **Upload** button always flashes over USB, never RS485.
- **`pio device monitor`** on the adapter's port (`pio device monitor -p
  COM17`) does not work: the station answers only addressed, checksummed
  frames, so typed text is ignored and you see nothing, or raw binary. Use
  `rs485_console.py`.
- Only one program can hold a COM port: close the console script before
  running the flash script.
- No reply at all: check the COM port, that the station is off the splitter,
  and A/B polarity; `--find` rules out a wrong station ID.

The wire protocol (message types `0x06`/`0x07` for the console, `0x10`-`0x15`
for program load) is documented in
[`src/comms/AnimComProtocol.h`](src/comms/AnimComProtocol.h).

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
├── comms/             RS485 slave, console (USB + RS485), RS485 program load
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
- A **program load over RS485** is refused while a show step runs or an axis
  homes, and every motor coasts until the station reboots or the load is
  abandoned.

## Settings

Stored in flash with a version and CRC. **Every past schema version
migrates** — boards are reflashed at different times, and dropping a
migration would silently discard a bench-tuned configuration. The console
says on connect whether settings were loaded, migrated, or reset; a migration
is not persisted until `cfg save`.

Complete per-hardware configurations live in
[`src/system/MotorProfiles.cpp`](src/system/MotorProfiles.cpp) and load with
`preset <name> m1`.
