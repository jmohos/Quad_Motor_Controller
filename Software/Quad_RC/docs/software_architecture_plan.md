# Quad RC Motor Controller — Software Architecture & Implementation Plan

*Aug 2026 — clean rewrite to match current board hardware. Companion to `design_notes.txt`.*

---

## 1. Scope and driving decisions

The rewrite replaces the evolved `main.cpp` monolith (~1350 lines of globals, states, homing, console, and control loop interleaved) with a layered design that directly expresses the concepts in the design notes: **configurations, a top-level state machine, a central fault register, and a calm UI**.

Decisions locked in up front (each traceable to the design notes or schematic):

| #  | Decision                                                                                                                                                                                                                                                                      | Rationale                                                                                                                                                                                                      |
|----|-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
| D1 | **One firmware binary; board personality comes from NVM** (motor type, encoder type, endstops, homing, station ID).                                                                                                                                                           | Design notes list "Motors 1/2 Type (Roboclaw or BTS)" as an NVM parameter. Boards are physically identical; only wiring differs. No more per-variant `#ifdef` forks like the old Wiper/Quad split.             |
| D2 | **Motor 1/2 control goes through a common `MotorChannel` interface** with two backends: `RoboclawChannel` (serial, Roboclaw closes velocity loop) and `Bts7960Channel` (PWM + AS5600 + on-Pico PID).                                                                          | The rest of the system (state machine, homing, animation, UI) must not care which driver is underneath.                                                                                                        |
| D3 | **The Roboclaw E-stop output (GPIO28) is owned by the state machine, not the control loop.** HIGH = motion permitted, only in HOME, ONLINE_REMOTE_OP, OFFLINE_LOCAL_OP, MANUAL_LOCAL_OP with no critical fault. LOW in BOOT, FAULT, and whenever motion is commanded stopped. | Schematic: "Roboclaw E-Stop signal going low halts all motor activity. Must be enabled in the RC." Centralizing it makes the safety chain auditable in one function. Closes the currently-unsupported feature. |
| D4 | **AnimCom master silence is *not* a fault** — it transitions ONLINE_REMOTE_OP → OFFLINE_LOCAL_OP where the station animation runs at its default speed; the station rejoins when frames return.                                                                               | Explicit requirement in design notes (fallback for cut cable / dead controller).                                                                                                                               |
| D5 | **Core split stays**: core 0 runs comms + UI + console; core 1 runs the fixed-rate control loop (motion, homing, fault sampling). Shared state crosses cores through one guarded snapshot struct, not scattered `volatile` globals.                                           | Same split the old code used, but with a defined ownership boundary.                                                                                                                                           |
| D6 | **Existing AnimCom wire protocol is kept as-is** (`AnimComProtocol.h`: 0x55AA framing, CRC-16/CCITT, CONTROL_STATE / TRIGGER_EFFECT / MANUAL_* messages).                                                                                                                     | It works, the animation controller already speaks it, and the notes only ask for future status reporting — the frame format already has the fields to add that later.                                          |
| D7 | **`RoboClawDriver` (packet-serial implementation) is ported, not rewritten.** It is a clean, self-contained driver already. Additions: read error status, and the commands needed to confirm S4/S5 limit behavior.                                                            | Don't churn working protocol code.                                                                                                                                                                             |

---

## 2. Hardware baseline (from schematic, Rev "Roboclaw Edition")

| Function                | Pins                                          | Notes                                                                                 |
|-------------------------|-----------------------------------------------|---------------------------------------------------------------------------------------|
| BTS7960 PWM M1          | GPIO0/1                                       | 3.3→5 V level shifted, pulldowns hold motors off during boot                          |
| BTS7960 PWM M2          | GPIO2/3                                       | 〃                                                                                     |
| AS5600 encoder M1       | GPIO4 SDA / GPIO5 SCL                         | I2C0 — dedicated bus (AS5600 has a fixed address, hence two buses)                    |
| AS5600 encoder M2       | GPIO6 SDA / GPIO7 SCL                         | I2C1 — dedicated bus                                                                  |
| Roboclaw packet serial  | GPIO8 TX / GPIO9 RX                           | UART1, 115200, addr 0x80, 3.3 V native                                                |
| Endstop M1 / M2         | GPIO10 / GPIO11                               | Active-low, `INPUT_PULLUP`; same switch also feeds Roboclaw S-pins for hardware limit |
| UI rotary encoder       | GPIO12 A / GPIO13 B / GPIO14 button           |                                                                                       |
| RS485 AnimCom           | GPIO15 DE / GPIO16 TX / GPIO17 RX             | UART0, isolated transceiver, receive-only slave today                                 |
| TFT ST7735S 128×160     | GPIO18 SCK / 19 MOSI / 20 DC / 21 CS / 22 RST | SPI0, write-only                                                                      |
| RC servos               | GPIO26 / GPIO27                               | 50 Hz hobby PWM                                                                       |
| **Roboclaw E-stop out** | **GPIO28**                                    | **LOW = halt (must be enabled in Motion Studio). Drive HIGH to permit motion.**       |

---

## 3. Module architecture

```
src/
├── main.cpp                  thin: init, core dispatch, nothing else
├── board/
│   └── Board.h               every pin, bus, frequency — the ONLY pin definitions
├── drivers/                  talk to silicon, no policy
│   ├── RoboClawDriver.*      (ported) packet serial
│   ├── Bts7960.*             2-pin PWM drive per motor
│   ├── As5600.*              magnetic encoder, one instance per I2C bus
│   ├── EstopOutput.*         GPIO28: assert()/release(), starts asserted
│   ├── Endstop.*             debounced active-low input
│   ├── ServoOutput.*         hobby PWM + rate-limited slewing
│   ├── Tft.*                 ST7735 primitives only (no screen layouts)
│   ├── KnobInput.*           rotary encoder + button → events (turn ±n, click, hold)
│   └── Rs485Port.*           UART0 + DE pin byte transport
├── motion/                   closed-loop policy per motor channel
│   ├── MotorChannel.h        interface: setVelocity(dps) / setPosition(deg) / stop() /
│   │                         coast() / measured pos+vel / channelFaults()
│   ├── RoboclawChannel.*     maps deg↔counts, outer position PID → QPPS commands
│   ├── Bts7960Channel.*      AS5600 feedback, on-Pico velocity+position PID → PWM duty
│   ├── Homing.*              per-motor homing sequencer (seek→backoff→zero) driven
│   │                         by NVM params: dir, speed, timeout, distance limit
│   └── ServoChannel.*        min/max clamp from NVM, slew limiting
├── system/
│   ├── Faults.*              32-bit fault register, enumerated bits, critical mask
│   ├── StateMachine.*        BOOT / HOME / ONLINE_REMOTE_OP / OFFLINE_LOCAL_OP /
│   │                         MANUAL_LOCAL_OP / FAULT
│   ├── Settings.*            versioned+CRC NVM blob, defaults, console-editable
│   └── SharedState.*         core0↔core1 snapshot exchange (mutex'd copy)
├── animation/
│   ├── AnimationEngine.*     runs the station's sequence, scaled by show intensity
│   └── Stations.*            per-station-ID sequence definitions (data tables,
│   │                         not code branches, so new stations are additions)
├── comms/
│   ├── AnimComProtocol.h     (kept) wire format
│   ├── AnimComSlave.*        (ported) frame parser + link supervision (online/offline)
│   └── Console.*             USB serial commands: config, jog, diagnostics
└── ui/
    ├── Ui.*                  screen stack + knob event routing
    ├── Theme.h               the ONE place colors/fonts are defined
    └── screens/              HomeScreen, MotorScreen, ManualScreen,
                              ConfigScreen, FaultScreen
```

**Dependency rule:** `ui`/`comms`/`animation` → `system` → `motion` → `drivers` → `board`. Nothing reaches upward; `drivers` never touch policy (a driver reports a failure, `Faults` decides it's critical, `StateMachine` decides to stop).

### 3.1 MotorChannel — the configuration seam

```cpp
class MotorChannel {
public:
  virtual bool begin() = 0;                 // init hw; register faults on failure
  virtual void update(float dt) = 0;        // called at control rate
  virtual void setVelocity(float degPerS) = 0;
  virtual void setPosition(float deg) = 0;  // uses NVM traverse velocity
  virtual void stop() = 0;                  // active stop
  virtual void coast() = 0;                 // remove drive
  virtual float positionDeg() const = 0;
  virtual float velocityDps() const = 0;
  virtual void  zeroHere(float deg) = 0;    // homing sets reference
  virtual uint32_t sample() = 0;            // poll hw, return fault bits found
};
```

At BOOT, a factory reads `Settings::motorType` and constructs either `RoboclawChannel` (both M1+M2 share the one serial driver) or `Bts7960Channel` per motor. Encoder-less velocity-only motors (design notes: continuously rotating wheels) are handled by config: `encoderType = NONE` ⇒ position commands are rejected and homing is skipped.

### 3.2 Fault register

One `uint32_t`, bits set by whoever detects, cleared only via FAULT-state operator acknowledge (or reboot):

| Bit   | Fault                                                             | Critical?                                        |
|-------|-------------------------------------------------------------------|--------------------------------------------------|
| 0     | NVM invalid → defaults loaded                                     | no (warn)                                        |
| 1     | Roboclaw comms lost (N consecutive packet failures)               | yes                                              |
| 2     | Roboclaw status error (over-current, temp, driver fault, battery) | yes                                              |
| 3     | Roboclaw reports its own E-stop active                            | yes                                              |
| 4/5   | AS5600 M1/M2 offline or magnet fault                              | yes (if that encoder is configured)              |
| 6/7   | Homing M1/M2 timeout                                              | yes                                              |
| 8/9   | Homing M1/M2 distance limit exceeded                              | yes                                              |
| 10/11 | Unexpected endstop hit during normal motion M1/M2                 | yes                                              |
| 12    | Position error runaway (commanded vs measured diverging)          | yes                                              |
| 13    | AnimCom CRC/framing error burst                                   | no (link quality warning; silence handled by D4) |
| 14    | Control loop overrun                                              | no (warn, escalate if persistent)                |

Any critical bit ⇒ `StateMachine` enters FAULT: all channels `stop()` then `coast()`, **E-stop output driven LOW**, UI shows the fault screen with *named* faults (never a hex code). FAULT exits only by operator acknowledge via the knob (if the cause has cleared) or power cycle.

### 3.3 State machine

```
BOOT ──ok, homing configured──► HOME ──done──► ONLINE_REMOTE_OP ◄──frames──┐
  │                               │                    │                    │
  │ ok, no homing ────────────────┴──►                 ▼ master silent      │
  │                                            OFFLINE_LOCAL_OP ───────────┘
  │                     operator selects manual ▲│▼ (UI menu, any op state)
  │                                       MANUAL_LOCAL_OP
  └──critical fault (from ANY state)──► FAULT ──ack & clear──► BOOT sequence re-run
```

- **BOOT**: load/validate NVM, construct channels, `begin()` everything, E-stop LOW throughout. Faults collected, not fatal-on-first — so the fault screen can show *everything* wrong.
- **HOME**: only for motors with `homeOnStart && endstop==LimitSwitch`. E-stop HIGH, homing speed/dir/timeout/distance from NVM. Servos go to their configured startup position here too.
- **ONLINE_REMOTE_OP**: RUN/STOP/intensity from AnimCom drive the AnimationEngine. Watchdog (existing 5 s) supervises the link.
- **OFFLINE_LOCAL_OP**: identical, except animation runs at station default intensity. Seamless return to ONLINE when frames resume.
- **MANUAL_LOCAL_OP**: operator jogs velocity/position per motor/servo from the UI. E-stop HIGH only while actively jogging.
- **FAULT**: as §3.2.

### 3.4 Control loop (core 1, 200 Hz)

Fixed order each tick: sample inputs (endstops, encoders, Roboclaw status at a decimated rate) → accumulate faults → state machine step → homing sequencers → animation/manual targets → channel `update()` (PID, command output) → publish snapshot for core 0. Roboclaw serial transactions are the slow item; status/battery reads are decimated (e.g. 5 Hz) while velocity commands and encoder reads run at full or half rate — same pattern the old code used, now explicit in one scheduler table.

---

## 4. UI redesign

Principles replacing the old "many small fields, many colors" screens:

1. **One glance = one answer.** The home screen answers "is this station healthy and running?" Everything else is a deliberate navigation away.
2. **Color is reserved for state, and the mapping never varies:**
   - **Green** = running/healthy · **Yellow** = transitional/caution (homing, offline-local) · **Red** = fault/stopped-by-fault · **Blue** = idle/stopped on purpose · **White** = data · **Grey** = labels. `Theme.h` is the only file allowed to name a color.
3. **Full-width state banner** on every screen: state name + station ID, banner color = state color. An operator across the room reads the board by banner color alone.
4. **Knob grammar is uniform:** rotate = move/adjust, click = select/enter, long-press = back/cancel. No screen invents its own bindings.

Screens (knob navigates a flat ring: Home ⟷ Motors ⟷ Manual ⟷ Config ⟷ Faults):

| Screen                       | Content                                                                                                                                                                    |
|------------------------------|----------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
| **Home**                     | Banner; AnimCom link status + last-frame age; pattern + intensity; one line per motor (mode, target→actual, tiny endstop dot); one line per servo. ≤7 lines total.         |
| **Motor detail** (per M1/M2) | Big actual pos/vel, target, drive output %, encoder counts, endstop state, homing result.                                                                                  |
| **Manual**                   | Select channel → click to arm → rotate jogs (velocity or position per NVM uiType) → long-press disarms. Armed state shows a distinct marker; E-stop HIGH only while armed. |
| **Config**                   | Station ID, motor type, encoder type, endstop/homing params, servo limits; click-to-edit, save prompts on exit. (Full editing also on console.)                            |
| **Faults**                   | Named active + latched faults, newest first; click = acknowledge attempt.                                                                                                  |

FAULT state overrides navigation: any screen jumps to Faults with a red banner.

---

## 5. NVM settings schema (v2)

Per design notes, versioned + CRC'd, restored to defaults if invalid (raising the warn fault):

```
Global:  stationId, animcomBaud(fixed for now), rcAddr
Per motor 1/2:
  motorType      ROBOCLAW | BTS7960
  encoderType    QUADRATURE(via Roboclaw) | AS5600 | NONE
  endstopType    NONE | LIMIT_SWITCH
  homeOnStart, homeDir(CW/CCW), homeSpeedDps, homeTimeoutS, homeDistanceLimitDeg
  countsPerRev, gearRatio, invert
  velPid (Roboclaw: pushed to its EEPROM; BTS: run on Pico), posPid
  travelMinDeg, travelMaxDeg, traverseVelDps, uiType(duty/vel/pos)
Per servo 3/4:
  minDeg, maxDeg, startupDeg, slewDpsMax
```

Migration: new `NVM_MAGIC`/version so old blobs are cleanly rejected (existing practice).

---

## 6. Implementation phases

Each phase compiles, flashes, and is bench-verifiable before the next. Old code stays untouched until Phase 7 (**recommend `git init` first — the folder is not yet a repo — commit the legacy tree as the baseline**).

| Phase                    | Deliverable                                                                                                                     | Verify on bench                                                                                                 |
|--------------------------|---------------------------------------------------------------------------------------------------------------------------------|-----------------------------------------------------------------------------------------------------------------|
| **0. Foundation**        | `git init` + baseline commit; new folder tree; `Board.h`; `Theme.h`; empty module skeletons compile in a new `rpipico_rc` env.  | Builds, blinks LED.                                                                                             |
| **1. Core services**     | `Faults`, `Settings` v2 (+console read/write/save/defaults), `SharedState`, `Console` skeleton, `EstopOutput` (boots asserted). | Console edits + persists settings across power cycle; GPIO28 measured LOW at boot.                              |
| **2. State machine**     | `StateMachine` with all six states, E-stop line ownership, injected faults via console (`fault set <n>`).                       | Scope GPIO28 through state walk; forced fault stops → FAULT screen path (serial log).                           |
| **3. Roboclaw channel**  | Port `RoboClawDriver`; `RoboclawChannel` velocity+position; status polling → fault bits; endstop driver.                        | M1/M2 jog from console; unplugging Roboclaw serial trips fault 1 and drops E-stop.                              |
| **4. Homing**            | `Homing` sequencer wired to NVM params + endstops.                                                                              | Home on start; timeout and distance-limit aborts verified by blocking the switch.                               |
| **5. BTS7960 channel**   | `Bts7960`, `As5600`, on-Pico PID channel; selected purely by NVM.                                                               | Same console jog tests pass on a BTS-wired board with no reflash.                                               |
| **6. Comms + animation** | Port `AnimComSlave` (+online/offline supervision), `AnimationEngine`, station tables ported from `StationAnim`.                 | RUN/STOP/intensity from master; pull RS485 cable mid-run → OFFLINE_LOCAL continues at default; replug → resync. |
| **7. UI**                | `Tft`, `KnobInput`, `Ui` + 5 screens per §4. Legacy `Display`/`LocalUI`/old `main.cpp` deleted.                                 | Operator walk-through: home glance, manual jog, config edit, fault display.                                     |
| **8. Hardening**         | Watchdog review, loop-overrun measurement, `TEST_STAND` env re-created, README + operator crib sheet, per-station soak test.    | 30-min soak in OFFLINE_LOCAL; fault-injection matrix all pass.                                                  |

Phases 3–4 make the system useful on the primary (Roboclaw) hardware early; BTS7960 (5) can slip without blocking float work.

---

## 7. Risks / open items

- **Roboclaw S-pins must be configured in Motion Studio** per unit (S3 = E-stop enabled, S4/S5 = M1/M2 limit inputs active-low). Add a "Roboclaw provisioning" checklist to the README in Phase 3 — firmware can read back status but cannot set S-pin modes over packet serial on all firmware versions.
- **GPIO28 E-stop polarity at reset**: pin floats until firmware drives it; schematic shows the Roboclaw side arrangement — verify a pull keeps the Roboclaw halted while the Pico boots (bench check in Phase 1; if it floats high, add the pull in the next board spin and boot-drive it LOW first thing in `main`).
- **AS5600 velocity quality** at 200 Hz over I2C (two buses help). If noisy, drop the BTS velocity loop to 100 Hz with filtering — decided in Phase 5, doesn't affect the architecture.
- **Homing units**: design notes allow deg/s *or* RPM for home speed; schema stores deg/s only, console accepts `rpm` suffix and converts. Flagged so it's a deliberate choice, not an oversight.
- **Future upstream status reporting** (notes: "in the future the figure stations could report back"): frame format already carries station ID + msg type; reserve msg type 0x05 STATUS_REPORT now in `AnimComProtocol.h` so both codebases agree later.
