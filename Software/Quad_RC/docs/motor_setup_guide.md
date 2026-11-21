# Motor Configuration Guide

How to configure a Quad Motor Controller board for its motors, from unconfigured
board to verified first motion. Work through it in order — each step depends on
the ones before it.

All configuration happens on the USB serial console (open the PlatformIO
monitor; the prompt appears whenever you connect). Settings live in RAM until
`cfg save` writes them to flash. `cfg show` lists everything; `cfg show m1`
filters one group.


---

## 0. Start from a profile if your hardware is already known

Complete configurations for known motor/driver combinations live in
[`src/system/MotorProfiles.cpp`](../src/system/MotorProfiles.cpp) and load
with one command:

```
preset                          # list what is available
preset rc-wheelchair m1         # load a whole motor config into m1
cfg show m1                     # review it
cfg save                        # persist
```

| Profile         | Hardware                                                               | Status         |
|-----------------|------------------------------------------------------------------------|----------------|
| `rc-wheelchair` | Roboclaw + quadrature encoder + home switch, 12 V wheelchair gearmotor | bench-verified |
| `bts-wiper`     | BTS7960 + AS5600 encoder + home switch, 12 V wiper motor               | bench-tuned    |

A profile sets one motor channel only — station identity and servos are
untouched — and writes nothing to flash until `cfg save`, so trying one
costs nothing. Every profile leaves `homeonstart` **off**; turn it on after
verifying polarity and the switch (step 6 and the dual-motor bring-up
order).

Loading a profile still leaves two things to do: the velocity PID and QPPS
are specific to the individual motor, so run a Motion Studio autotune for
that channel (step 5), and set `travelmax` to the mechanism's real limit.
If your hardware is not listed, work through the steps below and then
consider adding a profile so the next board is one command.

## 1. Roboclaw provisioning (Motion Studio, once per unit)

Do this over the Roboclaw's own USB port. These settings live in the Roboclaw
and are deliberately *not* pushed by the firmware:

- **Control mode:** Packet Serial, **115200 baud**, address **0x80** (128).
- **S-pins** (per the board's Roboclaw cable: S1/S2 = serial RX/TX). The
  home switches sit at the most-CCW (reverse, encoder-decreasing) end of
  travel, so the limit modes are the *reverse* variants:
  - **S3 Mode = `E-Stop`** (RED wire, driven by Pico GPIO28). Use the
    non-latching variant - the firmware latches faults itself and releases
    the line only after `fault ack`. Verify: with the firmware in FAULT (or
    the Pico unpowered), the Roboclaw must refuse to drive.
  - **S4 Mode = `Motor 1 Limit(Rev)`** (WHITE wire) - hardware-stops reverse
    motion into the switch, still allows the forward backoff move away.
  - **S5 Mode = `Motor 2 Limit(Rev)`** (GREEN wire).
  - **Invert: unchecked** for all three (pins are active-low by default,
    matching the normally-open-to-ground switch wiring).
  - Do **not** use `Home(Auto)` - that makes the Roboclaw drive the motor at
    startup on its own; homing is owned by the Pico state machine.
  - Precondition: Roboclaw-forward = encoder counts up = away from the home
    switch (step 6). If forward drives toward the switch, swap motor leads.
- **Battery cutoffs:** main battery min/max for your supply.
- **Encoder mode:** quadrature (default).

What the firmware *does* push into the Roboclaw at every boot: the velocity
PID (`velkp/velki/velkd/velmaxqpps`). Anything you tune in Motion Studio but
don't copy into `cfg` is overwritten at the next boot (step 5).

## 2. Board identity

```
cfg set station 6           # RS485 station ID for this figure (1-254)
cfg set rcaddr 128          # only if the Roboclaw address was changed
```

## 3. Motor type and attachments (per motor: m1., m2.)

```
cfg set m1.type roboclaw    # roboclaw | bts7960 | none (no motor fitted)
cfg set m1.encoder quad     # quad (via Roboclaw) | as5600 | none
cfg set m1.endstop none     # none | switch (homing/limit switch wired)
```

These three choices decide what the channel can do. Read the next section
before picking them.

---

# Modes of operation

## The three control modes

| Mode                   | Command               | Needs feedback?                                                   | Clamped by                                                |
|------------------------|-----------------------|-------------------------------------------------------------------|-----------------------------------------------------------|
| **Duty** — open loop   | `jog mN duty <±%>`    | no                                                                | nothing but the endstop interlock. **Not** travel-limited |
| **Velocity** — deg/s   | `jog mN vel <±deg/s>` | closed loop needs an encoder; without one it becomes duty (below) | `maxvel`, `accel`                                         |
| **Position** — degrees | `jog mN pos <deg>`    | **yes, required**                                                 | `travelmin`/`travelmax`, `traversevel`                    |

Duty is the bring-up mode: it bypasses every loop, so it cannot run away
and is how polarity is verified. It is also the only mode that ignores
travel limits, so treat it as a bench tool rather than a show mode.

## Valid feedback combinations

| `encoder` | Works with | How it is read                                                                                                 |
|-----------|------------|----------------------------------------------------------------------------------------------------------------|
| `quad`    | `roboclaw` | Encoder wired to the Roboclaw, which closes the velocity loop itself. The Pico reads position back over serial |
| `as5600`  | `bts7960`  | I²C to the Pico, which closes **both** the velocity and position loops                                         |
| `none`    | either     | Open loop only — see below                                                                                     |

The two are not interchangeable: a quadrature encoder has no path to the
Pico, and the AS5600 has no path to the Roboclaw.

## What each configuration can do

| Configuration        | Duty | Velocity         | Position    | Homing        | Animation steps            |
|----------------------|------|------------------|-------------|---------------|----------------------------|
| `roboclaw` + `quad`  | yes  | closed loop      | yes         | with a switch | all                        |
| `roboclaw` + `none`  | yes  | **refused**      | **refused** | no            | none usable                |
| `bts7960` + `as5600` | yes  | closed loop      | yes         | with a switch | all                        |
| `bts7960` + `none`   | yes  | open loop → duty | no          | no            | `VELOCITY`, `STOP`, `NONE` |

## Running without an encoder

`bts7960` + `encoder none` is a fully supported way to drive something that
only ever spins — a wheel, a fan, a bike prop. The Pico has no feedback, so
it maps a velocity request straight to duty:

```
duty % = (commanded deg/s ÷ maxvel) × 100
```

`maxvel` is therefore your "full duty" reference. With `maxvel 360`, a
commanded 180 deg/s is 50 % duty and 72 deg/s is 20 %. Show intensity scales
it as usual, so `sim anim run 50` halves the duty.

Writing an animation for such a motor: use `AnimAct::VELOCITY` steps, whose
`.deg` value is then effectively "duty × maxvel ÷ 100". Station 3
(Generator) is exactly this pattern. `STOP` gives zero drive and `NONE`
leaves the channel to its idle policy.

Consequences to expect:

- `pos` and `vel` in `mot` read **0 permanently** — there is nothing to
  measure them with.
- Position commands are refused, and a `POSITION` animation step on such a
  motor **silently does nothing**: the step waits out its arrival deadline
  and moves on. If you mix an open-loop motor with a closed-loop one in the
  same program, give the open-loop channel `VELOCITY` or `NONE`.
- Homing is impossible (no reference to establish), so set `endstop none`
  and `homeonstart off`.
- Runaway detection is disabled, correctly — there is no measurement to
  compare against a command.
- On `bts7960`, `idle coast` still **brakes**, because the board does not
  route the driver enable lines. A wheel that should freewheel when the show
  stops will instead stop abruptly.

> **`roboclaw` + `encoder none` is duty only, and the firmware enforces it.**
> The Roboclaw closes its velocity loop on its own encoder. With none
> fitted, a velocity or position command would give it an error it can never
> reduce, so it would wind up to full output — and the `MOTOR RUNAWAY`
> detector cannot catch that, because it is disabled when there is nothing
> to measure. Such a channel therefore **refuses velocity and position
> commands** and only ever sends duty on the wire; `jog … vel` and
> `jog … pos` are refused with an explanation, and `VELOCITY` or `POSITION`
> animation steps do nothing. Use `jog … duty`, or prefer `bts7960` for
> open-loop props, where a velocity request maps safely to duty.

## Homing requirements

Homing needs **all three**: an encoder (a reference to record), `endstop
switch` (something to home against), and `homeonstart on` (or a console
`home`). Missing any one and the axis simply does not home — `status` says
which. See step 7 for the sequence and the coupled timeout settings.

---

## 4. Rotation calibration

Counts per output-shaft rev = `cpr × gearratio`.

```
cfg set m1.cpr 1600         # counts per MOTOR shaft rev = encoder PPR x 4
cfg set m1.gearratio 21.5   # motor revs per output rev; 1.0 if encoder on output
```

Worked example — wheelchair motor, 400 PPR encoder, 21.5:1 gearbox:

```
cfg set m1.cpr 1600
cfg set m1.gearratio 21.5        # -> 34400 counts per output rev
```

**Verify:** rotate the output shaft exactly one revolution by hand. `mot`
must show the encoder change ≈ cpr × gearratio counts and `pos` change
≈ 360.0 deg. This one test proves both values.

## 5. Velocity PID (Motion Studio autotune → cfg)

1. **Disconnect the Pico↔Roboclaw serial cable** (or power the Pico off) —
   the firmware re-commands each motor every 40 ms and will fight autotune.
2. In Motion Studio run velocity autotune for each motor (motor must be free
   to spin). Note the resulting **P, I, D and QPPS** values.
3. Reconnect, then transfer:

```
cfg set m1.velkp 2.08748         # substitute your autotune P
cfg set m1.velki 0.26935         # your autotune I
cfg set m1.velkd 0               # your autotune D
cfg set m1.velmaxqpps 8600       # your measured free-run speed (scales the PID)
cfg save
```

4. Reboot with serial connected, then *Read Settings* in Motion Studio: the
   velocity PID it shows must equal your `cfg` values. That proves the boot
   push chain.

## 6. Polarity

Convention: positive command = encoder counts up = `pos` increases.

There are **two independent** things to get right, and one setting for each:

| Problem                               | Symptom                                                                                  | Fix                                |
|---------------------------------------|------------------------------------------------------------------------------------------|------------------------------------|
| Motor and encoder disagree            | Positive drive makes counts go **down**. Closed loop has positive feedback and runs away | Fix the *relationship* — see below |
| The whole channel faces the wrong way | Drive and counts agree, but the figure moves the opposite way to the show                | `cfg set m1.invert on`             |

`invert` flips command **and** feedback together, so it redefines which way
is "forward" for the mechanism while leaving the two consistent. It cannot
fix a disagreement between them — flipping both preserves the mismatch.

To fix a disagreement:

1. `manual on`, `jog m1 duty 10`, and watch `enc` in `mot` while it turns.
   Positive duty must raise the count.
2. If it falls, correct it by **one** of:
   - **Quadrature (Roboclaw):** swap that encoder's A/B leads, or the motor
     leads. This must be fixed in hardware — the Roboclaw closes its
     velocity loop on its own encoder, so no firmware setting can help, and
     `encinvert` is ignored on a roboclaw channel.
   - **AS5600 (BTS7960):** `cfg set m1.encinvert on`. The AS5600 is I²C, so
     there are no A/B leads to swap and its polarity is fixed by the magnet
     and a DIR pin the board does not route — this setting is the remedy.
     Swapping the motor leads works too.
3. Re-check with the same duty jog before enabling closed loop; a remaining
   disagreement trips `MOTOR RUNAWAY` within three seconds of a velocity or
   position command.

## 7. Motion behavior

```
cfg set m1.idle coast        # coast = fully free when not commanded (default)
                             hold  = servo zero velocity (gravity-loaded axes)
cfg set m1.travelmin 0       # position-command clamp, output-shaft degrees
cfg set m1.travelmax 355
cfg set m1.traversevel 90    # default speed for position moves, deg/s
cfg set m1.accel 200         # accel/decel ramp for all velocity commands, deg/s^2
cfg set m1.maxvel 360        # absolute speed clamp, deg/s - set at/below free-run
cfg set m1.jog vel           # manual-screen knob mode: duty | vel | pos
```

Position outer-loop PID (runs on the Pico; defaults are gentle starting
values — tune after first motion):

```
cfg set m1.poskp 3.0
cfg set m1.poski 0.0
cfg set m1.poskd 0.0
```

Homing sequence: seek toward the switch at `homespeed` → settle → advance
back off the switch by `homeoffset` → **zero there**. Zero is therefore a
standoff position clear of the switch, so an animation commanding 0° can
never re-trigger it. Set `homeoffset` comfortably larger than the distance
your switch needs to release (5–10° is typical); homing keeps moving until
the switch actually releases even if the offset is set too small.

`homeoffset 0` skips the back-off: the axis stops on the switch and zeroes
there. Use it where home is the mechanism resting against its sensor (the
crane's anvil on the magnet), and set `endstophit rest` so sitting on the
switch is not counted as a strike. The switch still blocks motion further
toward it.

Homing (requires `endstop switch`). **These three are coupled:**
`hometimeout` covers the whole sequence, so it must outlast the worst-case
seek — roughly `homedist / homespeed`, plus margin. Lowering `homespeed`
without raising `hometimeout` aborts healthy homing with a `HOME TIME`
fault; the console warns when you set them inconsistently.

```
cfg set m1.homeonstart on    # home this motor during startup
cfg set m1.homedir cw        # direction it travels seeking the switch
cfg set m1.homespeed 30      # creep speed, deg/s
cfg set m1.hometimeout 20    # abort + fault after this many seconds
cfg set m1.homedist 400      # abort + fault after this much travel, deg
cfg set m1.homeoffset 5      # after tripping the switch, advance this far
                             back off it - that point becomes 0 deg
```

### Stored zero (no endstop, BTS7960 + AS5600)

Without a home switch, 0° is wherever the shaft sat at power-up - so a
power cut with the mechanism off-centre shifts the whole show. The AS5600
is absolute over one turn, so the board can instead remember the chip's
angle at your chosen zero and take its position from it on every boot:

```
manual on
jog m2 duty 15               # (or vel/pos) bring the linkage to its zero point
jog stop
zero m2                      # this position is now 0 deg   (zero m2 45 = "this reads 45")
cfg save                     # keep it through a power cycle
zero                         # show the stored zero and the live reading
zero m2 clear                # forget it (back to power-up zero after save + reboot)
```

- Only valid while the axis's whole travel fits inside **one encoder
  turn** (360 / `gearratio` degrees) - the angle repeats every turn, and
  the boot position is taken as the one nearest the middle of
  `travelmin..travelmax`. An axis that runs many turns (a belt track)
  must home on a switch instead; `zero` warns if the travel is too long.
- Set `travelmin`/`travelmax` around the new zero (e.g. -70 / 70 for a
  centred linkage) - the program's positions are measured from it.
- `zero` refuses outside MANUAL, and on a channel without an AS5600.
- The value is stored as `mN.zeroset` / `mN.zeroraw`, so a config capture
  carries it - but it records where **this board's** magnet sits. After
  re-seating a magnet or rebuilding the linkage, zero again.
- On an axis that also homes, homing re-zeros on the switch and replaces it.

## 8. Servos (s3., s4.)

```
cfg set s3.min 0             # command clamp, degrees
cfg set s3.max 180
cfg set s3.startup 90        # position taken during startup
cfg set s3.slew 90           # max slew rate, deg/s
```

`s3` is Servo 1 (GPIO26, J8); `s4` is Servo 2 (GPIO27, J5). With the motors
idle, `manual on` then `jog s3 <deg>` moves a servo; `jog s3 stop` ends it.

### Checking a servo's PWM without a scope

A debug build can time a servo output itself. It is off in normal builds, so
it costs nothing in the field.

1. In `platformio.ini`, uncomment `;   -D SERVO_PULSE_MEASURE` under
   `build_flags` (delete the `;`), then build and flash over USB or RS485.
2. On the console:

   ```
   manual on
   jog s3 90
   servo measure s3
   ```

   ```
   s3 (GPIO26): high 1500 us (1498..1502), period 20000 us (19998..20002) = 50.0 Hz, 5 cycles
     firmware angle 90 deg -> expected 1500 us, period 20000 us (50 Hz)
   ```

   The first line is what the pin does; the second is what the firmware asked
   for. They should agree to a few µs (interrupt jitter shows in the
   min..max spread). Expect 1000 µs at 0°, 2000 µs at 180°, every 20 ms.
3. Comment the line out again and reflash when done.

What it tells you:

- **`stuck LOW` / `stuck HIGH`** - no PWM. Check `sN.type` is `servo` (the
  command warns if it is `none`), then the settings and wiring.
- **Pulses look right but the servo does not move** - the fault is past the
  Pico: the 1 kΩ series resistor, trace, connector, or servo power. J8 and
  J5 carry no V+, so the servo needs its own 5-6 V supply with a common
  ground.

The measurement is taken at the Pico pin, so it proves timing, not the
connector.

## 9. Save and verify persistence

```
cfg save
reboot
cfg show
```

Everything must read back. `faults` should show no `NVM DEFAULTS` entry.

## 10. First motion checklist

Motor free to rotate, hands clear, `mot` in one eye:

1. `status` — state LOCAL (or REMOTE), no faults, `bus: online` in `mot`.
2. `manual on`
3. **Open loop first:** `jog m1 duty 10` — correct direction, counts up.
   `jog m1 stop`.
4. **Closed-loop velocity:** `jog m1 vel 30` — `mot` shows `vel` settling
   near 30 dps. Raise gradually. `jog m1 stop`.
5. **Position:** `jog m1 pos 90` — moves at `traversevel`, settles at 90 deg
   without hunting. If it oscillates, lower `poskp`; if it crawls the last
   degrees, raise `poskp` slightly or add a little `poski`.
6. `jog stop`, `manual off`, `cfg save` for anything you touched.

**Safety cross-checks while jogging:** pull the Pico↔Roboclaw serial cable —
motor must stop within ~a second (comm fault → FAULT state → E-stop line low →
Roboclaw halts in hardware). Replug, `fault ack` to recover.

---

## Worked example: station 6, wheelchair motor on M1

A bench-verified configuration: one wheelchair motor on a Roboclaw (400 PPR
quadrature encoder, 21.5:1 gearbox, home switch at the most-CCW end of
travel), no second high-power motor fitted, running the station 6 Robot
program. For a station driving both motors, add the motor 2 block from the
next section.

```
# --- board identity -------------------------------------------------------
cfg set station 6               # runs the Robot program
cfg set rcaddr 128
cfg set autorun off             # do not self-start when the master is silent

# --- motor 1: rotation calibration ---------------------------------------
# 400 PPR x 4 edges = 1600 counts/motor rev; 21.5:1 -> 34400 counts/output rev
cfg set m1.type roboclaw
cfg set m1.encoder quad
cfg set m1.cpr 1600
cfg set m1.gearratio 21.5
cfg set m1.invert off

# --- motor 1: velocity PID (Motion Studio autotune, pushed at boot) -------
cfg set m1.velkp 2.08748
cfg set m1.velki 0.26935
cfg set m1.velkd 0
cfg set m1.velmaxqpps 8600      # measured free-run speed

# --- motor 1: motion shaping (free-run is ~90 deg/s at 8600 QPPS) --------
cfg set m1.accel 150            # deg/s^2 ramp
cfg set m1.maxvel 85            # absolute clamp, just under free-run
cfg set m1.traversevel 10       # default speed for manual position jogs
cfg set m1.idle coast           # fully released when not commanded
cfg set m1.jog vel

# --- motor 1: position loop ----------------------------------------------
cfg set m1.poskp 3.0
cfg set m1.poski 0
cfg set m1.poskd 0

# --- motor 1: homing and travel ------------------------------------------
cfg set m1.endstop switch
cfg set m1.homeonstart on
cfg set m1.homedir ccw          # seek reverse, toward lower counts
cfg set m1.homespeed 10         # gentle approach - softens switch impact
cfg set m1.hometimeout 60       # must cover homedist / homespeed
cfg set m1.homedist 400         # abort limit, beyond full travel
cfg set m1.homeoffset 10        # advance this far off the switch, then zero
cfg set m1.travelmin 3          # deg
cfg set m1.travelmax 190        # the mechanism's real upper limit

# --- motor 2: not fitted --------------------------------------------------
cfg set m2.type none            # no driver, no bus traffic, programs skip it

cfg save
```

Sanity numbers this implies:

- 34400 counts per output rev = **95.56 counts/deg**
- `velmaxqpps 8600` = a free-run top speed of **~90 deg/s** (~15 output RPM),
  which is why `maxvel` is 85 and the Robot program's 45 deg/s steps run
  comfortably within it
- `homespeed 10` deg/s = ~956 QPPS at the Roboclaw, and a worst-case home of
  190° therefore takes ~19 s — hence `hometimeout 60`
- After homing, 0° sits 10° clear of the switch, so the Robot program's
  return to 0° cannot re-trigger it

Settings that must be kept consistent with each other on any board:

| If you change…     | Also check…                                                                            |
|--------------------|----------------------------------------------------------------------------------------|
| `homespeed` (down) | `hometimeout` — it must exceed `homedist / homespeed`; the console warns if it doesn't |
| `homeoffset`       | must be larger than the distance your switch needs to release                          |
| `travelmax`        | it is the safety clamp for every animation step and remote command                     |

---

## Dual motor with home switches

A station driving two high-power motors — the Robot program's head and arms,
for example — where both are on the Roboclaw and both have home switches.
Motor 2 needs the same treatment as motor 1; nothing is inherited.

### Provisioning differences

In Motion Studio, alongside the motor 1 items in step 1:

- **Run velocity autotune separately for M2.** The PID is per channel;
  motor 2's gains and QPPS are its own even with identical motors.
- **S5 Mode = `Motor 2 Limit(Rev)`** (S4 is motor 1, S3 stays E-Stop).
  Invert unchecked.

On the board, motor 2's home switch goes to **GPIO11** (motor 1 uses GPIO10).

### Motor 2 configuration

The same block as motor 1, with `m2.` in place of `m1.`. Paste as-is for a
second wheelchair motor identical to the first, then adjust the four marked
lines to match your actual motor.

```
# --- motor 2: rotation calibration ---------------------------------------
# 400 PPR x 4 edges = 1600 counts/motor rev; 21.5:1 -> 34400 counts/output rev
cfg set m2.type roboclaw
cfg set m2.encoder quad
cfg set m2.cpr 1600              # adjust: your encoder PPR x 4
cfg set m2.gearratio 21.5        # adjust: motor revs per output rev
cfg set m2.invert off

# --- motor 2: velocity PID (Motion Studio autotune, pushed at boot) ------
# adjust all four: run autotune on the M2 channel, these are motor 1's
cfg set m2.velkp 2.08748
cfg set m2.velki 0.26935
cfg set m2.velkd 0
cfg set m2.velmaxqpps 8600       # measured free-run speed

# --- motor 2: motion shaping ---------------------------------------------
cfg set m2.accel 150             # deg/s^2 ramp
cfg set m2.maxvel 85             # adjust: absolute clamp, just under free-run
cfg set m2.traversevel 10        # default speed for manual position jogs
cfg set m2.idle coast            # fully released when not commanded
cfg set m2.jog vel

# --- motor 2: position loop ----------------------------------------------
cfg set m2.poskp 3.0
cfg set m2.poski 0
cfg set m2.poskd 0

# --- motor 2: homing and travel ------------------------------------------
cfg set m2.endstop switch
cfg set m2.homeonstart on
cfg set m2.homedir ccw           # seek reverse, toward lower counts
cfg set m2.homespeed 10          # gentle approach - softens switch impact
cfg set m2.hometimeout 60        # must cover homedist / homespeed
cfg set m2.homedist 400          # abort limit, beyond full travel
cfg set m2.homeoffset 10         # advance this far off the switch, then zero
cfg set m2.travelmin 3           # deg
cfg set m2.travelmax 190         # adjust: the mechanism's real upper limit

cfg save
```

The four lines to adjust for a different motor are `m2.cpr`,
`m2.gearratio`, the velocity PID group (`velkp`/`velki`/`velkd`/
`velmaxqpps`, from an autotune of the **M2** channel — the PID is per
channel, so these are not shared even between identical motors), and the
mechanism's real `m2.maxvel` and `m2.travelmax`.

### Bring-up order

Verify motor 2 on its own before letting both home together:

1. `cfg set m2.homeonstart off` — temporarily, so a reboot during
   verification cannot start a homing move on an unverified axis. Turn it
   back on at step 5.
2. `manual on`, `jog m2 duty 10` — confirm the direction is correct and
   `mot` shows m2's encoder counting **up**, away from its switch. Fix
   physically, or with `m2.invert`, before going further.
3. `jog m2 vel 30`, then `jog m2 pos 90` — same escalation as motor 1.
4. Press m2's switch by hand and confirm `status` shows
   `endstop m2: TRIPPED`, and that a jog toward the switch is refused while
   it is held (the directional interlock).
5. `cfg set m2.homeonstart on`, `cfg save`, `reboot` — both motors now home.

### What changes with two motors

- **Both motors home simultaneously**, doubling peak current at exactly the
  moment brownouts are most likely. If homing misbehaves only when both are
  enabled, suspect the supply before the firmware.
- **The serial bus runs at full load.** With one motor configured, half the
  transaction slots were skipped; with two, all eight are used at 200
  transactions/second. Watch `tx errs` in `mot` and the worst loop time in
  `status` after enabling m2.
- **Animation steps wait for both motors to arrive.** A mis-calibrated or
  stalled motor 2 stretches every step of the program; `anim` showing a step
  that will not advance is the symptom.
- **Each motor has its own travel limits and zero.** They are independent
  mechanisms — a shared program simply commands both, and each clamps to its
  own configured range.

## BTS7960 configuration

The same board and the same firmware drive BTS7960 modules instead of a
Roboclaw — only wiring and config differ. Skip step 1 (no Roboclaw to
provision) and set:

```
cfg set m1.type bts7960
cfg set m1.encoder as5600      # or none for open-loop velocity only
cfg set m1.cpr 4096            # AS5600 is 12-bit: 4096 counts per encoder rev
cfg set m1.gearratio 21.5      # motor revs per output rev
cfg save
```

Differences that matter when moving settings between the two backends:

- **`velkp/velki/velkd` mean different things.** On Roboclaw they are the
  *Roboclaw's* gains in the QPPS domain (pushed to its EEPROM). On BTS7960
  they are *Pico* gains mapping deg/s error to duty percent — start small
  (e.g. `velkp 0.5`, `velki 0.2`, `velkd 0`) and tune on the bench.
  `poskp/poski/poskd`, `accel`, `maxvel`, `travelmin/max` and
  `traversevel` mean the same on both.
- **`idle coast` cannot truly freewheel.** The board routes only the two
  PWM lines to each module (enables are strapped on the module), so both
  lines low is a *brake*. Coast and stop therefore behave alike here.
- **`encoder none`** runs open loop: velocity commands map proportionally
  to duty against `maxvel`, and position commands are refused (no
  reference to servo to). Homing needs an encoder plus an endstop.
- **AS5600 health** is supervised: a missing/weak/too-strong magnet or a
  dead I2C bus raises the `ENCODER M1`/`ENCODER M2` critical fault after
  0.1 s. `mot` shows `enc ok` or `enc FAULT` per motor.
- **`enc` says *why*.** "ENCODER M1" covers three unrelated jobs — seat a
  connector, fix wiring, move a magnet — so `enc` reports which one. The
  fork is whether the chip answered a STATUS read:

  | `enc` says | Meaning | Do this |
  |---|---|---|
  | `chip: REPLIED`, `MD=0` | Wiring is good; no magnet in range | Fit the magnet, check it faces the die |
  | `chip: REPLIED`, `ML=1` | Wiring is good; air gap too large | Close the gap (target ~0.5–3 mm) |
  | `chip: REPLIED`, `MH=1` | Wiring is good; magnet too close | Open the gap |
  | `chip: SILENT`, both lines `HIGH` | Bus healthy but empty — nothing at 0x36 | Seat the connector, check 3V3, check SDA/SCL are not swapped |
  | `chip: SILENT`, a line `LOW` | A line is held down; pull-ups cannot release it | Look for a short to ground, an unpowered sensor clamping the bus, or the wrong GPIO |

  The idle SDA/SCL levels are sampled by the driver itself (with pull-ups
  applied, while the bus is torn down after a failure), so a stuck line is
  visible without a scope.
- **Turning the encoder off releases the fault.** `cfg set mN.enc none` drops
  the channel to open loop and clears `ENCODER MN`, so a board with a dead
  sensor can still be jogged on duty and driven on velocity while you wait for
  a replacement. Position commands and homing stay refused — there is no
  reference to servo to.
- **Attaching an encoder needs a reboot.** The channel's hardware is chosen
  once at start-up, so setting `mN.enc as5600` on a board that booted without
  one brings up no I2C bus. `enc` reports `NOT POLLED` rather than a bus error.
  `cfg save`, then reboot.

The bring-up sequence (steps 6–10) is otherwise identical: check polarity
open loop with `jog m1 duty 10`, then velocity, then position.

## Station animation programs

The board plays the program matching its `station` ID. Programs live as data
tables in [`src/animation/Stations.cpp`](../src/animation/Stations.cpp) —
adding a station is a table entry, not new code. Currently defined:

| Station | Name      | Motion                                                                |
|---------|-----------|-----------------------------------------------------------------------|
| 3       | Generator | both motors rotate continuously at 60 deg/s                           |
| 4       | Crane     | winch (M1) homes anvil-up to the magnet switch, then lowers the anvil 1800°; rests 10 s; knife switch (S3, 270° servo) on, 5 s; anvil lifts to 0°, holds 10 s; switch off, 5 s; repeat |
| 5       | Plant     | grow light on a garage door track (M1, BTS7960 + AS5600, position 0 (home) ↔ 3200°, needs homing) and plant (S3, ±60°), paced by the light: left aligned (3 s); light heads right, plant chases once it is 25 % along; wait until both arrive; right aligned (3 s); the same leftwards; repeat |
| 6       | Robot     | both motors sweep 0 → 180° with a 1 s hold at each end, servos mirror |
| 7       | Cheer Meter | crowd cheer meter gauge: the needle (M1, BTS7960 + AS5600, position) points to the show value - 0-100 % over 0-120° - moving to each new value in one S-curve move (eased start and landing, 75 deg/s top, ~3 s full scale) and then resting braked once within 2° - it trades the last degree of pointing for stillness; a ±15° live wobble of small moves every ~2.5 s, fading out near the stops; when the master is silent (link timeout, autorun on) it plays a demo - 0 → 100 % in ~3 s, rest 1 s, back to 0 in ~3 s, rest 1 s, repeat - and follows the master again as soon as it talks; `m1.friction 10` keeps slow motion from stick-slipping. Zero the needle on the 0 % mark with `zero m1` + `cfg save` |
| 8       | Lion      | rests 10 s with the lion actuator (M2, open loop, no encoder) retracting; coil (M1) rises, then the lion extends on a timer with strobes (S3) on; mane (S4) lifts once tilted; holds 10 s; coil lowers, and at 80 % height effects go off and the lion retracts |
| 9       | Sign Flipper | figure holding a cheer sign on a crank arm: motor 1 turns continuously at 90 deg/s × show intensity |
| 20      | Volcano | stand-alone satellite, not on the float bus: a bird circles a volcano. M1 (Roboclaw + quad encoder, no endstop) turns continuously at the knob speed. It has a single screen: click = run / stop, turn = 1-10 RPM in 0.5 steps, 5 RPM at power-up; it boots running when autorun is on. Speed changes and stops ramp at `m1.accel 9` (1.5 RPM/s), and `m1.idle hold` makes a stop a ramp down. Ignores the master |

How a program is written — **all four channels in every step**. Each field
is an array indexed by channel: `[0]`/`[1]` are motors 1/2, and the servo
arrays are servos 3/4.

```
.act        motor: POSITION | VELOCITY | DUTY | STOP | NONE (goes limp - idle policy)
.deg        motor: absolute degrees (POSITION), deg/s (VELOCITY), or
            open-loop percent -100..+100 (DUTY - no encoder needed)
.speed      motor: traverse deg/s at 100% intensity; 0 = its traversevel
.servoAct   servo: MOVE | NONE (holds its current angle)
.servoDeg   servo: absolute degrees
.servoSpeed servo: slew deg/s at 100% intensity; 0 = its configured slew
.durationMs 0 = until every commanded channel arrives (servos included)
            n = hold n milliseconds
            ANIM_FOREVER = never advance (continuous motion)

optional - leave out unless needed:
.fixedSpeed motor: true = .speed ignores show intensity
.passMotor  1 or 2: an arrival step ends as soon as that motor passes
.passDeg    passDeg heading for its target, without waiting for the rest
```

A pass-point step lets one axis's progress cue the others mid-move. Station
8 lowers the coil in a step with `.passMotor = 1, .passDeg = 80 % height`;
the next step keeps the coil heading for the same target, so it never
pauses, while switching the effects off and starting the lion down.

A `DUTY` motor has no feedback, so an arrival step never waits for it -
give its moves a timed step long enough for the full travel. Station 8
drives its lion actuator at ±100 % for `kTiltTravelMs`, relying on the
actuator's own end-of-travel cutoffs. Such a motor is set to
`encoder none`, `endstop none`, `homeonstart off` (homing needs feedback).

**Channels are independent within a step and synchronised by the step.**
Writing different targets per channel gives counter-motion that still lands
together — station 6 sweeps the head one way while the arms go the other,
with each servo following its own motor. The program never advances to the
next beat until the current one's end condition is met, so no channel drifts
out of phase with the others even at different speeds.

Two details that catch people out:

- `NONE` on a **motor** means "leave it alone", so it follows its idle
  policy and goes limp. To hold a motor still while another moves, repeat
  its current target as a `POSITION` step, or use `STOP`. `NONE` on a
  **servo** simply holds its last angle, since servos hold by nature.
- Both motors share one timeline. To give one channel more beats than
  another, express it on the common timeline with holds.

Other program facts:

- **Position steps are absolute degrees** on the output shaft, and each
  step names its own traverse speed in deg/s (0 = use the motor's
  `traversevel`). Steps end either when the motors arrive (`durationMs 0`)
  or after a fixed hold.
- **Travel limits are the safety clamp.** A step is constrained to
  `travelmin`..`travelmax`, so a program can never drive a figure past its
  configured limits — set those to the mechanism's real range.
- **Show intensity scales speed only.** Targets are always reached; dwell
  times are deliberately not scaled, so slowing a show stretches the moves
  but not the pauses.

Where the show state comes from:

- **Master online** (`REMOTE`): run/stop/intensity arrive over RS485.
- **Master silent** (`LOCAL`): behaviour depends on `autorun`.
- A station ID with no program keeps its motors idle; `anim` lists which
  IDs are defined.

```
cfg set autorun off      # (default) stay as last commanded when the master
                         goes silent - a board that has not been told to
                         run stays still through boot and homing
cfg set autorun on       # perform the program locally at its default
                         intensity whenever the master is silent, so a cut
                         cable or dead controller never stops the figure
```

### When a homed axis strikes its home switch

After homing, 0° sits `homeoffset` clear of the switch, so a homed axis
should never reach it again. If it does — someone leans on the figure, a
bump on the road, a coupling slips — the position reference is suspect.
What happens next is configurable:

```
cfg set endstophit rehome    (default) re-establish zero and carry on
cfg set endstophit fault     stop everything until an operator acknowledges
cfg set endstophit warn      count it and keep running on the old reference
cfg set endstophit rest      the switch is an acceptable resting stop - ignore it
```

`rehome` is the right choice for an unattended float: the station repairs
its own reference and resumes the show rather than standing still until
someone reaches it. Repeated strikes are not cured by re-homing, so more
than three within a minute escalates to a fault — that pattern means a
chattering switch or a mechanism fouling its own limit, which needs a
person. `status` counts the strikes per motor.

Use `fault` on the bench when you want any unexpected contact to stop
everything for inspection. `warn` keeps running on a reference the firmware
knows may be wrong, so a figure could drive to incorrect positions — only
choose it if a wrong position is harmless.

Use `rest` when the mechanism can legitimately settle onto its switch — for
example a heavy mass on an actuator that sags into the limit while idle or
coasting. Contact is not counted as a strike, the encoder count is left
alone (no re-zero), and nothing faults. The interlock still refuses motion
further into the switch, and motion back off it proceeds normally.

**What the Roboclaw does independently:** with S4/S5 set to
`Motor n Limit(Rev)`, it stops that motor when the switch is made *while
moving in reverse*, allows motion away from it, does not latch, and sets a
status warning bit. It is a directional inhibit, not a fault, so it
complements the firmware's own interlock and does not interfere with
re-homing (the release move travels forward).

Set `autorun on` for installed float stations that must keep performing
unattended; leave it off on the bench, during setup, and any time people
may be working on the mechanism. With it off the station still follows the
master normally — and `sim anim run` still works for bench testing.

Bench testing without an animation controller:

```
anim                     current step, what it commands and waits on, recent steps
anim trace on|off        print every step change live, with why it ended
sim anim run 100         start the program as if the master commanded it
sim anim run 50          same choreography at half speed
sim anim stop            stop
sim anim off             release the override back to the master
sim link on|off          force REMOTE / allow LOCAL fallback
```

A `sim anim` command takes an override so a live master's own show state
cannot immediately overwrite it; `sim anim off` hands control back.

### Following a program while debugging

`anim trace on` prints one line per step change, as it happens, naming the
step now running and why the previous one ended:

```
[  12.40 s] step 1/7 rest           <- show started
[  22.41 s] step 2/7 coil rising    <- step 1 timer after 10.0 s
[  41.87 s] step 3/7 lion lifting   <- step 2 arrived after 19.5 s
[  51.88 s] step 4/7 peak hold      <- step 3 timer after 10.0 s
[  61.89 s] step 5/7 coil lowering  <- step 4 timer after 10.0 s
[  65.70 s] step 6/7 lion lowering  <- step 5 passed cue after 3.8 s
```

The reasons are `timer`, `arrived`, `passed cue` (a pass-point step),
`TIMED OUT` and `show stopped`. **`TIMED OUT` is the one to chase**: an
arrival step gave up because a commanded move never reached its target —
a stalled axis, a target outside the travel limits, or a servo that cannot
reach its angle. The program carries on rather than hang, so without the
trace the only symptom is a figure out of step.

`anim` on its own shows the step running now, what each channel is told to
do, and its end condition with live progress — for an arrival step, each
channel's position against its target and whether it has arrived, so you
can see which one the step is waiting on. It also lists the last 8 step
changes, so you can look back after the fact without having had the trace
on. Give steps a `.label` to make all of this read as choreography.

## Troubleshooting

**`mot` shows `bus: OFFLINE`, `fw ''`, `rx bytes 0`, and the Roboclaw is
powered and answering Motion Studio over USB.**

Observed once on the bench (Sept 2026): the Roboclaw stopped transmitting
on S2 entirely while its CPU stayed alive on USB and Packet Serial mode was
confirmed unchanged. Our TX was verified healthy on a scope; nothing came
back. **A Roboclaw power cycle restored it.** Resetting the Pico alone does
not — the fault is inside the Roboclaw.

Root cause unconfirmed; the leading theory is a serial-peripheral lockup
provoked by motor transients, since it appeared during a homing move and
the same session had produced M1 driver-fault blips and a burst of packet
errors on motor start.

Diagnosis order when comms are dead:

1. `mot` → `rx bytes`. Zero means nothing is arriving at all; a climbing
   count means the link is live but garbled (baud/address/noise).
2. Scope the Roboclaw's **S2** pin while the firmware probes at 2 Hz.
   Replies present → our RX path is broken. Silence → it is not accepting
   our packets, or its serial peripheral is hung.
3. Scope **GPIO8** (our TX) for full-amplitude 3.3 V bursts. A line stuck
   low suggests the TVS array (U6) on the serial pair has failed short —
   TVS devices fail short after a transient.
4. Confirm Motion Studio still shows Packet Serial, 115200, address 128.
   The firmware never writes these (commands 28/29 are RAM-only; NVM
   writes need command 94, which it never sends).
5. **Power-cycle the Roboclaw** before concluding hardware damage.

Mitigations worth doing before a float build: route the Pico↔Roboclaw
serial harness away from motor leads, twist TX/RX/GND, add a ferrite on
the motor leads, and consider bulk capacitance at the Roboclaw's B+.
If lockups recur, a future board revision could put the Roboclaw's power
under firmware control so a station can recover itself unattended.

**A motor runs away at full speed when commanded a slow move**, and
`faults` shows `MOTOR RUNAWAY`.

The Roboclaw closes the velocity loop from that channel's encoder. With no
counts arriving — encoder unplugged, wired to the other channel's input —
or with counts running backwards relative to the motor, the velocity error
never shrinks: the PID winds up and drives to full output, so a 10 deg/s
creep becomes a full-speed runaway. The firmware now stops the motor when a
command is not being followed, but the wiring still has to be fixed.

Diagnose it **open loop**, which bypasses the velocity PID and cannot run
away:

1. `manual on`, then `jog m2 duty 5`.
2. Watch `enc` for that motor in `mot`.
   - Not changing → the encoder is not reaching the Roboclaw's input for
     this channel. Check the encoder plug and that M1's encoder is on the
     M1 input, M2's on M2 (the silkscreen on some Roboclaw units has the
     encoder channels swapped — verify by turning one shaft by hand and
     seeing which count moves).
   - Counting **down** under positive duty → feedback is inverted. Swap
     that encoder's A/B leads, or swap the motor leads.
3. `jog m2 stop`, then retry closed loop with `jog m2 vel 10`.

This is exactly what step 2 of the dual-motor bring-up order checks, and
why polarity is verified open loop before homing is enabled.

**Motors hum or creep when idle.** Set `cfg set mN.idle coast` (the
default) so an uncommanded motor is fully released; `hold` servos it to
zero speed and is only for axes that must not backdrive.

**Nothing moves and `anim` shows state FAULT.** Motors coast in FAULT
regardless of show state. Run `faults` to see why, clear the cause, then
`fault ack` to rerun BOOT.

**Homing does not start.** `status` names the reason: it needs both
`mN.endstop = switch` and `mN.homeonstart = on`, and BOOT must not have
faulted first.

## Key reference

| Key | Unit / values | Meaning |
|-----|---------------|---------|
Where a setting's units or applicability depend on the driver, both are
given below. `cfg show` prints only the one matching each channel's actual
type, so you see the real engineering unit for the hardware in front of you:

```
m1.velkp        = 1.100      # BTS: Pico gain, %duty per deg/s
m1.velmaxqpps   = 4096       # BTS: unused - maxvel is the speed clamp here
m1.idle         = coast      # BTS: coast still BRAKES - driver enables are not routed
```

| Key                | Unit / values           | Applies to      | Meaning                                                                                                                    |
|--------------------|-------------------------|-----------------|----------------------------------------------------------------------------------------------------------------------------|
| `station`          | 1–254                   | both            | AnimCom RS485 station ID; selects the animation program. Applies at the next reboot (after `cfg save`)                     |
| `rcaddr`           | 128 default             | **roboclaw**    | Roboclaw packet-serial address                                                                                             |
| `autorun`          | off, on                 | both            | off = stay as last commanded when the master is silent; on = perform locally                                               |
| `endstophit`       | rehome, fault, warn, rest | both            | what to do when a homed axis strikes its switch                                                                            |
| `mN.type`          | roboclaw, bts7960, none | both            | drive electronics, or `none` if no motor is fitted                                                                         |
| `mN.encoder`       | quad, as5600, none      | both            | feedback source — `quad` is read via the Roboclaw, `as5600` via the Pico's I²C                                             |
| `mN.endstop`       | none, switch            | both            | homing/limit switch fitted                                                                                                 |
| `mN.cpr`           | counts                  | both            | counts per motor shaft rev. **RC:** quadrature PPR × 4. **BTS:** 4096 for an AS5600 (12-bit, one turn)                     |
| `mN.gearratio`     | ratio                   | both            | motor revs per output rev                                                                                                  |
| `mN.invert`        | off, on                 | both            | flip logical direction — command **and** feedback together                                                                 |
| `mN.encinvert`     | off, on                 | **bts7960**     | **BTS:** flips the AS5600 sign only. **RC:** ignored — swap encoder A/B or motor leads instead                             |
| `mN.idle`          | coast, hold             | *both, differs* | **RC:** `coast` removes drive, shaft free. **BTS:** `coast` still **brakes** — the board does not route the driver enables |
| `mN.velkp`         | gain                    | *both, differs* | **RC:** Roboclaw gain, QPPS domain, pushed to the controller. **BTS:** Pico gain, **%duty per deg/s**                      |
| `mN.velki`         | gain                    | *both, differs* | **RC:** as above. **BTS:** Pico gain, **%duty per deg** of accumulated error                                               |
| `mN.velkd`         | gain                    | *both, differs* | **RC:** as above. **BTS:** Pico gain, **%duty per deg/s²**                                                                 |
| `mN.friction`      | %duty, 0-100            | **bts7960**     | **BTS:** fixed push added along the commanded motion to cancel gearmotor breakaway friction, so slow moves glide instead of stick-slipping (0 = off). Set below the breakaway duty — too high chatters (station 7 uses 10). **RC:** unused |
| `mN.velmaxqpps`    | QPPS                    | **roboclaw**    | **RC:** encoder counts/sec free-run from autotune; scales the Roboclaw PID. **BTS:** unused — `maxvel` is the clamp        |
| `mN.poskp/ki/kd`   | float                   | both            | Pico position outer-loop PID                                                                                               |
| `mN.travelmin/max` | deg                     | both            | position-command clamp; also the safety clamp for animation steps                                                          |
| `mN.traversevel`   | deg/s                   | both            | default position-move speed                                                                                                |
| `mN.accel`         | deg/s²                  | both            | accel/decel ramp on all velocity commands                                                                                  |
| `mN.maxvel`        | deg/s                   | both            | absolute speed clamp                                                                                                       |
| `mN.jog`           | duty, vel, pos          | both            | manual-mode knob behavior                                                                                                  |
| `mN.homeonstart`   | off, on                 | both            | home this motor during startup                                                                                             |
| `mN.homedir`       | cw, ccw                 | both            | homing seek direction                                                                                                      |
| `mN.homespeed`     | deg/s                   | both            | homing creep speed                                                                                                         |
| `mN.hometimeout`   | s                       | both            | homing abort limit                                                                                                         |
| `mN.homedist`      | deg                     | both            | homing travel abort limit                                                                                                  |
| `mN.homeoffset`    | deg                     | both            | advance this far off the switch after tripping; that point becomes 0°. 0 = zero on the switch (needs `endstophit rest`)                                                    |
| `sN.min/max`       | deg                     | both            | servo command clamp (s3, s4)                                                                                               |
| `sN.startup`       | deg                     | both            | servo startup position                                                                                                     |
| `sN.slew`          | deg/s                   | both            | servo max slew rate                                                                                                        |
