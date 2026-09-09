# Local UI Design

Design for the 128×160 TFT and rotary knob. **This document is the plan; the
code follows it.**

Two principles, both learned from earlier attempts:

- **The interface never locks the operator out.** Every screen is reachable
  in every state. The machine may *bring* a screen forward when something
  happens, but it never prevents navigating away. An operator standing at a
  float needs to halt a homing move or change a setting whenever they decide
  to, not when the state machine permits it.
- **Nothing important lives only on a transient screen.** Anything worth
  reading is reachable after the moment has passed.

---

## 1. Physical budget

The panel is 128 wide × 160 tall, portrait. The font is 6×8 per size step:

| Text size | Chars per line | Line height | Use                             |
|-----------|----------------|-------------|---------------------------------|
| 1         | 21             | 8 px        | everything by default           |
| 2         | 10             | 16 px       | the one value a screen is about |

Every layout is written to **21 characters**. If a label and value don't fit,
the label gets shorter — nothing wraps, nothing overlaps.

### Fixed vertical structure

```
+---------------------+
|  STATE         ST 6 |
+---------------------+
| Status          1/7 |
+---------------------+
|                     |
|  body: 13 rows      |
|  of 21 chars        |
|                     |
+---------------------+
```

| Band      | y range | Height | Contents                                                      |
|-----------|---------|--------|---------------------------------------------------------------|
| Banner    | 0–17    | 18 px  | state name (size 2) and station, background coloured by state |
| Title bar | 18–29   | 12 px  | screen name and ring position, on black                       |
| Body      | 30–159  | 130 px | 13 rows at 10 px pitch, first row at y = 32                   |

The banner answers **"what is the machine doing"**; the title bar answers
**"what am I looking at"**. They never share a row.

Body rows are numbered 0–12 and drawn at `y = 32 + 10n`, so row 12 occupies
y 152–159 and the last row lands exactly on the bottom edge. A row below 12,
or a first row lower than y = 32, runs off the panel and is cut in half.

---

## 2. Navigation model

**One flat ring of seven screens, always available.** Turning the knob moves
through it in every state, including BOOT, HOMING and FAULT.

| Gesture    | Meaning                                                |
|------------|--------------------------------------------------------|
| Turn       | move between screens, or between items once inside one |
| Click      | select / enter / act                                   |
| Long press | back out one level, or return to Status from the ring  |

A screen consumes turns **only while the operator has clicked into it**, so
the ring is always one long press away.

### Auto-surfacing, not locking

When something happens the machine brings the relevant screen forward once,
then gets out of the way:

| Event            | Screen brought forward | Operator can leave? |
|------------------|------------------------|---------------------|
| Homing starts    | Homing                 | yes, immediately    |
| A critical fault | Faults                 | yes, immediately    |
| Boot             | Booting splash         | yes, once past boot |

### The ring

| # | Screen   | Purpose                                                |
|---|----------|--------------------------------------------------------|
| 1 | Status   | all four channels at a glance — the default screen     |
| 2 | Channel  | one channel in detail; click to step M1 → M2 → M3 → M4 |
| 3 | Homing   | homing progress, and start or halt it                  |
| 4 | Manual   | operator drives a channel                              |
| 5 | Faults   | named causes, acknowledge                              |
| 6 | Link     | AnimCom health, station identity, show state           |
| 7 | Settings | editable configuration                                 |

System information that used to be on the boot screen — firmware version,
Roboclaw firmware, encoder health, loop timing — lives on **Link** and
**Settings**, so it is readable long after boot.

---

## 3. The channel status row

Used on Status, and the basis of the Channel screen. The board has four
channels: M1 and M2 are the high-power motors, M3 and M4 the servos.

```
0         1         2
0123456789012345678901
 M1 POS        118.42
>M2 VEL         12.00
```

| Columns | Width | Contents                                  |
|---------|-------|-------------------------------------------|
| 0       | 1     | cursor, `>` when this row is selected     |
| 1–2     | 2     | channel name, `M1`–`M4`                   |
| 3       | 1     | space                                     |
| 4–7     | 4     | status token, left aligned                |
| 8–20    | 13    | numeric value, right aligned              |

The widths sum to exactly 21, so a row fills the panel without wrapping. A
full-width row must start at x ≤ 2, since 21 characters at 6 px is 126 px.

### Status tokens

| Token  | Meaning                                     | Value column shows    |
|--------|---------------------------------------------|-----------------------|
| `NONE` | channel not configured — no driver assigned | `--`                  |
| `HOM`  | homing in progress                          | current position, deg |
| `POS`  | position control                            | current position, deg |
| `VEL`  | velocity control                            | measured speed, deg/s |
| `DC%`  | open-loop duty control                      | commanded duty, %     |
| `STOP` | actively held at zero speed                 | current position, deg |
| `FREE` | released, coasting                          | current position, deg |

`NONE` covers every unused channel: a motor whose `type` is `none`, and a
servo that is not fitted. A channel with no encoder shows `--` in the value
column for the position-based tokens, because it has no position to report.

Colour follows the same rule as everywhere else: green while a channel is
driving, blue when it is deliberately stopped, grey when released or unused,
yellow while homing, red if that channel has a fault.

> **Firmware note:** servos currently have no "fitted" setting, so `NONE`
> cannot yet be shown for M3/M4. This design needs `s3.type` / `s4.type`
> = `servo | none`, matching `mN.type` on the motors.

---

## 4. Screens

Mockups are literal: every box is exactly 21 characters wide between the
borders, and each row is one display row. Notes follow underneath.

### Booting — splash only

Boot lasts well under a second, so nothing here is meant to be read. It
exists to prove the panel, the backlight and the SPI wiring work.

```
+---------------------+
|                     |
|                     |
|   Quad Motor        |
|   Controller        |
|                     |
|   booting...        |
|                     |
|   v2.0.0            |
|                     |
+---------------------+
```

Notes: no banner or title bar — a full-screen splash is also the clearest
possible display self-test. Replaced by Status as soon as BOOT ends.

### Status — ring 1/7, the default

Conveys: what all four channels are doing, and whether the show is running.
This is the screen the board sits on.

Adjustable: **click** puts a cursor on the channel rows; **turn** moves it;
**click** opens that channel on the Channel screen; **long press** backs out.

```
+---------------------+
| LOCAL          ST 6 |
| Status          1/7 |
+---------------------+
| RUNNING             |
| Robot   step 2/4    |
| intensity      40%  |
+---------------------+
| M1 POS       118.42 |
| M2 VEL        12.00 |
| M3 POS       135.00 |
| M4 NONE          -- |
+---------------------+
| master      silent  |
| faults        none  |
+---------------------+
```

Notes: `RUNNING` is the only size-2 text — green while running, blue when
stopped. The `faults` row turns red whenever anything is active, so this
screen alone answers "is it healthy and running".

### Channel — ring 2/7

Conveys: everything about one channel, including the numbers used for
tuning. Adjustable: **click** steps to the next channel (M1 → M2 → M3 → M4).

```
+---------------------+
| LOCAL          ST 6 |
| Channel M1      2/7 |
+---------------------+
| roboclaw + quad     |
+---------------------+
| status    POS       |
| position  118.42    |
| target    120.00    |
| speed      12.30    |
| encoder    11312    |
| command     1176    |
+---------------------+
| home    done homed  |
| endstop open        |
+---------------------+
```

Notes: `command` shows QPPS on a Roboclaw channel and duty percent on a
BTS7960 one. On a servo channel the rows collapse to target, actual and
limits. The two bottom rows are omitted where no endstop is configured.

### Homing — ring 3/7

Conveys: what each motor is doing during a homing run, and how long it has
been at it. Brought forward automatically when homing starts.

Adjustable: **click** starts homing when idle, and **halts it** while it is
running. A halt stops the motors and leaves the axes unhomed — it is an
operator decision, not a fault.

```
+---------------------+
| HOMING         ST 6 |
| Homing          3/7 |
+---------------------+
| M1  seek            |
|     pos     -34.2   |
|     switch  open    |
|                     |
| M2  done   homed    |
|     pos       0.0   |
|     switch  open    |
+---------------------+
| elapsed  12s / 60s  |
|                     |
| click: HALT         |
+---------------------+
```

Notes: banner is yellow throughout homing. The hint row reads `click: HALT`
while running and `click: start homing` when idle, so the same gesture is
always labelled with what it will actually do.

### Manual — ring 4/7

Conveys: which channel is selected, whether it is armed, and its commanded
value. Entering requests MANUAL state; leaving releases it.

Adjustable: **turn** moves the cursor; **click** arms the selected channel
and clicking again releases it; once armed **turn** changes the value in
that channel's jog mode; **long press** releases and leaves.

```
+---------------------+
| MANUAL         ST 6 |
| Manual          4/7 |
+---------------------+
| > M1 vel      12.0  |
|   M2 vel       0.0  |
|   M3 deg     135.0  |
|   M4 deg      45.0  |
+---------------------+
| armed  M1           |
| step   5 deg/s      |
|                     |
| click: arm/release  |
| hold:  exit manual  |
+---------------------+
```

Notes: `>` marks the cursor; the armed row is orange while every other row
stays grey, so exactly one row can look live. Navigating away always
releases every channel.

### Faults — ring 5/7

Conveys: what stopped the machine, by name, and what it did about it.
Brought forward automatically on a critical fault. Adjustable: **click
acknowledges**.

```
+---------------------+
| FAULT          ST 6 |
| Faults          5/7 |
+---------------------+
| ! RCLAW COMM        |
|   ENDSTOP M1        |
|                     |
|                     |
+---------------------+
| motors coasting     |
| E-stop asserted     |
+---------------------+
|                     |
| click: acknowledge  |
+---------------------+
```

Notes: a leading `!` marks a fault that is still active, drawn in red; an
unmarked row is latched history, drawn in yellow. That distinction tells the
operator whether acknowledging can succeed. After a click the hint reports
`acknowledged` or `cause still active` for a couple of seconds.

### Link — ring 6/7

Conveys: is the animation controller talking, how healthy is the link, and
what this station is. Adjustable: nothing.

```
+---------------------+
| LOCAL          ST 6 |
| Link            6/7 |
+---------------------+
| master    silent    |
| last frame   4.2s   |
+---------------------+
| rx frames    1382   |
| crc errors      0   |
| seq gaps        2   |
+---------------------+
| station         6   |
| program     Robot   |
| autorun       off   |
+---------------------+
```

### Settings — ring 7/7

Conveys and adjusts the configuration an operator changes in the field.
Two levels: a group list, then the items in that group.

**Click** enters the list, **turn** moves, **click** edits the selected
item, **turn** changes its value, **click** confirms, **long press** cancels
or backs out. `save` writes to flash and is highlighted whenever RAM
differs from it.

```
+---------------------+
| LOCAL          ST 6 |
| Settings        7/7 |
+---------------------+
| > Station           |
|   Motor 1           |
|   Motor 2           |
|   Servo 3           |
|   Servo 4           |
|   System            |
+---------------------+
|   SAVE      NEEDED  |
+---------------------+
| click: open         |
| hold:  back         |
+---------------------+
```

```
+---------------------+
| LOCAL          ST 6 |
| Set: Motor 1    7/7 |
+---------------------+
| > jog        vel    |
|   idle     coast    |
|   homeonstart  on   |
|   travelmin    0.0  |
|   travelmax  180.0  |
|   traversevel 10.0  |
|   maxvel      85.0  |
|   accel      150.0  |
+---------------------+
| turn: choose        |
| hold: back          |
+---------------------+
```

Notes: groups mirror the console's `cfg` namespaces so the two agree. The
System group holds `autorun`, `endstophit`, firmware version, Roboclaw
firmware string and control-loop timing — the boot-time information that
must remain readable afterwards. Numeric items step by a sensible increment
per field; anything needing fine entry stays on the console, where a
keyboard beats a knob.

---

## 5. Colour rules

The only place colour is decided is `ui/Theme.h`.

| Colour | Means                  | Where it appears                                        |
|--------|------------------------|---------------------------------------------------------|
| Green  | running / healthy      | banner in REMOTE, `RUNNING`, a driving channel          |
| Yellow | transitional / caution | banner in HOMING and LOCAL, latched faults, unsaved cfg |
| Red    | fault                  | banner in FAULT, active faults, a faulted channel       |
| Blue   | idle on purpose        | banner in BOOT, `STOPPED`, a stopped channel            |
| Orange | operator has control   | banner in MANUAL, the armed row                         |
| White  | live data              | values                                                  |
| Grey   | labels, units, hints   | everything not a value, and released or unused channels |

A value is never coloured to mean something a label could say. Colour
carries state; text carries detail.

---

## 6. Redraw rules

- Fields repaint only when their text or colour changes; a full repaint is
  ~40 ms at 8 MHz and would flicker at the 20 Hz refresh.
- Changing screen clears the panel once, then the new screen paints itself.
- Field widths are declared in characters and erase exactly that width, so a
  shorter value can never leave the tail of a longer one behind.
- Nothing outside `Theme.h` names a colour; nothing outside this document
  invents a layout row.

---

## 7. Firmware work this design requires

| Need                       | Why                                                                               |
|----------------------------|-----------------------------------------------------------------------------------|
| `sN.type` = `servo`/`none` | so an unfitted servo can show `NONE` like an unfitted motor                       |
| Homing halt                | operator abort that stops motors and leaves axes unhomed, without raising a fault |
| Homing start on demand     | already exists as `StateMachine::requestHome()`                                   |
| Settings edit steps        | a per-field increment table so the knob can adjust numerics                       |
