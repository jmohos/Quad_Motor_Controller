# Local UI Design

Design for the 128×160 TFT and rotary knob. **This document is the plan; the
code follows it.** The first attempt was written without one and produced
overlapping fields and no way to tell which screen was showing.

---

## 1. Physical budget

The panel is 128 wide × 160 tall, portrait. The font is 6×8 per size step:

| Text size | Chars per line | Line height | Use |
|---|---|---|---|
| 1 | 21 | 8 px | everything by default |
| 2 | 10 | 16 px | the one value a screen is about |
| 3 | 7 | 24 px | not used — too little fits |

Every layout below is written to **21 characters**. If a label and value
don't fit in 21, the label gets shorter — nothing wraps, nothing overlaps.

### Fixed vertical structure

```
 y=0    +---------------------+
        |  STATE         ST 6 |  banner: 18 px, coloured by state
 y=18   +---------------------+
        | Motor 1         2/7 |  title bar: 12 px, black, screen name + place
 y=30   +---------------------+
        |                     |
        |  body: 13 rows      |  rows at 10 px pitch, y = 34 + 10n
        |  of 21 chars        |
        |                     |
 y=160  +---------------------+
```

Two separate bars is the fix for the unusable first attempt: the **banner
answers "what is the machine doing"** and never changes shape, while the
**title bar answers "what am I looking at"**. Previously both fought for the
same row and overlapped.

---

## 2. Navigation model

Two levels, so "where am I" is always recoverable with one gesture.

- **State screens** are chosen by the machine, not the operator. When the
  system is in BOOT, HOMING, or FAULT there is exactly one screen and the
  knob cannot navigate away — nothing else is worth looking at then.
- **The ring** is available only in the operating states (REMOTE, LOCAL,
  MANUAL). Turning steps through it; the title bar shows `n/7` so position
  is always visible.
- **Long press always returns to Run**, from anywhere in the ring. That is
  the "I'm lost" gesture.

Knob grammar, unchanged from the architecture plan and identical on every
screen:

| Gesture | Meaning |
|---|---|
| Turn | move between screens, or between items once inside one |
| Click | select / enter / act |
| Long press | back, cancel, or return to Run |

### State → screen mapping

| System state | Screen shown | Ring available? |
|---|---|---|
| BOOT | Boot | no |
| HOME | Homing | no |
| ONLINE_REMOTE_OP | Run (ring default) | yes |
| OFFLINE_LOCAL_OP | Run (ring default) | yes |
| MANUAL_LOCAL_OP | Manual | yes |
| FAULT | Faults | no |

MANUAL is *entered by navigating to the Manual screen* and asking for
control; leaving that screen releases it. That matches the design notes:
the operator selects local operation through the interface.

### The ring

| # | Screen | Purpose |
|---|---|---|
| 1 | Run | what the show is doing — the default |
| 2 | Motor 1 | everything about M1 |
| 3 | Motor 2 | everything about M2 |
| 4 | Servos | S3/S4 |
| 5 | Manual | operator drives a channel |
| 6 | Link | AnimCom health and identity |
| 7 | Config | the few settings changed in the field |

---

## 3. Screens

Mockups are literal: 21 characters wide, one line per display row.

### Boot — state screen

Conveys: how far startup got, and what was found. Adjustable: nothing.

```
+---------------------+   banner: IDLE blue
| BOOT           ST 6 |
| Starting        --- |
+---------------------+
| settings  v6 loaded |
| roboclaw  online    |
|   fw 4.4.9          |
| m1 roboclaw+quad    |
| m2 roboclaw+quad    |
| endstops  open open |
|                     |
| waiting for bus...  |
+---------------------+
```

### Homing — state screen

Conveys: what each motor is doing right now and how long it has been at it.
Adjustable: nothing (a failure aborts to FAULT on its own).

```
+---------------------+   banner: CAUTION yellow
| HOMING         ST 6 |
| Homing          --- |
+---------------------+
| M1  seek            |
|     pos     -34.2   |
|     switch  open    |
|                     |
| M2  done   homed    |
|     pos       0.0   |
|     switch  open    |
|                     |
| elapsed  12s / 60s  |
+---------------------+
```

### Run — ring 1/7, the default

Conveys: is the show running, what is it playing, where are the axes, is the
master there, are there faults. This is the "one glance" screen.

Adjustable: **click starts/stops the local program** when the master is
silent (OFFLINE_LOCAL). When the master is online it owns the show state and
the click is refused with a brief note — the station must not fight its
controller.

```
+---------------------+   banner: RUN green / CAUTION yellow
| LOCAL          ST 6 |
| Run             1/7 |
+---------------------+
|  RUNNING            |   size 2, green when running, blue when stopped
| Robot  step 2/4 40% |
+---------------------+
| M1 POS  118.4>120.0 |
| M2 POS    2.1>  0.0 |
| S3  135    S4   45  |
+---------------------+
| master   silent     |
| faults   none       |
|                     |
| click: run/stop     |
+---------------------+
```

### Motor 1 / Motor 2 — ring 2/7 and 3/7

Conveys: everything about one axis, including the numbers used for tuning.
Adjustable: nothing — this is the diagnostic view; changes belong in Config
or the console.

```
+---------------------+
| LOCAL          ST 6 |
| Motor 1         2/7 |
+---------------------+
| roboclaw + quad     |
+---------------------+
| mode      POS       |
| pos     118.42      |
| target  120.00      |
| vel      12.30      |
| enc      11312      |
| cmd       1176 qpps |   or "duty  21.4 %" on BTS
+---------------------+
| home    done homed  |
| endstop open        |
+---------------------+
```

### Servos — ring 4/7

Conveys: what each servo is commanded to and where it has slewed to.
Adjustable: nothing here — servo jogging lives on the Manual screen.

```
+---------------------+
| LOCAL          ST 6 |
| Servos          4/7 |
+---------------------+
| S3 target   135.0   |
|    actual   135.0   |
|    limits  0 - 180  |
|                     |
| S4 target    45.0   |
|    actual    45.0   |
|    limits  0 - 180  |
+---------------------+
```

### Manual — ring 5/7

Conveys: which channel is selected, whether it is armed, and its commanded
value. Entering this screen requests MANUAL state; leaving it releases.

Adjustable: **turn** moves the cursor; **click** arms the selected channel
(and clicking again releases it); once armed, **turn** changes the value in
that channel's configured jog mode; **long press** releases and returns to
Run. Navigating away always releases every channel.

```
+---------------------+   banner: MANUAL orange
| MANUAL         ST 6 |
| Manual          5/7 |
+---------------------+
| > M1 vel      12.0  |   '>' cursor; armed row shown in orange
|   M2 vel       0.0  |
|   S3 deg     135.0  |
|   S4 deg      45.0  |
+---------------------+
| armed: M1           |
| step: 5 deg/s       |
|                     |
| click: arm/release  |
| hold:  exit manual  |
+---------------------+
```

### Link — ring 6/7

Conveys: is the animation controller talking, and how healthy is the link.
Adjustable: nothing.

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
| autorun       off   |
| program     Robot   |
+---------------------+
```

### Config — ring 7/7

Conveys: the handful of settings that get changed at a float rather than at
a bench. Everything else stays on the console, where a keyboard beats a knob.

Adjustable: **click** enters the list, **turn** moves, **click** changes the
selected item, **long press** leaves. `save` writes to flash and is
highlighted whenever there are unsaved changes.

```
+---------------------+
| LOCAL          ST 6 |
| Config          7/7 |
+---------------------+
| > station       6   |
|   autorun     off   |
|   endstop  rehome   |
|   re-home now       |
|   save     NEEDED   |   CAUTION colour while dirty
+---------------------+
|                     |
| click: change       |
| hold:  back to run  |
+---------------------+
```

### Faults — state screen

Conveys: what stopped the machine, by name, and what the machine has done
about it. Adjustable: **click acknowledges**.

```
+---------------------+   banner: FAULT red
| FAULT          ST 6 |
| Faults          --- |
+---------------------+
| ! RCLAW COMM        |   '!' = still active, red
|   ENDSTOP M1        |   no mark = latched only, yellow
|                     |
+---------------------+
| motors coasting     |
| E-stop asserted     |
+---------------------+
|                     |
| click: acknowledge  |
+---------------------+
```

---

## 4. Colour rules

Unchanged from the architecture plan, and the only place colour is decided
is `ui/Theme.h`.

| Colour | Means | Where it appears |
|---|---|---|
| Green | running / healthy | banner in REMOTE, "RUNNING", healthy values |
| Yellow | transitional / caution | banner in HOMING and LOCAL, latched faults, unsaved config |
| Red | fault | banner in FAULT, active faults |
| Blue | idle on purpose | banner in BOOT, "STOPPED" |
| Orange | operator has control | banner in MANUAL, the armed row |
| White | live data | values |
| Grey | labels, units, hints | everything not a value |

A value is never coloured to mean something a label could say. Colour
carries state; text carries detail.

---

## 5. Redraw rules

- Fields repaint only when their text or colour changes (a full repaint is
  ~40 ms at 8 MHz and would flicker at the 20 Hz refresh).
- Changing screen clears the panel once, then the new screen paints itself.
- Field widths are declared in characters and erase exactly that width, so a
  shorter value can never leave the tail of a longer one behind. **This is
  what the first attempt got wrong.**
- Nothing outside `Theme.h` names a colour; nothing outside this document
  invents a layout row.
