# Operator Card

One page for someone standing at a figure. Everything here works from the
knob or the USB console; nothing needs a rebuild.

---

## The knob

| Gesture    | Always means                                                          |
|------------|-----------------------------------------------------------------------|
| Turn       | move between screens, or between items once you have clicked into one |
| Click      | select, enter, or act                                                 |
| Long press | back out, or return to Status if you are lost                         |

Seven screens in a ring, reachable in **every** state:
**Status → Channel → Homing → Manual → Faults → Link → Settings**

The banner colour tells you the state from across the room:

| Colour | State                                 |
|--------|---------------------------------------|
| Green  | REMOTE — running under the controller |
| Yellow | LOCAL or HOMING                       |
| Orange | MANUAL — an operator has control      |
| Red    | FAULT — motors coasting, E-stop low   |
| Blue   | BOOT                                  |

## Channel status tokens

| Token  | The channel is…                    |
|--------|------------------------------------|
| `NONE` | not configured — unused            |
| `HOM`  | homing                             |
| `POS`  | holding or moving to a position    |
| `VEL`  | turning at a commanded speed       |
| `DC%`  | driven open loop at a duty percent |
| `STOP` | actively held at zero              |
| `FREE` | released, coasting                 |

---

## Common jobs

**Start or stop the show locally** — Status screen. With the master silent,
the station follows `autorun`; to drive it by hand use `sim anim run 40` on
the console, or set `autorun on` so it performs unattended.

**Home the axes** — Homing screen, click to start. Click again to **halt**;
a halt is not a fault, it just leaves the axes unhomed.

**Move something by hand** — Manual screen. Click to take control, turn to
pick a channel, click to arm it, then turn to drive it. Long press releases.
Walking away from the screen always releases every channel.

**Clear a fault** — Faults screen, click to acknowledge. A row marked `!` is
still active and must be fixed first; an unmarked row is history.

**Change a setting** — Settings screen. Groups mirror the console's `cfg`
names. `SAVE` turns yellow when there is unsaved work.

---

## Console quick reference

Open the monitor at 115200; the prompt appears whenever you connect.

```
status                    state, faults, endstops, homing, loop timing
mot                       every channel plus the Roboclaw bus
enc                       why ENCODER Mx is faulted: chip, bus, or magnet
anim                      program, step + what it waits on, show state, link
anim trace on|off         live log of every step change and why
faults                    active and latched causes, by name

manual on | off           enter or leave manual control
jog m1 vel 30             velocity, deg/s
jog m1 pos 90             position, degrees
jog m1 duty 10            open loop percent - the safe bring-up mode
jog s3 120                servo to an angle, clamped to s3.min..max
jog s3 stop               release one servo (holds where it is)
jog stop                  release everything

home                      re-home every switch-equipped axis
fault ack                 acknowledge, once causes are cleared

cfg show                  every setting, with backend-specific units
cfg set m1.maxvel 300     change one (RAM only)
cfg save                  persist to flash
preset                    list complete motor profiles
preset rc-wheelchair m1   load one into a channel

sim anim run 40           run the program at 40% as if commanded
sim anim stop | off       stop, or hand control back to the master
sim link on | off         pretend the master is present
```

Text after `#` is ignored, so configuration blocks from the setup guide can
be pasted straight in.

**Over RS485, without the USB cable.** Unplug the station's RS485 cable from
the splitter and plug it into a USB-RS485 adapter instead (only one master
may drive the bus), then address the station by its ID:

```
python scripts/rs485_console.py COM13 --station 5                interactive
python scripts/rs485_console.py COM13 --station 5 -c "cfg show"  one command, then exit
```

Every command works as over USB. A station answers only frames addressed to
it, and console traffic does not count as the master being present, so the
station keeps performing (or not) exactly as before you connected.

**Load a new program over RS485**, same connection. Stop the show first -
autorun off, not saved, so the reboot restores it; `manual on` is not
enough on firmware `2.1.0+4fc3149` and older. From the moment the station
accepts the image until it reboots, every motor coasts, so park anything
that needs holding torque.

```
pio run                                                                                       build
python scripts/rs485_console.py COM13 --station 5 -c "cfg set autorun off" -c "manual off"   stop the show
python scripts/rs485_flash.py COM13 --station 5                                               send the last build (~20 s)
```

The station checks the image (length, CRC, that it is this firmware) before
staging it, and installs it on reboot; a power cut at any point leaves it
runnable. There is no rollback - a build that cannot run RS485 needs USB to
recover - so prove each build on a bench board over USB first.

---

## When something is wrong

| Symptom                            | First thing to check                                                                                      |
|------------------------------------|-----------------------------------------------------------------------------------------------------------|
| Nothing moves, banner red          | `faults` — fix the cause, then `fault ack`                                                                |
| Nothing moves, banner not red      | Is the show stopped? `anim`. Is it in MANUAL with nothing armed?                                          |
| `RCLAW COMM`                       | Roboclaw powered? Serial harness? Power-cycle the Roboclaw — its serial can lock up                       |
| `MOTOR RUNAWAY`                    | `faults` names the reason and shows commanded vs measured. Usually encoder direction or a missing encoder |
| `HOME TIME`                        | `hometimeout` must exceed `homedist / homespeed`                                                          |
| Motor runs away on a slow command  | Encoder counts against the motor. Verify with `jog duty`, never closed loop                               |
| Settings look wrong after flashing | Banner says if they were reset or migrated. A migration needs `cfg save`                                  |
| Board resets repeatedly            | Watchdog is firing — the control loop is hanging. Report the `status` output                              |

**The safe way to test any axis** is `jog … duty` — it bypasses every control
loop, so it cannot run away. Prove direction there before using `vel` or
`pos`.
