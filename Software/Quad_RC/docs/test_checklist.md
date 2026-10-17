# Verification Checklist

What to run before trusting a board in a show. The fault-injection section
matters most: a protection that has never been triggered is an assumption,
not a protection.

Record the firmware version (`ver`) and the board's station ID with the
results.

---

## 1. Bring-up

| #   | Step                       | Pass when                                                                                                  |
|-----|----------------------------|------------------------------------------------------------------------------------------------------------|
| 1.1 | Flash and open the console | Banner appears on connect; no `SETTINGS WERE RESET` notice, or settings re-entered and saved if there is   |
| 1.2 | `status`                   | Expected state, no active faults, control loop worst time below the 5 ms budget                            |
| 1.3 | `mot`                      | Roboclaw bus online with a firmware string, sane battery voltage; or BTS channels showing `enc ok`         |
| 1.4 | Display                    | Splash appears at boot, then Status. All four channel rows fit the panel with nothing clipped at the edges |
| 1.5 | Knob                       | One screen per detent, both directions; long press returns to Status from any screen                       |

## 2. Per-axis, before closed loop

Run for every configured motor. **Use duty mode** — it bypasses the control
loops and cannot run away.

| #   | Step                            | Pass when                                                     |
|-----|---------------------------------|---------------------------------------------------------------|
| 2.1 | `manual on`, `jog mN duty 10`   | Motor turns; `mot` shows encoder counts **rising**            |
| 2.2 | `jog mN duty -10`               | Turns the other way; counts **falling**, `vel` reads negative |
| 2.3 | Press the endstop by hand       | `status` shows `TRIPPED` for that motor                       |
| 2.4 | Hold the endstop, jog toward it | Motion is refused — the directional interlock                 |
| 2.5 | `jog mN vel 30`                 | Speed settles near 30 with no hunting                         |
| 2.6 | `jog mN pos 90`                 | Arrives and holds without oscillating                         |

## 3. Homing

| #   | Step                               | Pass when                                                    |
|-----|------------------------------------|--------------------------------------------------------------|
| 3.1 | `home` from mid-travel             | Seeks, settles, backs off `homeoffset`, reports `done homed` |
| 3.2 | `status` after homing              | Position is 0 and the switch reads `open`                    |
| 3.3 | `home` starting **on** the switch  | Releases off it first, then seeks — never drives further in  |
| 3.4 | Halt from the Homing screen        | Motion stops, axis reads unhomed, **no fault raised**        |
| 3.5 | Block the switch so it cannot trip | Aborts with `HOME TIME` or `HOME DIST`, not a crash          |

## 4. Fault injection

The important section. Each row is a protection that must be seen to work.

| #   | Inject                                             | Expect                                                                                              |
|-----|----------------------------------------------------|-----------------------------------------------------------------------------------------------------|
| 4.1 | Unplug the Roboclaw serial while jogging           | `RCLAW COMM` within ~0.3 s, FAULT state, E-stop line low, motors stop. Replug, `fault ack` recovers |
| 4.2 | Ground the Roboclaw E-stop input while running     | `RCLAW ESTOP`, motion stops                                                                         |
| 4.3 | Disconnect an encoder, then command velocity       | `MOTOR RUNAWAY` within ~3 s; `faults` names the reason and shows commanded vs measured              |
| 4.4 | Press an endstop on a **homed** axis during a show | Behaviour matches `endstophit`: re-home, fault, count and continue, or (`rest`) ignore it with reverse motion still free                         |
| 4.5 | `fault raise 1` then `fault ack`                   | Refused while active; succeeds after `fault clear 1`                                                |
| 4.6 | `fault raise 6` (an event fault) then `fault ack`  | Succeeds immediately — event faults clear on acknowledgement                                        |
| 4.7 | `hang` on the console                              | Board resets within ~2 s and comes back with the E-stop line low                                    |
| 4.8 | Power-cycle mid-animation                          | Comes back through BOOT, homes if configured, no stuck outputs                                      |

## 5. Show behaviour

| #   | Step                            | Pass when                                                                |
|-----|---------------------------------|--------------------------------------------------------------------------|
| 5.1 | `sim anim run 100`              | Program runs; `anim` steps advance and loop                              |
| 5.2 | `sim anim run 30`               | Same choreography, visibly slower; dwell times unchanged                 |
| 5.3 | Pull the RS485 cable mid-run    | Station follows `autorun`: continues locally, or holds. **Never** faults |
| 5.4 | Reconnect                       | Master resumes control without a restart                                 |
| 5.5 | Positions at the ends of travel | Within `travelmin`/`travelmax`; the home switch is never touched         |

## 6. Soak

| #   | Step                                  | Pass when                                                                  |
|-----|---------------------------------------|----------------------------------------------------------------------------|
| 6.1 | Run the program 30 minutes unattended | No faults; `status` overruns still 0; `mot` tx errors stable, not climbing |
| 6.2 | `status` after the soak               | Loop worst-case still inside budget; no watchdog resets (uptime matches)   |
| 6.3 | Check `endstop` strike counts         | Zero, unless the mechanism is genuinely reaching its limit                 |

---

## Sign-off

```
Board / station : ______   Firmware: ______   Date: ______
Motor 1 profile : ______   Motor 2 profile: ______
Sections passed : 1 [ ]  2 [ ]  3 [ ]  4 [ ]  5 [ ]  6 [ ]
Notes:
```
