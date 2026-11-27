# Station configurations

Every board runs the same firmware; what makes it a particular station is the
settings in its flash. This folder keeps a copy of each station's settings, so
a board can be rebuilt, replaced or reflashed without re-deriving a
bench-tuned setup.

Each `.cfg` file is a list of console commands. To restore a board, open the
console, paste the whole file, check `cfg show`, then `cfg save` and
`reboot` (motor and encoder types take effect at boot). Lines starting with
`#` are ignored by the console.

## Capturing a station

Close any open serial monitor first (it holds the port), then:

```
python scripts/capture_config.py COM8 --note "what this build is"
```

This reads `ver` and `cfg show` from the board and writes
`configs/station_<id>_<name>.cfg`. If the port can't be freed, save the
console output of `ver` and `cfg show` to a text file and use
`--from that_file.txt` instead.

Re-capture after any bench tuning session, and commit the file.

## Stations

| Station | Name      | File                                         | Status |
|---------|-----------|----------------------------------------------|--------|
| 3       | Generator | [station_3_generator.cfg](station_3_generator.cfg) | captured from the generator board 2026-10-30 |
| 3       | Generator (Quad V1) | [station_3_generator_quad_v1.cfg](station_3_generator_quad_v1.cfg) | captured 2026-11-26 from a Quad V1 board (BTS7960 + AS5600 gearmotor, unloaded baseline: velkp 1.0 / velki 5.0, poskp 3 / poskd 0.3, friction 10, maxvel 150) |
| 4       | Crane     | [station_4_crane.cfg](station_4_crane.cfg) | captured 2026-10-22 (BTS7960 + AS5600 winch, homes onto the magnet) |
| 5       | Plant     | [station_5_plant.cfg](station_5_plant.cfg) | captured 2026-11-21 (BTS7960 + AS5600 grow-light carriage on a garage door track, travel 0-4000; S3 plant servo) |
| 6       | Robot     | [station_6_robot.cfg](station_6_robot.cfg) | captured 2026-10-30 (BTS7960 + AS5600 on head and arms) |
| 7       | Cheer Meter | [station_7_cheer_meter.cfg](station_7_cheer_meter.cfg) | captured 2026-11-20 (BTS7960 + AS5600 needle gauge, travel 0-120, poskp 1, velki 0.5, friction 10, stored zero set) |
| 8       | Lion      | [station_8_lion.cfg](station_8_lion.cfg) | captured 2026-10-17 (BTS7960, garage door opener) |
| 9       | Sign Flipper | [station_9_sign_flipper.cfg](station_9_sign_flipper.cfg) | captured 2026-11-18 (BTS7960 + AS5600 on M1 crank arm, continuous spin, vel loop tuned under load) |
| 20      | Volcano   | [station_20_volcano.cfg](station_20_volcano.cfg) | captured 2026-11-20, stand-alone satellite (Roboclaw + quad encoder on M1, no endstop, knob run/stop + 1-10 RPM, accel 9); M1 tuning seeded from the wheelchair motor example |
