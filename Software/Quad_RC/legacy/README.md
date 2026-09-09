# Legacy firmware (frozen)

The pre-rewrite firmware, kept as porting reference during the rebuild — it is
**not compiled** (PlatformIO only builds `src/`). Pieces worth porting per the
architecture plan: `RoboClawDriver.*`, `AnimComProtocol.h`, `AnimComSlave.*`,
and the station patterns in `StationAnim.*`.

To build/flash the old firmware, check out the baseline commit on `main`
(`fc66794`) where this code still lived in `src/`.

This folder is deleted in Phase 7 once the rewrite reaches feature parity.
