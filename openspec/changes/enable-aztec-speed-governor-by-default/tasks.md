## 1. Firmware (aztec)
- [x] 1.1 `include/Constants.h`: `GOV_ENABLED_DEFAULT` false → true (owner 2026-12-20); governor block
  header and the vehicle-defaults note (both vehicles ON by default, each keeps its own gains, a
  master → aztec merge must keep the buggy's gains). Kp / Ki / acc / dec / take-over limit and the
  direct-zone defaults unchanged.
- [x] 1.2 Confirm `gov_en` is read with the default only when absent (`src/VehicleController.cpp:429`,
  constructor `:119`) and written only by `set_gov_enabled` (`:2255`) — no migration, a stored state
  is kept.
- [x] 1.3 `FIRMWARE_VERSION` "1.6.11" (1.6.10 skipped on aztec: master's brake change, not on aztec).

## 2. Web and docs
- [x] 2.1 `data/index.html`: the governor card and help (uk + en) name no switch default — nothing to
  change.
- [x] 2.2 `WEB_PORTAL_SETUP.md`: switch sentence and the defaults-table row (buggy column on).
- [x] 2.3 `MAVLINK_SETUP.md`: "default OFF" → default ON on the buggy since 1.6.11.

## 3. Tests, changelog
- [x] 3.1 Native tests: none assert the switch default — nothing to change.
- [x] 3.2 `include/Changelog.h` 1.6.11 entry (uk + en): ON by default on the buggy where the switch was
  never pressed, a stored state is kept, gains unchanged, direct throttle without a speed signal.
- [x] 3.3 `pio test -e native` green; `pio run -e esp32-s3-devkitc-1` builds;
  `openspec validate enable-aztec-speed-governor-by-default --strict`.

## 4. On the vehicle (buggy)
- [ ] 4.1 Before flashing, note the switch state on the «Регулятор швидкості» card — a saved state stays
  after the update.
- [ ] 4.2 On a buggy whose switch was never pressed: after the update the switch reads ON and the card
  shows the unchanged values (Kp 7.00, Ki 2.00, acceleration 3.0, deceleration 0.5, take-over 40,
  engage 1.8, release 1.0, ceiling 100).
- [ ] 4.3 Drive: launch on direct throttle (no speed / direct zone), governor takes over at ≈ 6.5 km/h
  without a jerk, holds the speed below the gear ceiling / `SPEED_MAX`.

## 5. Archive
- [ ] 5.1 Archive `add-governor-low-speed-direct-zone` before this change (both modify "Speed Governor"
  and "Speed Governor Settings"; this delta is written on top of it).
