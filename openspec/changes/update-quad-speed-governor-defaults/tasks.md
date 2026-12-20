## 1. Firmware (master)
- [x] 1.1 `include/Constants.h`: `GOV_KP_DEFAULT` 7.0f, `GOV_KI_DEFAULT` 2.0f, `GOV_ACC_DEFAULT_MS2` 3.0f, `GOV_DEC_DEFAULT_MS2` 0.5f, `GOV_LAUNCH_DEFAULT_PCT` 40.0f; comments (field-tuned 1.6.11, acc / dec no longer "both vehicles", `GOV_DEFAULTS_VEHICLE` note lists acc / dec as aztec overrides); `GOV_ENABLED_DEFAULT` unchanged (false).
- [x] 1.2 Check that the new values are inside the validators' inclusive ranges (`include/SpeedGovernorLaw.h` `GOV_LAW_*`, mirrored and static_asserted in `src/VehicleController.cpp`) and that no code assumes the old numbers (constructor and `initCAN()` NVS fall-backs take the constants; no migration, stored values untouched).
- [x] 1.3 `FIRMWARE_VERSION` "1.6.11".
- [x] 1.4 `GOV_ENABLED_DEFAULT` false → true (owner 2026-12-21); block comment and `GOV_DEFAULTS_VEHICLE` note (aztec overrides the switch too). Confirm `gov_en` is read with the default only when absent (`src/VehicleController.cpp:275`) and written only by `set_gov_enabled` (`:1714`).

## 2. Web and docs
- [x] 2.1 `data/index.html`: confirmed no default number in the governor card, help texts (uk + en) or slider attributes — nothing to change.
- [x] 2.2 `WEB_PORTAL_SETUP.md`: defaults table (quad column `master`: 7.0 / 2.0 / 3.0 / 0.5 / 40) and the field-tuning start values.
- [x] 2.3 `MAVLINK_SETUP.md`: switch default per vehicle (OFF buggy / ON quad since 1.6.11); `WEB_PORTAL_SETUP.md` switch row and the "OFF (default)" sentence. `UGV/API/README.md`: 1.5.35 history line left as is; no governor default numbers. `data/index.html`: the help names no switch default — nothing to change.

## 3. Tests, changelog
- [x] 3.1 `test/test_speed_governor/test_main.cpp`: `kQuad` = new defaults; old set kept as `kQuadDesign` for the law / design-plant tests; default-gains test on the new set (19.44 %); cross test on the new set; new `test_cl_quad_field_defaults` (mean within 0.3 km/h, ripple ≤ 1 km/h at 10 / 20 / 30 km/h on the quad design plant).
- [x] 3.2 `include/Changelog.h` 1.6.11 entry (uk + en): new quad starting values, saved values are kept, governor now ON by default on the quad where the switch was never pressed, a stored switch state is kept, direct throttle without a speed signal.
- [x] 3.3 `pio test -e native` green; `pio run -e esp32-s3-devkitc-1` builds; `openspec validate update-quad-speed-governor-defaults --strict`.

## 4. On the vehicle (quad)
- [ ] 4.1 Before flashing, note the switch state and the five values on the «Регулятор швидкості» card — if they were saved, they stay after the update.
- [ ] 4.2 On a quad with no saved governor values (or after the values are set by hand): the card shows Kp 7.00, Ki 2.00, acceleration 3.0, deceleration 0.5, start 40.
- [ ] 4.3 Drive at the 10 / 20 / 30 km/h limits and confirm the behaviour the owner tuned.
- [ ] 4.4 On a quad whose switch was never pressed: after the update the switch reads ON; with a limit set, the first launch after boot is on direct throttle until the first wheel pulse, then the governor takes over without a jerk.
