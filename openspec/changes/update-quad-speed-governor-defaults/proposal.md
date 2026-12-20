# Change: Field-tuned speed-governor defaults for the quad bike, switch ON by default

## Why
`add-speed-governor` (1.5.35) shipped the quad bike's governor defaults from the design model
(design D13): Kp 3.0, Ki 1.0, setpoint acceleration 1.0 m/s², deceleration 2.5 m/s², start
throttle limit 10 %. The owner has since tuned the governor in the field on the quad and wants the
tuned values to be the factory defaults on `master`:

| Setting | Old default | New default |
|---|---|---|
| Kp (% per m/s) | 3.0 | **7.0** |
| Ki (%/s per m/s) | 1.0 | **2.0** |
| setpoint acceleration «Розгін заданої швидкості» (m/s²) | 1.0 | **3.0** (= range maximum) |
| setpoint deceleration «Спад заданої швидкості» (m/s²) | 2.5 | **0.5** (= range minimum) |
| start throttle limit «Стартовий газ, макс.» (%) | 10 | **40** (= range maximum) |

In addition, on 2026-12-21, after the field tuning, the owner decided that the governor switch is
**ON by default on the quad bike**. This reverses, for the quad only, the `add-speed-governor`
decision "web switch default OFF" (2026-11-17); the buggy keeps OFF.

All five lie inside the unchanged ranges (inclusive bounds in `include/SpeedGovernorLaw.h`
`govInRange()`): Kp 0.2–10, Ki 0–5, acceleration 0.3–3.0, deceleration 0.5–5.0, start 1–40.
Three of them sit exactly on a range end; nothing clips them.

## What Changes
- `include/Constants.h` (master, `GOV_DEFAULTS_VEHICLE` 1 = quad bike): `GOV_KP_DEFAULT` 3.0 → 7.0,
  `GOV_KI_DEFAULT` 1.0 → 2.0, `GOV_ACC_DEFAULT_MS2` 1.0 → 3.0, `GOV_DEC_DEFAULT_MS2` 2.5 → 0.5,
  `GOV_LAUNCH_DEFAULT_PCT` 10 → 40, with the comments updated. Acceleration and deceleration were
  commented "both vehicles"; they now differ from the buggy's (1.0 / 2.5 on `aztec`), so a future
  master → aztec merge must keep aztec's five values (the D12 build guard still forces the merge to
  touch this block).
- `GOV_ENABLED_DEFAULT` `false` → **`true`** on master (owner decision 2026-12-21). aztec keeps its
  own `false` in the same block; the `GOV_DEFAULTS_VEHICLE` comment now lists the switch among the
  values aztec overrides, so a master → aztec merge (forced through this block by the D12 guard)
  must keep the buggy's `false`. Ranges, NVS keys, the law and the web page are unchanged. No logic change: the constructor initialisers and the NVS load fall-backs
  take the constants.
- **Switch default and stored state.** `gov_en` is read at start-up with
  `prefs.getBool("gov_en", GOV_ENABLED_DEFAULT)` (`src/VehicleController.cpp:275`; if the `"speed"`
  namespace cannot be opened the constructor's `GOV_ENABLED_DEFAULT` stays) and written only by the
  web command `set_gov_enabled` (`:1714`). A quad on which the switch was never pressed starts with
  the governor ON after the update; a quad on which it was ever toggled keeps the stored state (a
  stored OFF stays OFF until the operator turns it on). Not rewritten, no migration.
- **What ON by default means (unchanged behaviour, now the factory state on the quad).** The
  governor governs only with an effective limit (`SPEED_MAX` > 0) and a valid speed reading. From
  boot until the first wheel pulse, and whenever the reading is invalid, the speed counts as
  invalid and the throttle is direct and unrestricted (fail-open, `add-speed-governor` decision 4 /
  A10 variant A): full stick = full throttle, with the web red banner and, with a limit set and the
  stick above 5 % for 2 s, the GCS `Gov: NO SPEED - direct throttle` warning every 10 s. So the first
  launch after every boot is on direct throttle (the start throttle limit does not apply then); at
  the first pulse the governor engages bumplessly from the throttle then commanded, its integrator
  capped at the start throttle limit, and moves to its own output at `thr_slew`. Without a limit
  the throttle path is the same as with the switch off.
- **No migration.** A default applies only while its NVS key is absent or invalid; a stored valid
  value is never replaced (existing requirement, unchanged). A quad on which the owner already
  saved his tuned values keeps them; a quad with nothing saved gets the new values after flashing.
- `test/test_speed_governor/test_main.cpp`: `kQuad` becomes the new default set (must match
  `Constants.h`); the old set is kept as `kQuadDesign` for the law and design-plant tests that are
  written around it (their numbers describe the 1.5.35 design, not the firmware default). The
  "Default gains at a 10 km/h limit" test uses the new set (P = 7.0 × 2.78 ≈ 19.4 %), the cross
  test "quad numbers hunt on a sharp buggy" uses the new set, and a new closed-loop test checks
  that the new set settles on the 10 / 20 / 30 km/h limits on the quad design plant without hunting.
  The new set does NOT meet the design set's peak (≤ L + 1 km/h; it reaches ≈ L + 1.05–1.24), the
  steep-plant (τ 1.5 s) or the start-cap slope assertions — that is expected: the owner tuned on
  the vehicle, the plant is only a model.
- Web page (`data/index.html`): no change. The governor card and help deliberately name no default
  number (requirement "Speed Governor Configuration via Web Interface"); the sliders have no value
  attribute.
- `WEB_PORTAL_SETUP.md`: defaults table and the field-tuning start values.
- Firmware **1.6.11** on master, changelog entry (uk + en). The 1.5.35 changelog entry is history and
  is left as written.

## Impact
- Affected specs: vehicle-systems (MODIFIED "Speed Governor" — no longer "opt-in", the switch
  default is per vehicle, and the default-gains scenario; MODIFIED "Speed Governor Settings" — the
  quad bike's default column including the switch, the default scenario and a new scenario for a
  stored switch state),
  web-telemetry (MODIFIED "Speed Governor Telemetry" — the parenthetical about where the defaults
  sit).
- Affected code: `include/Constants.h`, `include/Changelog.h`,
  `test/test_speed_governor/test_main.cpp`; docs `WEB_PORTAL_SETUP.md`, `MAVLINK_SETUP.md`. The
  web page names no switch default, nothing to change there. `UGV/API/README.md` line 152 records
  1.5.35 history ("типово вимкнений") and is left as written. No LittleFS upload needed.
- Branches: `master` only. `aztec` (buggy) keeps its own defaults. `old-board` is frozen
  (not maintained) and keeps the old quad values; the specs' quad column now names `master` only.
- Version note: the brake stage-2 work (`add-brake-current-contact-control`, kept on branch
  `brake-stage2`) also used 1.6.11; it must take the next free version when it lands on master.
