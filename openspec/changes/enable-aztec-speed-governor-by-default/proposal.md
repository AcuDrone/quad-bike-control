# Change: Speed governor ON by default on the buggy

## Why
`add-speed-governor` (1.5.35) shipped the governor switch OFF by default on both vehicles (owner
decision 2026-11-17, "web switch default OFF"). On 2026-12-20 the owner decided that the governor
is **ON by default on both vehicles**. On `master` the quad bike's half of the decision is change
`update-quad-speed-governor-defaults` (firmware 1.6.11, which also field-tunes the quad's gains).
This change is the buggy's half, on `aztec`: only the switch default changes; the buggy keeps the
gains it already has (field-tuned, adopted by `add-governor-low-speed-direct-zone`, 1.6.8).

## What Changes
- `include/Constants.h` (aztec, `GOV_DEFAULTS_VEHICLE` 2 = buggy): `GOV_ENABLED_DEFAULT` `false` →
  **`true`**. Comments: the governor block header names the switch default ON on both vehicles since
  1.6.11, and a vehicle-defaults note says both vehicles are ON by default but each keeps its own
  gains, so a master → aztec merge (forced through this block by the D12 build guard) must keep the
  buggy's gains. The buggy's gains are unchanged: Kp 7.0, Ki 2.0, setpoint acceleration 3.0 m/s²,
  deceleration 0.5 m/s², take-over throttle limit 40 %, direct zone engage 1.8 m/s / release
  1.0 m/s / ceiling 100 %. Ranges, NVS keys, the law and the web page are unchanged. No logic
  change: the constructor initialiser and the NVS load fall-back take the constant.
- **Switch default and stored state.** `gov_en` is read at start-up with
  `prefs.getBool("gov_en", GOV_ENABLED_DEFAULT)` (`src/VehicleController.cpp:429`; if the `"speed"`
  namespace cannot be opened the constructor's `GOV_ENABLED_DEFAULT`, `:119`, stays) and written only
  by the web command `set_gov_enabled` (`:2255`). A buggy on which the switch was never pressed
  starts with the governor ON after the update; a buggy on which it was ever toggled keeps the
  stored state (a stored OFF stays OFF until the operator turns it on). Not rewritten, no migration.
- **What ON by default means (unchanged behaviour, now the factory state on the buggy).** The
  governor governs only with an effective limit (`SPEED_MAX` > 0, and the gear ceiling L 45 / H 75 /
  R 20 km/h) and a valid speed reading. From boot until the first wheel pulse, and whenever the
  reading is invalid, the throttle is direct and unrestricted (fail-open, `add-speed-governor`
  decision 4 / A10 variant A), with the web banner and the GCS `Gov: NO SPEED - direct throttle`
  warning. Below the effective engage speed (default 1.8 m/s) the low-speed direct zone applies
  (direct throttle capped at `gov_dz_max`, default 100 %). Because the buggy has a fixed gear ceiling
  in L, H and R (`speedLimitEffective()`; N / UNKNOWN have none), the governor is in force there
  whenever the speed reading is valid, even without `SPEED_MAX`: the stick then asks for a speed up
  to 45 km/h in L, 75 km/h in H, 20 km/h in R.
- Web page (`data/index.html`): no change. The governor card and its help (uk + en) name no switch
  default; the button shows the state from telemetry.
- Native tests: none assert the switch default (`test/test_speed_governor` covers the law and the
  gain sets only) — nothing to change.
- Docs: `WEB_PORTAL_SETUP.md` (the switch sentence and the defaults-table row, buggy column) and
  `MAVLINK_SETUP.md` (the "default OFF" sentence).
- Firmware **1.6.11** on aztec, changelog entry (uk + en). 1.6.10 is skipped on aztec: master used it
  for the brake current-sense change, which is not on aztec, and master's 1.6.11 is the same
  governor decision, so the same number means the same decision on both branches.

## Impact
- Affected specs: vehicle-systems (MODIFIED "Speed Governor" — no longer "opt-in"; MODIFIED "Speed
  Governor Settings" — the buggy's switch default, the default scenario and a new scenario for a
  stored switch state). The web specs name no switch default.
- Affected code: `include/Constants.h`, `include/Changelog.h`; docs `WEB_PORTAL_SETUP.md`,
  `MAVLINK_SETUP.md`. No LittleFS upload needed.
- **Archive order.** Both MODIFIED requirements are also modified by the still-active
  `add-governor-low-speed-direct-zone` (implemented, 1.6.8); this delta is written on top of that
  change's text, so `add-governor-low-speed-direct-zone` MUST be archived first.
- **Quad column.** The specs' and `WEB_PORTAL_SETUP.md`'s quad-bike column on aztec is left as it is
  (switch off, gains 3.0 / 1.0 / 1.0 / 2.5 / 10). Master's `update-quad-speed-governor-defaults`
  changes that column; when it reaches aztec by a merge its delta (written against master's specs,
  with the buggy's pre-1.6.8 gains 1.0 / 0.35 / 1.0 / 2.5 / 4) must be re-based on this change's text
  and must keep the buggy's column and `GOV_*_DEFAULT` values.
- Branches: `aztec` only. Not cherry-picked into master.
