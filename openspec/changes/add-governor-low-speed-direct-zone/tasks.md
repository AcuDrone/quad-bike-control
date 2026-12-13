## 0. Preconditions
- [x] 0.1 Proposal approved by the owner. All open questions are answered (proposal, "Decided by the owner"): the direct-zone approach (D2), default thresholds 1.8 / 1.0 m/s (D3), direct-zone ceiling 100 % (D5), zone in L / H / R (D2), quad port with the zone on and the same speed defaults proposed-to-confirm (D13), `gov_launch` kept and renamed (D6), buggy defaults = field tuning (D12), quad take-over throttle limit default stays 10 % (D13), Ukrainian label "Максимальний газ при переході (%)" (D6). No open question remains.
- [x] 0.2 Work on `aztec` first (design D13: aztec, its field validation, then the port). `FIRMWARE_VERSION` 1.6.8 is still unclaimed by any change in `openspec/changes/` at implementation time.
- [x] 0.3 Check the telemetry budget against the state of `reduce-web-heap-usage` at that time (proposal, Impact).

## 1. Pure law (`include/SpeedGovernorLaw.h`)
- [x] 1.1 `GovMode::LOWSPEED` between NOSPEED and ACTIVE, token `lowspeed` in `govModeToken()`.
- [x] 1.2 `struct GovZoneState { bool direct; float lowForS; void reset(); }` and `govZoneStep(state, zoneEnabled, entering, speedMs, stopRequested, engageEff, releaseEff, holdS, dtS)` → direct? (design D2: entry rule, engage at `≥ engageEff`, release after `holdS` continuously `< releaseEff`, immediate release on stop request below `engageEff`, never direct when the zone is off).
- [x] 1.3 `govZoneThresholds(engageSet, releaseSet, limitMs, minSetpointMs, quantumMs, engageFrac, releaseFrac)` → `{engageEff, releaseEff}` per design D4 (0 / 0 when the zone is off or `L` ≤ 0).
- [x] 1.4 Validators `govDzEngValid` (0 or 0.5–4.0), `govDzRelValid` (0–3.0), `govDzMaxValid` (5–100) with mirrored `GOV_LAW_DZ_*` literals.
- [x] 1.5 `govPrime()` unchanged (design D6: the integrator cap stays). Comment `SpeedGovernorParams::startCapPct` and the `GOV_LAW_LAUNCH_*` mirrors as "take-over throttle limit (formerly start throttle limit)"; names unchanged.

## 2. Constants and firmware integration
- [x] 2.1 `include/Constants.h`: `GOV_DZ_ENG_DEFAULT_MS` 1.8 (aztec; the quad's value is set in task 7.3), `GOV_DZ_REL_DEFAULT_MS` 1.0, `GOV_DZ_MAX_DEFAULT_PCT` 100, ranges with `static_assert`s against the law literals, `GOV_DZ_RELEASE_HOLD_MS` 600, `GOV_DZ_ENGAGE_MAX_FRAC` 0.75, `GOV_DZ_RELEASE_MAX_FRAC` 0.75, NVS keys `gov_dz_eng` / `gov_dz_rel` / `gov_dz_max`. A comment block explains the thresholds in pulses per 200 ms window and their dependency on `SPEED_DEFAULT_*` (design D3). `FIRMWARE_VERSION` "1.6.8".
- [x] 2.1a `include/Constants.h` buggy governor defaults (design D12): `GOV_KP_DEFAULT` 1.0f → 7.0f (`:1069`), `GOV_KI_DEFAULT` 0.35f → 2.0f (`:1072`, τI comment → 3.5 s), `GOV_ACC_DEFAULT_MS2` 1.0f → 3.0f (`:1075`), `GOV_DEC_DEFAULT_MS2` 2.5f → 0.5f (`:1078`), `GOV_LAUNCH_DEFAULT_PCT` 4.0f → 40.0f (`:1081`, comment: take-over throttle limit, formerly start throttle limit; NVS key unchanged). Drop the "both vehicles" notes on acc / dec. Rewrite the comment block `:1059-1066` (field-validated values, the D12 caveat, the quad's values unchanged). `GOV_DEFAULTS_VEHICLE` stays 2; the tag `static_assert` at `:1356-1357` needs no change.
- [x] 2.1b Compile-time range checks of the defaults, next to the range mirrors in `src/VehicleController.cpp:6-10`: `static_assert(GOV_x_MIN <= GOV_x_DEFAULT && GOV_x_DEFAULT <= GOV_x_MAX, "…default out of range")` for Kp, Ki, acc, dec, launch and the three `GOV_DZ_*` defaults (engage: 0 or within 0.5–4.0).
- [x] 2.2 `VehicleController`:
  - members `govZone_`, `govDzEngMs_`, `govDzRelMs_`, `govDzMaxPct_`;
  - load the three keys in `initCAN()` in the existing `rows[]` table (`src/VehicleController.cpp:405-414`);
  - setters through `GOV_SETTER` (`:2226`);
  - getters for telemetry, including the effective thresholds.
- [x] 2.3 `commandThrottlePct()` (`src/VehicleController.cpp:2006-2108`):
  - compute `q` from `speedSensor_.getWheelCircumferenceMm() / getPulsesPerRev() / SPEED_SAMPLE_INTERVAL_MS`, then the effective thresholds;
  - after `govModeSelect()` returns ACTIVE, refine it to LOWSPEED / ACTIVE with `govZoneStep()` (`stopRequested = brakeCommanded || demand ≤ dead-band`, dt from the existing timing);
  - in LOWSPEED: the brake hold, otherwise `applySpeedLimit(min(demand, govDzMaxPct_))` (design D5 / D8); the blend-out target is the same value;
  - `govSetMode()` resets `govZone_` on every mode change, so the entry rule applies. Check that ACTIVE → LOWSPEED takes the blend branch (`:2118-2123`) and LOWSPEED → ACTIVE primes (`:2043-2046`).
- [x] 2.4 Every `govMode_ == GovMode::ACTIVE` test keeps meaning "governing". Review `:1689`, `:2118`, `include/VehicleController.h:444-446`; LOWSPEED takes the non-ACTIVE branch everywhere.
- [x] 2.5 Web commands `set_gov_dz_engage`, `set_gov_dz_release`, `set_gov_dz_max` → `processSetGovDz…Command()`. Replies: "Governor direct-zone engage set to 1.80 m/s", "… release set to 1.00 m/s", "Governor direct-zone ceiling set to 100 %"; errors naming the range ("0 or 0.5-4.0 m/s"). Accepted from any input source.
- [x] 2.6 GCS recovery text: `src/main.cpp:470` `report.govActive` true for ACTIVE or LOWSPEED (rename the field to `govSpeedOk`, or document it), so `src/MavlinkInterface.cpp:1191-1196` sends "Gov: speed OK - governing" after a recovery into LOWSPEED.
- [x] 2.7 `[GOV] mode A -> B` debug line covers `lowspeed`. Log the effective thresholds once per change, with the same hold-off as the limiter log.
- [x] 2.8 Rename in firmware text only (design D6): `GOV_SETTER(processSetGovLaunchCommand, …, "start throttle limit", …)` (`src/VehicleController.cpp:2226-2227`) → "take-over throttle limit" (reply "Governor take-over throttle limit set to 40.0"); the start-up log "start limit" (`:427`) → "take-over limit"; comments `include/VehicleController.h:718`, `include/WebPortal.h:157`, `src/WebPortal.cpp:780` say "take-over throttle limit". Command `set_gov_launch`, NVS / telemetry key `gov_launch` and all C++ identifiers unchanged.

## 3. Telemetry and web
- [x] 3.1 `gov_dz_eng`, `gov_dz_rel` (2 dec), `gov_dz_max` (int), `gov_dz_eng_eff`, `gov_dz_rel_eff` (2 dec) in `WebPortal::Telemetry`, `TelemetryManager` (`src/TelemetryManager.cpp:184-195`) and `createTelemetryJSON` (`src/WebPortal.cpp:938-949`). Update the capacity comment (`:779-811`) with +5 slots.
- [x] 3.2 `data/index.html` governor card:
  - three slider rows (engage 0–4.0 step 0.05 with snap below 0.5, release 0–3.0 step 0.05, ceiling 5–100 step 1);
  - live hints: km/h, pulses per 200 ms from `speed_ppr` / `speed_circ_mm`, "0 = зона вимкнена", and "діє NN км/год (скориговано прошивкою)" from the `_eff` keys (wording per 9.5);
  - own ⓘ help per row (`gov_dz_eng_help`, `gov_dz_rel_help`, `gov_dz_max_help`: what it is / Більше → / Менше → / when to change);
  - same pending / revert logic as the other five rows (`data/index.html:~5093`);
  - en + uk.
- [x] 3.3 Rename the row (design D6): `lbl_gov_launch` uk "Стартовий газ, макс. (%)" → "Максимальний газ при переході (%)" (owner's wording), en "Start throttle limit (%)" → "Take-over throttle limit (%)" (`data/index.html` ≈ `:2334` en, ≈ `:3007` uk). i18n keys unchanged.
- [x] 3.4 Replace `gov_launch_help` (≈ `:2356` en, ≈ `:3029` uk) with the text proposed in design D6 (what it is / Більше → / Менше → / Коли міняти / Також: the standstill role with the zone off). No default as a number.
- [x] 3.5 Rewrite the `gov_help` card text for the direct zone and the renamed limit ("<b>Take-over throttle limit</b> (1–40 %): …" / "<b>Максимальний газ при переході</b> (1–40 %): …", take-over role first, standstill role only with the zone off; the uk text names the moment of the take-over "перехід", e.g. "при переході на регулятор"); add the overshoot note (design D9). In `gov_tuning_help` replace the "Does not move off … raise the start throttle limit by 1 % / lurches … lower it" advice: move-off advice only with the zone off (engage 0); with the zone on, a sag at the take-over → raise the take-over limit, an overshoot after it → lower it or `gov_dz_max`. en + uk.
- [x] 3.6 Governor row `gov_state_lowspeed` "мала швидкість — газ напряму (регулятор від %s км/год)" / "low speed — direct throttle (governor from %s km/h)" in the shared render (`data/index.html:~5220`). The "Limiting" row is hidden only for `active` (`:5039`, unchanged). The web throttle slider shows "газ напряму" in `lowspeed`.

## 4. Tests (`test/test_speed_governor`, `pio test -e native`)
- [x] 4.1 Update the plant note at the top of `test_main.cpp`: it measures with 28.4 mm pulses (the quad bike's). Add an Aztec-resolution sensor model: 138 mm per pulse, windows of 200 ms plus jitter, divide-by-gap below one pulse per window, the 2.2 m/s² decay envelope, as `src/SpeedSensor.cpp:177-222` does.
- [x] 4.2 Mode selection:
  - entry from OFF / NOLIMIT / BYPASS / NOSPEED below and above `engageEff`;
  - zone off (`gov_dz_eng` 0) is bit-for-bit today's `govModeSelect()`.
- [x] 4.3 Hysteresis without chatter:
  - quantised readings 0 / 0.69 / 1.38 / 2.07 in the patterns of the spec scenario;
  - jittered windows (200–230 ms): a 3-pulse reading engages, a 2-pulse reading never does;
  - sub-quantum crawl readings (0.35, 0.23) stay direct;
  - a governed hold at vMin 1.4 m/s with 1-/2-pulse alternation never releases;
  - three consecutive ≤ 1-pulse windows release.
- [x] 4.4 Effective thresholds and low-limit clamp, for limits 20 / 10 / 7 / 5 / 3 km/h (design D4 table):
  - release > engage stored → clamped;
  - q from a changed calibration (e.g. 30 ppr) moves only the `engageEff − q` term;
  - the quad calibration (q = 0.142 m/s) at 30 / 20 / 10 / 7 / 5 / 3 km/h gives the design D13 table (the test file is shared by all branches, so this is ported as-is).
- [x] 4.5 Bumpless hand-over, both directions:
  - LOWSPEED → ACTIVE at throttle below and above `gov_launch`: first output = u0, integrator = min(u0, `gov_launch`), then at most `thr_slew` per second;
  - ACTIVE → LOWSPEED: the blend reaches the direct value at `thr_slew`, no step.
- [x] 4.6 Direct-zone ceiling: a 100 % stick with a 30 % ceiling gives 30 %; the ceiling is ignored in NOLIMIT / NOSPEED / ACTIVE.
- [x] 4.7 Stick release and brake in each zone:
  - ACTIVE above `engageEff` → stays ACTIVE, idle at once;
  - ACTIVE below `engageEff` → LOWSPEED at once;
  - LOWSPEED + web brake → idle, the standing demand returns after the brake.
- [x] 4.8 Closed loop on the buggy plant at Aztec resolution: from rest with a 30 % stick at a 20 km/h limit the throttle is the stick from the first evaluation (no ramp), the take-over is smooth, and the speed settles without hunting. At a 10 km/h limit with a 100 % stick the overshoot is recorded (documentation test, the D9 figure).
- [x] 4.9 All existing governor and limiter tests still pass (`pio test -e native`) after 4.10, and the firmware builds (`pio run`).
- [x] 4.10 Re-baseline the tests that rely on the buggy defaults (design D12; `test/test_speed_governor/test_main.cpp`). Split `kBuggy` (`:19`, "MUST match GOV_*_DEFAULT", `:15-16`) into `kBuggy` = {7.0, 2.0, 3.0, 0.5, 40.0} (the new defaults) and `kBuggyDesign` = {1.0, 0.35, 1.0, 2.5, 4.0} (the archived model-design set). Then, per test:
  - `test_quantum_step` (`:132-135`, `quantumCheck(kBuggy, 0.15f)`): the bound assumes Kp 1.0 × 0.142 m/s; with Kp 7.0 the delta is ≈ 1.0 % → parameterise the bound as `g.kp × quantum + margin`, and add the Aztec quantum 0.69 m/s (≈ 4.8 % with Kp 7.0) as a documented figure.
  - `test_start_cap_standstill` (`:183-186`) and `startCapCheck` (`:168-182`): generic in `g.start`; re-check with 40 % (after the wheels turn the output must exceed 41 % within 1 s).
  - `test_prime_capped` (`:203-206`) / `primeCappedCheck` (`:188-202`): asserts `prev < 40.0f` after the take-over; with the integrator primed at 40 % this fails by construction → assert "falls at ≤ thr_slew and settles at P + I below the primed 100 %" or use a bound relative to `g.start`.
  - `test_defaults_at_10` (`:323-326`, `defaultsAt10(kBuggy, 2.78f)`): becomes `defaultsAt10(kBuggy, 19.46f)`, first output ≈ 19.5 % (below the 40 % cap) — spec scenario "Default gains at a 10 km/h limit".
  - Closed-loop design checks on the buggy plant: `test_cl_buggy_design_10/20/30` (`:475-477`), `test_cl_buggy_sharp_10/30` (`:478-479`), `test_cl_buggy_sharp_fast_10` (`:480`), the buggy half of `test_cl_dead_time_0_9` (`:499-504`), `test_cl_takeover_high_throttle` buggy (`:544-546`), `test_cl_slope_start_cap` buggy (`:563-565`: with a 40 % cap the "does not move at load 3 %" case moves), `test_cl_step_down` buggy (`:581-582`): the model predicts Ku ≈ 3–6 % per m/s, so Kp 7.0 is expected to hunt there. Keep these on `kBuggyDesign` (they document the model design), and add one model-only run with the new `kBuggy` that prints, not asserts, until the plant is re-fitted to field data (follow-up).
  - Cross-default tests: `test_cl_buggy_defaults_on_quad` (`:519-524`, buggy set on the quad plant, peak ≤ 11 / rip ≤ 1) — decide with the new set or `kBuggyDesign`, and fix its comment ("only sluggish" no longer holds for Kp 7.0); `test_cl_quad_defaults_on_sharp_buggy` (`:511-516`) and `test_cl_old_defaults_hunt` (`:527-531`, Kp 10 / Ki 5 hunts on the buggy model) keep their assertions, but their comments must note that the field defaults (Kp 7.0) contradict the model.
  - `test_validators` (`:297-310`) already accepts acc 3.0, dec 0.5 and launch 40.0 (the new defaults on the range ends); add an assertion that each `kBuggy` / `kQuad` value passes its validator.
  - The file header note (`:1-8`) and the D13 plant comments: record that the buggy defaults are field values, not model-derived.

## 5. Docs and release
- [x] 5.1 `include/Changelog.h` 1.6.8 uk + en: direct zone below the takeover speed and how to switch it off; "Стартовий газ, макс." is now "Максимальний газ при переході" / "Start throttle limit" is now "Take-over throttle limit" (same stored value); new buggy defaults Kp 7.0, Ki 2.0, acceleration 3.0 m/s², deceleration 0.5 m/s², take-over limit 40 % — only for values never saved, stored values are kept. Older entries (e.g. 1.5.35's "start throttle limit 4 %", `include/Changelog.h:104`) stay as history.
- [x] 5.2 `WEB_PORTAL_SETUP.md`: governor section with the three settings, the hysteresis and the overshoot note; rename the `gov_launch` row (`:336`, "start throttle limit ("Стартовий газ, макс.")" → "take-over throttle limit ("Максимальний газ при переході")"), its buggy default 4 → 40 and the other buggy defaults in the same table (Kp 7.0, Ki 2.0, acc 3.0, dec 0.5); the error-text list (`:349`) and the field-tuning steps (`:362`, move-off advice only with the zone off). `MAVLINK_SETUP.md`: recovery-text condition.
- [ ] 5.3 Upload the LittleFS image together with the firmware.

## 6. Field validation (buggy, operator tuning, gear L unless stated)
- [ ] 6.1 Launch delay from rest at 10 %, 30 % and 100 % stick, at a 20 km/h limit, zone on vs zone off (engage 0): time from stick to first wheel movement and to 5 km/h. Expected: zone on ≈ the same as no limit.
- [ ] 6.2 Platform creep: drive onto the loading platform with repeated short nudges. No lurch at break-away, each nudge responds at once, no hunting between direct and governed (watch `gov_state` in the web Diagnostics card).
- [ ] 6.3 Hand-over feel at a 20 km/h limit: slow acceleration through 6.5 km/h with a steady 20–30 % stick. No throttle drop or surge at the take-over. Release at a stop: no surge.
- [ ] 6.4 Overshoot at a 10 km/h limit: 100 % stick from rest, then 50 %. Record the peak speed and the time above 10 km/h. Repeat with `gov_dz_max` 30 % and with the take-over throttle limit (`gov_launch`) at 10 %. Report to the owner (the ceiling default stays 100 % by decision; the figures guide the operator-side mitigations and the follow-up re-tuning).
- [ ] 6.5 Reverse R (20 km/h ceiling): launch and hand-over behave as forward (owner decision: the zone applies in R).
- [ ] 6.6 Regression: governor switch off, and engage 0. Both behave as 1.6.7. The no-speed banner and the GCS warning / recovery text still work after a reboot (first pulse → `lowspeed`).
- [ ] 6.7 New defaults on a board with an erased `"speed"` namespace (or keys removed): the card shows Kp 7.0, Ki 2.0, acceleration 3.0, deceleration 0.5, take-over limit 40 %; drive 6.1–6.3 with them and note whether Kp 7.0 / acc 3.0 feel harsh above the engage speed now that the launch is direct (input for the re-tuning follow-up). A board with stored values keeps them after the flash.

## 7. Port to the quad bike (`master`, then `old-board`; only after group 6 passed — design D13)
- [ ] 7.1 Owner decision recorded (proposal, design D13): the quad take-over throttle limit default stays 10 % with the zone on; the hand-over sag above 10 % is accepted. Only if the field check 8.3 leads the owner to a different default: update the spec default tables, the D13 numbers and task 7.3 before release.
- [ ] 7.2 On a branch from `master`: re-apply this change's commits (cherry-pick or by hand; never merge `aztec` into `master`, `master` is already contained in `aztec`). `include/SpeedGovernorLaw.h` and `test/test_speed_governor/test_main.cpp` are identical on both branches today and carry over as-is; re-check with `git diff aztec master -- <file>` first.
- [ ] 7.3 `include/Constants.h` quad governor block (`master:include/Constants.h:888-936`): `GOV_DZ_ENG_DEFAULT_MS` 1.8, `GOV_DZ_REL_DEFAULT_MS` 1.0, `GOV_DZ_MAX_DEFAULT_PCT` 100 (proposed quad defaults, zone on), the `GOV_DZ_*` constants and NVS keys, the threshold comment with the quad's quantum (q = 0.142 m/s, ≈ 13 / ≈ 7 pulses per window). Keep `GOV_KP_DEFAULT` 3.0, `GOV_KI_DEFAULT` 1.0, `GOV_ACC_DEFAULT_MS2` 1.0, `GOV_DEC_DEFAULT_MS2` 2.5, `GOV_LAUNCH_DEFAULT_PCT` 10.0 (owner decision, 7.1) and `GOV_DEFAULTS_VEHICLE` 1; do NOT bring over the D12 buggy values. Add the compile-time default range checks (task 2.1b).
- [ ] 7.4 Glue: tasks 2.2–2.8 on `master`, with the limit from `getSpeedLimitMs()` (no gear ceiling on the quad) in place of `speedLimitNow()`; re-derive every line reference (the `aztec` ones do not apply).
- [ ] 7.5 Telemetry and web: tasks 3.1–3.6 on `master` (`StaticJsonDocument<9216>`, re-check the headroom and update the capacity comment); the `gov_launch` rename and new help text apply unchanged (shared page, no default numbers).
- [ ] 7.6 `include/Changelog.h` (quad entry: zone on by default, how to switch it off with engage 0, the renamed take-over limit; no buggy default changes), `WEB_PORTAL_SETUP.md` (quad defaults), `MAVLINK_SETUP.md`; `FIRMWARE_VERSION` = the next free version on `master` at port time.
- [ ] 7.7 `pio test -e native` and `pio run` on `master`.
- [ ] 7.8 Merge `master` into `old-board` in the usual way (it lags at 1.5.36 today); resolve conflicts, keep the hand-wired board's differences, re-check the telemetry headroom, `pio test -e native`, `pio run`; next free version on `old-board`.

## 8. Field check on the quad bike (proposed defaults, to confirm on the vehicle)
- [ ] 8.1 Launch from rest at 10 %, 30 % and 100 % stick at a 20 km/h `SPEED_MAX`, zone on vs engage 0: time to first movement and to 5 km/h. Note the full-stick launch without the former 10 % standstill cap.
- [ ] 8.2 Low-speed manoeuvring with short nudges: no hunting between `lowspeed` and `active` (Diagnostics card).
- [ ] 8.3 Hand-over sag (known, accepted behaviour; default stays 10 %): steady 20 % and 30 % stick through 6.5 km/h with the take-over limit at 10 %; record the throttle drop and whether it is felt, and confirm that 10 % is acceptable. If the pilot raises the limit with the slider, note the value he settles on. Report to the owner.
- [ ] 8.4 Overshoot at a 10 km/h limit: 100 % stick from rest; peak speed and time above the limit; repeat with `gov_dz_max` 30 %.
- [ ] 8.5 Confirm or change the quad defaults (engage 1.8, release 1.0, ceiling 100 %); a change goes back into `Constants.h` and the spec default tables before release.
- [ ] 8.6 Regression on the quad: switch off and engage 0 behave as the previous quad firmware; stored `gov_*` values survive the flash; `gov_launch` shows under its new name with the stored value.

## 9. Review fixes (independent review of the implementation; design D8 "Review findings")
- [x] 9.1 B1: leaving LOWSPEED for OFF / NOLIMIT / NOSPEED / BYPASS starts the hand-over blend from the throttle last commanded (`throttle_.getLastCommandedPct()`) at `thr_slew`; into BYPASS rise-only (the 8.5 % clip is never exceeded and still cuts at once); nothing to blend → unchanged behaviour. ACTIVE exits unchanged.
- [x] 9.2 B2: brake held in LOWSPEED then switch off / speed lost: the same blend holds idle while the brake is commanded and rises from idle at `thr_slew` after it (as leaving ACTIVE under a brake did before this change).
- [x] 9.3 Extract the transition decision and the blend step into `govBlendOnModeChange()` / `govBlendEval()` (`include/SpeedGovernorLaw.h`), called by `govSetMode()` / `commandThrottlePct()` and by the tests' `GlueSim`; `GlueSim` models the exits to OFF / NOLIMIT / NOSPEED / BYPASS and, as production, the blend's first step has dt = 0.
- [x] 9.4 Native tests: `test_blend_decision_table`, `test_zone_exit_{off,nospeed,nolimit}_ceiling_blends` (ceiling 30 %, stick 80 %), `test_zone_exit_ceiling_100_unchanged`, `test_zone_exit_bypass_clip`, `test_zone_exit_under_brake_holds_idle` (standing 20 %), `test_active_exit_blend_unchanged` (regression ACTIVE → NOSPEED / OFF).
- [x] 9.5 Nits: `set_gov_dz_engage` / `set_gov_dz_release` / `set_gov_dz_max` reject a missing or non-numeric value with an error reply (`WebCommand::hasNumber`) instead of reading it as 0; the effective-threshold hint reads "діє NN км/год (скориговано прошивкою)" / "in use NN km/h (adjusted by the firmware)" (it can be clamped by the limit, by 0.75 × vMin or by engage − q); `MAVLINK_SETUP.md` uses "take-over throttle limit" and describes the direct zone; the dead-band pass-through in LOWSPEED (0–5 % direct, as with the governor off) is documented in design D5 and `WEB_PORTAL_SETUP.md`.
- [x] 9.6 B3 recorded as accepted behaviour in design D8 (entry after a bypass / drive-away hold is LOWSPEED; mitigation `open_slew`); no code change.
