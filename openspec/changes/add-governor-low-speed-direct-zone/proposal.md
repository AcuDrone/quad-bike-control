# Change: Speed governor — direct throttle below a speed threshold (low-speed direct zone)

## Why
Field result on the buggy (Pontiac Aztec, automatic gearbox, `aztec` branch), operator tuning
Kp 7.0, Ki 2.0, acceleration 3.0 m/s² (slider max), deceleration 0.5 m/s² (slider min), start
throttle limit 40 % (slider max), limit 20 km/h, gear L: once the vehicle moves the governor is good
(0 → 20 km/h in ≈ 2.5 s, holds 19–22 km/h). **Moving off is slow**: ≈ 2 s at a large stick and much
longer at a small one. Driving onto a loading platform is hard. With no limit (direct throttle) the
pilot controls low speed well — he never uses full throttle from rest, he doses it by hand; what
hurts is the throttle delay the governor adds.

The cause is in the law, not in the tuning (design D1):
- In ACTIVE, at a reading below `GOV_STANDSTILL_MS` the output is capped at the start throttle
  limit (`gov_launch`, renamed "take-over throttle limit" by this change), and after a stop the setpoint, integrator and output are 0
  (`include/SpeedGovernorLaw.h:122-128`). The setpoint ramps from 0 at `gov_acc`, so the throttle
  rises at about `Kp × acc` = 21 %/s plus the integrator. A small stick gives a small target
  (vMin 1.4 m/s), P ≈ 10–17 %, then only Ki × e ≈ 3–5 %/s.
- Every stick release zeroes everything, so each nudge starts from 0 again.
- The buggy's speed sensor is coarse: 15 pulses/rev on a 2070 mm wheel = 138 mm per pulse, sampled
  every 200 ms → one speed quantum is 0.69 m/s (2.5 km/h) (`include/Constants.h:939,970-971`,
  `src/SpeedSensor.cpp:177-186`). The first pulse needs 138 mm of travel. After break-away the
  governor is blind for ≈ 0.5–0.7 s while its throttle keeps rising → a lurch.

The compiled buggy defaults are not usable on the Aztec either. They are Kp 1.0, Ki 0.35,
acceleration 1.0 m/s², deceleration 2.5 m/s², start throttle limit 4 % (`include/Constants.h:1069-1081`).
With a 4 % cap at standstill the vehicle never breaks away, and with the direct zone a 4 % take-over
limit would close the throttle toward 4 % + P at every hand-over. The operator values above are the
only ones validated on this vehicle (0 → 20 km/h in ≈ 2.5 s, holds 19–22 km/h at a 20 km/h limit,
gear L).

## What Changes
- **New governor mode `LOWSPEED` ("low-speed direct zone").** With the governor switch on, an
  effective limit, a valid speed and no bypass, the governor is ACTIVE only at and above an
  **engage threshold**. Below it the stick is a **direct throttle** through the same path the other
  non-ACTIVE modes use (`applySpeedLimit()`, ceiling limiter included), optionally capped by a
  direct-zone throttle ceiling. Above the threshold the governor works exactly as today.
- **Hysteresis, two operator settings** (NVS `"speed"`, web Calibration card, same pattern as the
  other `gov_*` settings; design D2–D4):
  - **engage** `gov_dz_eng` (direct → governor), m/s, range 0 or 0.5–4.0; **0 switches the zone
    off** (today's behaviour). Default **1.8 m/s (6.5 km/h)** (owner decision for the buggy; the
    same value proposed for the quad bike, to confirm on the vehicle). On the buggy the first
    200 ms window with **3 or more pulses** (reading 2.07 m/s) engages, a 2-pulse reading (1.38)
    never does; on the quad (q = 0.142 m/s) it is ≈ 13 pulses per window.
  - **release** `gov_dz_rel` (governor → direct), m/s, range 0–3.0. Default **1.0 m/s
    (3.6 km/h)** (owner decision for the buggy; proposed for the quad): on the buggy readings of
    **at most 1 pulse per window** (≤ 0.69 m/s), on the quad ≤ 7 pulses per window (≤ 0.995 m/s),
    held for `GOV_DZ_RELEASE_HOLD_MS` (600 ms = 3 sample windows), return to direct.
  - **A stop request at low speed** (stick in the 5 % dead-band, or a brake command) at a reading
    below the engage threshold returns to direct at once, so a new nudge is direct throttle again.
  - Each default sits **between two speed quanta**, not on one: a k-pulse reading is at most
    k × 0.69 m/s and loop jitter makes it a little less, so a threshold exactly on a quantum would
    depend on jitter (D3).
  - **Effective thresholds**, recomputed on every evaluation from the settings, the limit `L`, the
    governor's lowest setpoint `vMin = min(1.4 m/s, 0.5 × L)` and the live speed quantum
    `q = mm per pulse / 200 ms` (D4):
    `engageEff = min(gov_dz_eng, 0.75 × L)`;
    `releaseEff = max(0, min(gov_dz_rel, 0.75 × vMin, engageEff − q))`.
    The release is therefore always below the governor's lowest setpoint and at least one quantum
    below the engage. A stored setting is never rewritten by the clamp. At 10 km/h and above the
    defaults pass through unchanged on both vehicles (1.8 / 1.0; quad table in design D13).
- **Direct-zone throttle ceiling** `gov_dz_max`, %, range 5–100, default **100** on both vehicles
  (owner decision: the pilot doses by hand). Below 100 it protects against an accidental full stick
  in the zone (D5); lowering it is the operator's choice.
- **The zone applies in every gear that has a limit** (owner decision): on the buggy L, H and R,
  because the governor does; the quad bike has no gear ceilings, so there it applies wherever a
  `SPEED_MAX` limit is in force.
- **`gov_launch` is kept and renamed "take-over throttle limit"** (owner decision, D6). Its main
  job becomes the **take-over cap**: at the direct → governor hand-over the integrator starts at
  min(last throttle, `gov_launch`), as it does today at every engagement. The output starts at the
  last throttle, so there is **no step**. A throttle reduction toward the governor's value at
  `thr_slew` happens only when the direct throttle was above `gov_launch`; after the take-over the
  governor may use up to 100 %. Its standstill-cap role stays in the law, but in ACTIVE a reading
  below 0.05 m/s now only happens briefly (or with the zone off).
  - Web label: uk "Стартовий газ, макс. (%)" → **"Максимальний газ при переході (%)"** (the
    owner's own wording), en "Start
    throttle limit (%)" → **"Take-over throttle limit (%)"**; its ⓘ help is rewritten for the new
    role (both languages), as are the card help, the field-tuning help, the setter reply text,
    `Changelog.h` and `WEB_PORTAL_SETUP.md`.
  - **Identifiers do not change:** NVS key `gov_launch`, telemetry key `gov_launch`, command
    `set_gov_launch`. Stored values on existing boards stay in use; no migration. C++ names
    (`GOV_LAUNCH_*`, `govLaunchPct_`, `startCapPct`) stay, with a comment naming the new role.
- **New compiled buggy (`aztec`) defaults = the pilot's field tuning** (owner decision, D12):
  Kp **7.0** % per m/s (was 1.0), Ki **2.0** %/s per m/s (was 0.35), setpoint acceleration
  **3.0** m/s² (was 1.0), deceleration **0.5** m/s² (was 2.5), take-over throttle limit **40 %**
  (was 4 %). Three of them sit on a range end (acceleration max, deceleration min, limit max); the
  validators are inclusive, so they are valid. The quad bike's Kp / Ki / acceleration /
  deceleration / take-over limit defaults are unchanged (3.0 / 1.0 / 1.0 / 2.5 / 10 %; the
  take-over limit stays 10 % with the zone on, owner decision, D13). Existing
  boards keep their NVS-stored values; the defaults matter for new boards and an erased `"speed"`
  namespace. Caveat: Kp 7.0, acceleration 3.0 and 40 % were tuned partly to compensate for the slow
  launch that the direct zone removes; Kp 7.0 turns one speed quantum (0.69 m/s) into ≈ 4.8 % of
  throttle; three of five values sit at slider limits. Re-tuning after the direct zone is
  field-tested stays a follow-up.
- **Governor → direct hand-over** uses the existing blend-out at `thr_slew` (D7). Inside the zone a
  brake command holds the throttle at idle, as it does in ACTIVE (D8), so leaving ACTIVE under a
  brake cannot re-open the throttle.
- **Unchanged:** behaviour at and above the engage threshold; OFF / NOLIMIT / BYPASS / NOSPEED; the
  governor never brakes; the park-brake drive-away throttle hold; the N / UNKNOWN / shift clip and
  bypass; the opening-rate limit at the servo; the no-speed fail-open and its warnings.
- **Telemetry / web:** `gov_state` gets the token `lowspeed`; five new keys `gov_dz_eng`,
  `gov_dz_rel`, `gov_dz_max`, `gov_dz_eng_eff`, `gov_dz_rel_eff`. The governor card gets three
  slider rows with their own ⓘ help (en + uk, Ukrainian labels "Регулятор вмикається від",
  "Повернення до прямого газу нижче", "Прямий газ на малій швидкості, макс."). The governor row
  shows "мала швидкість — газ напряму (регулятор від NN км/год)". The `gov_launch` row is renamed
  and its help re-worded for its take-over role (above). Commands `set_gov_dz_engage`, `set_gov_dz_release`,
  `set_gov_dz_max`.
- **GCS:** no new message. The existing recovery `STATUSTEXT` "Gov: speed OK - governing" is also
  sent when the no-speed warning ends because the speed became valid and the mode is `LOWSPEED`
  (after a first pulse the mode is now normally `LOWSPEED`, not ACTIVE).
- **Known consequence, stated plainly (D9).** At a low limit the governor engages close to the
  limit: at 10 km/h it engages at 6.5 km/h, and the reading lags 0.2–0.3 s. A large stick in the
  zone carries a high direct throttle into the hand-over, and the ceiling limiter stands down in
  ACTIVE, so **the speed can overshoot the limit briefly** on hard acceleration. Model: full stick,
  `gov_launch` 40 % (the new buggy default), `thr_slew` 80 %/s → ≈ 0.75 s to close from 100 % to ≈ 40 % + P, worth several
  km/h. In the zone itself the ceiling limiter stays active: at 10 km/h its taper starts at
  8.0 km/h, above the 6.5 km/h engage, so it only matters at limits below ≈ 7 km/h or if the
  reading jumps past the engage threshold. With the ceiling default at 100 % (owner decision) the
  mitigations are **operator-side only**: a lower `gov_dz_max`, a lower take-over throttle limit
  (`gov_launch`), or a lower `gov_dz_eng`. The field check stays in tasks (6.4).
- **Quad bike port (owner decision, D13).** After the work is implemented and field-validated on
  `aztec`, the change is ported to `master` (quad bike) and from there to `old-board`, with the
  zone **on by default** on the quad. Proposed quad defaults, to confirm on the vehicle: engage
  1.8 m/s, release 1.0 m/s, ceiling 100 % (the same as the buggy: the quad's finer quantum resolves
  them well, ≈ 12.7 and ≈ 7.0 quanta per window). The quad's Kp 3.0 / Ki 1.0 / acc 1.0 / dec 2.5 /
  take-over limit 10 % stay; the take-over limit default stays 10 % with the zone on (owner
  decision). The rename of `gov_launch` to "take-over throttle limit" applies on
  the quad too (the web page is shared). **Known, accepted behaviour:** with the zone on, every
  direct → governor hand-over where the pilot's throttle is above 10 % closes the throttle toward
  10 % + P at `thr_slew` (example: 30 % at the take-over → ≈ 10–12 % within ≈ 0.25 s at 80 %/s, a
  felt sag; at 20 % the drop is ≈ 10 points; at 10 % or less nothing happens). The pilot raises
  the take-over limit with its slider if needed; the quad field check (tasks 8.3) confirms that
  10 % is acceptable and notes the value the pilot settles on.
- **Version / docs:** `FIRMWARE_VERSION` 1.6.8 (next free on `aztec`), `Changelog.h` uk + en,
  `WEB_PORTAL_SETUP.md` governor section (new setting names, the renamed limit, the new buggy
  defaults in its defaults table). The quad port takes the next free version on `master` at port
  time (`master` is at 1.6.6 today) and the next one on `old-board` (1.5.36 today), with its own
  `Changelog.h` entries and the quad's defaults in `WEB_PORTAL_SETUP.md`.

### Decisions (owner)
- **Default thresholds** engage 1.8 m/s (6.5 km/h, ≥ 3 pulses per window on the buggy) and release
  1.0 m/s (3.6 km/h, ≤ 1 pulse per window) are kept (D3).
- **Default direct-zone throttle ceiling** `gov_dz_max` = 100 % (D5); the D9 overshoot is handled
  operator-side.
- **Reverse gear:** the zone applies in every gear that has a limit, L, H and R (an assumption in the
  earlier draft; D2).
- **Quad bike:** the change is ported to `master` / `old-board` with the zone enabled by default
  (the earlier draft assumed zone off on the quad; D13). Order: implement and
  field-validate on `aztec` first, then port.
- `gov_launch` is kept as the take-over cap and renamed "take-over throttle limit" (D6).
- The buggy defaults become the pilot's field tuning, take-over limit 40 % (D12).
- **Quad take-over throttle limit** default stays 10 % (`master:include/Constants.h:919`) with the
  zone on; the hand-over sag above 10 % is a known, accepted behaviour (D13).
- **Ukrainian label** of the renamed `gov_launch`: "Максимальний газ при переході (%)", the owner's
  own wording (D6); English "Take-over throttle limit (%)".

### Assumptions (the owner may overrule any of them)
- **A1. Fixed constants, not settings:** the release hold (600 ms), the engage clamp (0.75 × L) and
  the release clamp (0.75 × vMin, engage − q).
- **A2. No new MAVLink field.** `gov_state` is web-only today (MAVLink only carries the two
  governor `STATUSTEXT` texts); this stays so.
- **A3. Quad defaults** engage 1.8 / release 1.0 m/s / ceiling 100 % are proposed by analysis
  (D13), not tuned on the quad; they are confirmed or changed in the quad field check (tasks 8).

### Out of scope (possible follow-ups)
- Period-based (edge-timestamp) speed measurement, which would remove most of the quantisation.
- A closed-loop creep mode (governed speed below the engage threshold).
- Break-away throttle preload (feed-forward at the hand-over or at launch).
- Re-tuning the new buggy defaults (Kp 7.0 / Ki 2.0 / acceleration 3.0 / deceleration 0.5 /
  take-over limit 40 %) once the direct zone has been field-tested: they were found with the slow
  governed launch still in place and partly compensate for it, and three of them sit on a slider
  limit (D12).
- Re-fitting the buggy plant model in `test/test_speed_governor` to field data (D12: the archived
  model predicts hunting at Kp 7.0, which the field does not show).

## Open Questions
None remain.

Decided by the owner:
- the approach: a low-speed direct zone (direct throttle below the engage speed, governor above;
  D2);
- default thresholds engage 1.8 m/s / release 1.0 m/s kept (D3);
- default direct-zone throttle ceiling 100 % (D5);
- the zone applies in every gear with a limit, L, H and R (D2);
- port to the quad bike (`master`, `old-board`) with the zone on by default, after field
  validation on `aztec`, with the same speed defaults (1.8 / 1.0 m/s, 100 %) proposed and
  confirmed on the vehicle (D13, tasks 8.5);
- `gov_launch` kept as the take-over cap and renamed "take-over throttle limit" (D6);
- buggy defaults = the pilot's field tuning, take-over limit 40 % (D12);
- quad take-over throttle limit default stays 10 % with the zone on; the hand-over sag above 10 %
  is a known, accepted behaviour, and the pilot adjusts the limit with its slider if needed
  (D13, field check 8.3). Units that stored `gov_launch` keep their value;
- Ukrainian label of the renamed setting: "Максимальний газ при переході (%)" (owner's own
  wording; English "Take-over throttle limit (%)"; D6).

## Impact
- Affected specs:
  - `vehicle-systems`: MODIFIED "Speed Governor" (default-gains scenario, renamed limit), "Speed
    Governor Settings" (new buggy defaults, renamed limit, defaults inside their ranges), "Speed
    Governor Hand-Over and Speed-Sensor Fail-Open"; ADDED "Speed Governor Low-Speed Direct Zone",
    "Low-Speed Direct Zone Throttle Ceiling".
  - `web-control`: MODIFIED "Speed Governor Configuration via Web Interface".
  - `web-telemetry`: MODIFIED "Speed Governor Telemetry", "Speed Governor State Display".
  - `mavlink-interface`: MODIFIED "Speed Governor Status Text".
- Affected branches: `aztec` first (buggy, firmware 1.6.8); then `master` (quad bike) and
  `old-board` (quad bike, hand-wired DevKitC-1) by a port after the `aztec` field validation (D13,
  tasks 7–8). `master` is fully merged into `aztec`, so the port is a re-application of this
  change's commits onto `master`, not a merge of `aztec`.
- Affected code (`aztec`): `include/SpeedGovernorLaw.h` (mode `LOWSPEED`, zone state and
  hysteresis, effective thresholds, validators), `include/Constants.h` (`GOV_DZ_*`, NVS keys,
  version, the five buggy `GOV_*_DEFAULT` values and their comment block `:1059-1084`, compile-time
  range checks of the defaults), `include/VehicleController.h`, `src/VehicleController.cpp`
  (`commandThrottlePct()`, `govSetMode()`, settings load / setters, commands), `src/main.cpp`
  (`report.govActive` → speed-valid governing modes), `src/MavlinkInterface.cpp` (recovery text
  condition), `include/WebPortal.h`, `src/WebPortal.cpp`, `src/TelemetryManager.cpp`,
  `data/index.html`, `include/Changelog.h`, `test/test_speed_governor/test_main.cpp` (new tests,
  and the buggy default set `kBuggy` with every test built on it re-baselined, tasks 4.10),
  `WEB_PORTAL_SETUP.md`.
- Behaviour on existing units: with the governor switch on, moving off and low speed become direct
  throttle as soon as the firmware is flashed (absent `gov_dz_eng` = the build default 1.8 m/s).
  Setting the engage to 0 restores today's behaviour. Switch off: no change at all. A unit that
  has stored its own `gov_kp` / `gov_ki` / `gov_acc` / `gov_dec` / `gov_launch` keeps them; a key
  that was never written now reads as the new buggy default (for example a unit that only ever
  saved Kp gets Ki 2.0, acceleration 3.0, deceleration 0.5 and take-over limit 40 % instead of
  0.35 / 1.0 / 2.5 / 4 %).
- Behaviour on existing quad units after the port is flashed: the same — with the governor switch
  on, moving off and low speed become direct throttle at once (absent `gov_dz_eng` = the build
  default, proposed 1.8 m/s). The governed launch with its 10 % standstill cap is gone with the zone
  on, and a large stick from rest is the full stick up to 6.5 km/h (unless `gov_dz_max` is lowered);
  hand-overs above the 10 % take-over limit sag (accepted by the owner; the pilot raises the limit
  with its slider if needed, D13). Rollback without reflash: set the
  engage speed to 0. The quad's stored `gov_*` values and its compiled Kp / Ki / acc / dec / launch
  defaults do not change. Switch off: no change.
- No NVS migration: three new keys in the existing `"speed"` namespace (never `clear()`ed).
- LittleFS image must be uploaded.
- Telemetry: +5 scalar keys (≈ 0.1 KB) against ≈ 0.55 KB headroom in `StaticJsonDocument<10240>`
  on `aztec` (`src/WebPortal.cpp:800-811`); `master` / `old-board` use `StaticJsonDocument<9216>`
  with ≈ 0.8 KB headroom per their capacity comment, re-checked at port time. The pending `reduce-web-heap-usage` change touches the
  same document and `data/index.html` governor pending-value handling. Whichever lands second
  re-checks the budget.
- Related changes: builds on `add-speed-governor` (archived 2026-11-24, 1.5.35) and its hand-over
  rules (design D8 there). No in-flight change MODIFIES a governor requirement
  (`add-headlight-washer-relay` only mentions the governor switch as a UI pattern).
