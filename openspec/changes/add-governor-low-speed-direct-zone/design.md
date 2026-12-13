# Design: add-governor-low-speed-direct-zone

## Context
The speed governor (`add-speed-governor`, archived 2026-11-24, firmware 1.5.35) turns the throttle
input into a speed setpoint while it is ACTIVE. The pieces this change touches:

- **Pure law** `include/SpeedGovernorLaw.h`:
  - `govModeSelect()` `:57-63`: OFF → NOLIMIT → BYPASS → NOSPEED → ACTIVE, first match wins.
  - `govTargetMs()` `:87-95`: stick ≤ 5 % → 0; above it `vMin … L`, `vMin = min(1.4, 0.5 × L)`.
  - `govPrime()` `:101-109`: setpoint = measured speed, output = last commanded throttle `u0`,
    integrator = `min(u0, startCap)` (`:106`).
  - `govStep()` `:117-157`:
    - stop resets setpoint, integrator and output to 0 (`:122-128`);
    - setpoint ramp `:131-138`;
    - `uMax` = start cap while the reading is < `standstillMs` (`:143`);
    - output slew at `thr_slew` `:153-155`.
  - Blend-out helpers `govBlendStep()` / `govBlendDone()` `:159-169`.
- **Glue** `VehicleController::commandThrottlePct()` `src/VehicleController.cpp:2006-2108`:
  - pass-through when off `:2010-2014`;
  - mode select `:2022-2025`;
  - prime on entry / gap `:2043-2046`, with `throttle_.getLastCommandedPct()` = the percent
    actually written after the opening-rate limit (`src/ThrottleController.cpp:67-70`);
  - limiter stand-down in ACTIVE `:2064-2072`;
  - non-ACTIVE path = `applySpeedLimit(demand)` plus the blend-out `:2081-2107`.
- `govSetMode()` `:2110-2133` starts the blend when leaving ACTIVE (except into BYPASS) and resets
  the governor on every mode change, so every entry into ACTIVE primes.
- The park-brake hold re-primes / restarts the blend from idle (`:1685-1696`).
- **Limiter** `applySpeedLimit()` `:1922-2000`: taper band `0.2 × L` clamped to 0.5–1.4 m/s
  (`include/Constants.h:1022-1024`), integral trim, slew `thr_slew`; it fails open on an invalid
  speed (`:1946-1957`).
- **Constants** `include/Constants.h:1067-1098`: `GOV_STANDSTILL_MS` 0.05, `GOV_MIN_SETPOINT_MS`
  1.4, `GOV_STICK_DEADBAND_PCT` 5, keys `gov_*`. Today's compiled buggy defaults are Kp 1.0 /
  Ki 0.35 / acc 1.0 / dec 2.5 / start 4 % (`include/Constants.h:1069-1081`). The field unit runs
  operator values Kp 7.0 / Ki 2.0 / acc 3.0 / dec 0.5 / start 40 %; this change makes them the
  compiled buggy defaults (D12).
- **Speed sensor** `src/SpeedSensor.cpp:128-223`, sampled at most every `SPEED_SAMPLE_INTERVAL_MS`
  = 200 ms (`:133-138`, `include/Constants.h:939`). Calibration on `aztec`: 15 pulses/rev, 2070 mm
  (`include/Constants.h:970-971`), both settable from the web (`speed_cal_ppr` / `speed_cal_circ`,
  ranges `:974-977`). So 138 mm per pulse, and the **speed quantum** `q = 138 mm / 200 ms =
  0.69 m/s` (2.48 km/h). The quad bike (`master` / `old-board`): 70 pulses/rev, 1990 mm
  (`master:include/Constants.h:825-826`), same 200 ms interval (`:795`) → 28.4 mm per pulse,
  q = 0.142 m/s (0.51 km/h). The sampling and window logic of `src/SpeedSensor.cpp` is the same on
  `master` (the only difference is where the odometer save is checked).

### What the reading really looks like at low speed (verified, refines the brief)
- **Window with k ≥ 1 pulses:** `speed = k × mmPerPulse / windowMs`. `windowMs` is the time since
  the last window that saw pulses, or `dtMs` after a stale zero (`:177-186`), and is never below
  200 ms (`:134-136`). So **a k-pulse reading is at most k × q**. Loop jitter (a 205–230 ms window)
  makes it a few % less: 3 pulses read 2.07, 2.02 or 1.80 m/s at 200, 205 or 230 ms.
- **Pulses further apart than one window** (crawling): the next pulse divides by the whole gap, so
  **sub-quantum readings** q/2, q/3 … appear (0.35, 0.23 … m/s). Readings are therefore *not* only
  0 / 0.69 / 1.38 / 2.07, as the brief assumed; at a crawl they are 0.69 / n.
- **Windows without pulses:** the reading decays along `lastMoving − 2.2 m/s² × silence`
  (`:203-206`). From 0.69 it reaches 0 after ≈ 0.31 s; from 2.07, one empty window reads 1.63.
  After 2 s of silence it is 0 and the next pulse uses `dtMs` (`:218-222`, `:183`).
- **First pulse after rest:** 138 mm of travel. After > 2 s at rest it reads k × q for that window
  (normally 0.69). After a shorter stop it reads 138 mm / time since the previous pulse
  (sub-quantum).
- **Validity:** `isValid()` is false until the first pulse since boot (`include/SpeedSensor.h:64`).
  The governor is NOSPEED (direct throttle) until then.

## Goals / Non-Goals
- Goals:
  - Moving off and low-speed manoeuvring without throttle delay: below a speed threshold the stick
    is the throttle, as with no limit.
  - The governor still holds the speed once moving, with no change above the threshold.
  - No chatter between direct and governed with the buggy's quantised readings.
  - No throttle step at either hand-over.
- Non-Goals:
  - Better speed measurement (period-based), creep control, launch feed-forward, re-tuning the
    defaults after the zone is field-tested (follow-ups). Adopting the field-validated buggy values
    as defaults *is* in scope (D12); deriving better ones is not.
  - Any change to OFF / NOLIMIT / BYPASS / NOSPEED, the brake, the park brake, the gear-change clip
    or the limiter law.

## Decisions

### D1. Why the governor is slow from rest (the field symptom, from the code)
In ACTIVE at rest:
- a stop request leaves setpoint, integrator and output at 0 (`SpeedGovernorLaw.h:122-128`);
- the setpoint starts at the measured 0 (`govPrime`) and ramps at `acc` (`:131-138`);
- the output is `Kp × (vr − v) + I`, capped at the start throttle limit while `v < 0.05` (`:143`).

With the field values (Kp 7, acc 3 m/s²) the P part rises at ≈ 21 %/s until the setpoint reaches
the target. For a small stick the target is near vMin = 1.4 m/s, so P tops out at ≈ 10 %, and the
rest comes from `Ki × e` ≈ 2.8 %/s. The throttle at which the Aztec breaks away is therefore reached
after ≈ 1–3 s depending on the stick. Once the first pulse arrives (138 mm later) the reading jumps
to 0.69 m/s, at least 0.2 s late, while the throttle has kept rising: the lurch. Each release resets
everything (`:122-128`), so nudging restarts from 0. **Tuning cannot remove this.** Higher Kp / acc
already sit at the slider ends, and the 0.05 m/s standstill test cannot see motion below one pulse.
Direct throttle has none of these delays: the only rate limit is the optional opening slew (default
off).

### D2. A new mode `LOWSPEED`, between NOSPEED and ACTIVE
`GovMode` gets `LOWSPEED` (token `lowspeed`). Mode selection becomes OFF → NOLIMIT → BYPASS →
NOSPEED → (zone direct ? LOWSPEED : ACTIVE). The zone decision is a new pure function with its own
state (it needs memory for the hysteresis and the release hold), for example:

```
struct GovZoneState { bool direct; float lowForS; };   // reset(): direct = true, lowForS = 0
bool govZoneStep(GovZoneState&, bool zoneEnabled, bool enteringFromOther, float speedMs,
                 bool stopRequested, float engageEff, float releaseEff, float holdS, float dtS);
```

- `zoneEnabled` false (`gov_dz_eng` = 0) → never direct (today's behaviour). This is the rollback
  on either vehicle; the build default has the zone on on both (D11, D13).
- **Entry from any other mode** (OFF, NOLIMIT, BYPASS, NOSPEED, gap): direct if `speed <
  engageEff`, else ACTIVE. A limit that appears at 25 km/h therefore enters ACTIVE as today. The
  first pulse after boot, or leaving a gear change near rest, enters LOWSPEED.
- **LOWSPEED → ACTIVE:** `speed ≥ engageEff`, on the first such evaluation.
- **ACTIVE → LOWSPEED** when either:
  - (a) `speed < releaseEff` continuously for `GOV_DZ_RELEASE_HOLD_MS` (600 ms, three sample
    windows); or
  - (b) a stop request (stick ≤ dead-band, or brake command) with `speed < engageEff`, at once.
- **Gears (owner decision):** the zone applies wherever the governor does, i.e. in every gear that
  has a limit — L, H and R on the buggy (R has the 20 km/h gear ceiling). It is not excluded in R.
  The quad bike has no gear ceilings; there the zone applies whenever a `SPEED_MAX` limit exists.
- The zone state lives in `VehicleController` next to `gov_` and is reset with the mode
  (`govSetMode()`). LOWSPEED is "not ACTIVE" everywhere the glue tests `govMode_ == ACTIVE`:
  - limiter stand-down;
  - getters `getGovSetpointMs()` / `getGovOutputPct()` (`include/VehicleController.h:444-446`);
  - the park-brake re-prime `:1689`;
  - at-idle badge cleared in `govSetMode()`.

  That is exactly the direct path the other modes use, which is the point.

Why (b): it gives the "repeated nudges" behaviour: releasing the stick at walking pace drops back to
direct, and the next nudge is direct throttle again. Above the engage threshold a release still
means "stop" in ACTIVE (idle at once), and the zone takes over when the speed falls below the
engage threshold.

Why the hold in (a): the governor regulates the vehicle at no less than vMin (1.4 m/s = 2.03 q on the
buggy). On a dip toward 1.1 m/s (1.6 pulses per window) single 1-pulse windows (0.69) appear between
2-pulse ones. Without a hold each of them would hand the throttle to the stick: chatter, and a jump
from the governor's few % to the stick value. Three consecutive ≤ 1-pulse windows need the true
speed at or below ≈ 1 q for 0.6 s: the vehicle really slowed to half the setpoint (blocked, steep
ramp), and the governor was already pushing against it.

- Alternatives considered:
  - **Release only on a stop request** (no speed release): a vehicle that stalls on a ramp with the
    stick held would stay governed with the 0.05 m/s start cap (ACTIVE at standstill), the very
    case this change removes. Rejected.
  - **No hold, larger gap between vMin and release:** the gap is at most 1.4 − 0.69 m/s, less than
    one quantum, so this does not work on the buggy without raising vMin. Rejected.
  - **Hysteresis inside `govStep()` without a new mode:** the direct path must run
    `applySpeedLimit()` and the blend, which live in the glue. A mode keeps the law pure and the
    telemetry honest. Rejected.

### D3. Defaults sit between quanta and mean "pulses per window"
**Decision (owner):** the defaults engage 1.8 m/s and release 1.0 m/s are kept for the buggy. The
same values are proposed for the quad bike (D13, to confirm on the vehicle).

Readings are at most k × q for k pulses and jitter pulls them down (Context). A threshold placed
exactly on a quantum (2.07) would engage on a 200 ms window but not on a 205 ms one. The defaults
are therefore placed between quanta:

| Setting | Default | Meaning at q = 0.69 m/s (buggy) | Robust because | Meaning at q = 0.142 m/s (quad, proposed) |
|---|---|---|---|---|
| engage `gov_dz_eng` | **1.8 m/s** (6.5 km/h) | first window with ≥ 3 pulses (2.07 nominal) | 2 pulses read ≤ 1.38; 3 pulses read ≥ 1.8 up to a 230 ms window | ≥ 13 pulses (1.85 nominal; ≥ 1.8 up to a 205 ms window, else 14) — one quantum is 8 % of the threshold, so jitter is immaterial |
| release `gov_dz_rel` | **1.0 m/s** (3.6 km/h) | windows with ≤ 1 pulse (≤ 0.69) | 1 pulse reads ≤ 0.69; 2 pulses read ≥ 1.0 up to a 276 ms window | ≤ 7 pulses (≤ 0.995, a window is never shorter than 200 ms); 8 pulses read ≥ 1.0 up to a 227 ms window |

This is what the brief's "7.5 km/h = 3 pulses, 2.5 km/h = 1 pulse" means, expressed as a reading
threshold. The decay envelope does not break it: after a 3-pulse reading an empty window reads 1.63,
and by then the mode is ACTIVE, where only `releaseEff` and the hold count.

**Dependency on calibration.** The defaults are fixed numbers in m/s, chosen for the buggy's
q = 0.69 m/s. They are *not* derived from the calibration at run time: on the quad (q = 0.142) a
derived 2.5 q / 1.5 q would be 1.3 / 0.8 km/h, a zone too small to fix the launch delay, which is a
law problem (D1) and not a quantisation one. The calibration enters through the use-time clamp
`releaseEff ≤ engageEff − q` (D4) and through the web hint, which shows each threshold in pulses per
200 ms from `speed_ppr` / `speed_circ_mm`. If the owner changes the buggy's wheel or pulse count, the
hint shows whether the thresholds still sit between quanta. On the quad 1.0 m/s lies only 0.005
m/s above the 7-pulse quantum; that is harmless (the reading cannot exceed k × q), and with the
fine quantum the exact pulse count does not matter there.

- Alternative considered: **store the thresholds as pulse counts per window.** Exact and
  calibration-proof, but the operator thinks in km/h and the limit is in km/h. Rejected for the UI;
  the hint gives the pulse view.

### D4. Effective thresholds (use-time clamp, never rewrites a setting)
On every evaluation, with `L` the effective limit, `vMin = min(GOV_MIN_SETPOINT_MS, 0.5 × L)` and
`q = (wheel circumference mm / pulses per rev) / SPEED_SAMPLE_INTERVAL_MS`
(`SpeedSensor::getWheelCircumferenceMm()` / `getPulsesPerRev()`, `include/SpeedSensor.h:97-98`):

```
engageEff  = min(gov_dz_eng, GOV_DZ_ENGAGE_MAX_FRAC (0.75) × L)
releaseEff = max(0, min(gov_dz_rel, GOV_DZ_RELEASE_MAX_FRAC (0.75) × vMin, engageEff − q))
```

- **Release below engage:** guaranteed by `engageEff − q`, at least one quantum of hysteresis. The
  settings themselves are validated only against their own ranges. An operator moving one slider
  past the other is not refused; the clamp resolves it, and the effective values are reported.
- **Release below the governor's lowest setpoint:** `≤ 0.75 × vMin`, so the governor cannot
  regulate the vehicle down into the zone at its lowest stick.
- **Engage below the limit:** `≤ 0.75 × L`, so the governor always has a band below the limit to
  take over in, and the target of a full stick (L) is above the engage.

Worked values, buggy defaults (1.8 / 1.0), q = 0.69:

| Limit | vMin | engageEff | releaseEff | Note |
|---|---|---|---|---|
| 20 km/h (5.56), also R | 1.40 | 1.80 | 1.00 | defaults unchanged |
| 10 km/h (2.78) | 1.39 | 1.80 | 1.00 | unchanged (0.75 L = 2.08) |
| 7 km/h (1.94) | 0.97 | 1.46 | 0.73 | engage still ≥ 3 pulses per 200 ms |
| 5 km/h (1.39) | 0.69 | 1.04 | 0.35 | release only at a crawl or decay |
| 3 km/h (0.83) | 0.42 | 0.63 | 0 | speed release disabled; only a stop request returns to direct |

At limits below ≈ 7 km/h the zone and the governor are both at the edge of what a 0.69 m/s quantum
can resolve; this is accepted and listed as a risk.

- Alternatives considered:
  - **Reject settings that violate the order:** the order depends on `L` and on the calibration,
    which change at run time. Rejected.
  - **Disable the zone when L is low:** would bring back the slow launch exactly at the low limits
    (platform loading at 5–10 km/h). Rejected.

### D5. Direct-zone throttle ceiling `gov_dz_max`
In LOWSPEED the throttle is `applySpeedLimit(min(demand, gov_dz_max))`. The same capped value is the
target of a blend-out that ends in LOWSPEED. Range 5–100 %, step 1, default 100 on both vehicles
(**owner decision**: the pilot doses by hand; a lower value is the operator's mitigation for D9 and
for an accidental full stick). The ceiling does not apply in OFF / NOLIMIT / BYPASS / NOSPEED (today's
path, untouched) nor in ACTIVE. The park-brake drive-away latch keeps reading the raw demand
(`applyOperatorThrottle()` `:1651-1660`), so a ceiling below the 10 % drive-away threshold does not
block the release.

A stick inside the governor's 5 % dead-band (`GOV_STICK_DEADBAND_PCT`) is not a stop in LOWSPEED:
it passes through as a direct throttle of 0–5 % (through the limiter), exactly as with the governor
off. The dead-band only matters as a stop request for the zone selection (D2 rule (b)) and in
ACTIVE. Documented, not changed (review nit).

- Alternative considered: **reuse `gov_launch` (1–40 %) as the ceiling.** It already exists and
  meant "throttle from rest", but its range tops out at 40 % (a default of 100 % is wanted here),
  and it keeps a separate role at the take-over (D6). One knob with two meanings would force a bad
  compromise. Rejected (D6).

### D6. `gov_launch` is kept and renamed "take-over throttle limit"; the integrator cap stays
**Decision (owner):** keep the setting and its integrator-cap behaviour, and rename it for the
operator to match its new main role. Today `govPrime()` starts the output at `u0` (last commanded throttle) and the integrator at
`min(u0, gov_launch)` (`SpeedGovernorLaw.h:106`). Applied to the new hand-over at `engageEff`:

- **No step**: the first output equals `u0` (`:105`). This already satisfies the brief's "no step
  in commanded throttle at hand-over" without a code change.
- If `u0 > gov_launch` the output then moves at `thr_slew` toward `gov_launch + P`: a deliberate
  closing, not a step. With 40 % (the operator's value, and the new buggy default, D12) and a
  hand-dosed 10–30 % at 6.5 km/h nothing is felt. With the old compiled default of 4 % every
  hand-over above 4 % would close noticeably; this is one reason the default rises (D12). After
  the take-over the governor may use up to 100 %; the limit only bounds what it inherits.
- Why keep the cap: in ACTIVE the ceiling limiter stands down. An integrator primed at a high `u0`
  unwinds only at `Ki × e`. Example: 60 % at the hand-over, target ≈ 3.8 m/s at a 20 km/h limit,
  Kp 7 → P would need an error of ≈ −8 m/s to cancel it. The vehicle would run far past the
  setpoint, and past a 10 km/h limit, for seconds. The cap bounds that by the operator's own
  setting.
- The standstill role (`uMax = gov_launch` below 0.05 m/s, `:143`) stays in the law. With the zone
  on, ACTIVE at a reading below 0.05 m/s happens only briefly: a vehicle blocked after engaging
  decays to 0 in ≈ 0.8 s, and the release hold returns it to direct 0.6 s after the reading drops
  below `releaseEff`. With the zone off it is exactly today's launch.

**Rename (operator-facing only).** The Ukrainian label is the owner's own wording, "Максимальний
газ при переході (%)"; the Ukrainian texts name the moment the governor takes over from direct
throttle "перехід" ("при переході на регулятор", "у момент переходу"), the English ones
"take-over".

| Where | Before | After |
|---|---|---|
| Row label, uk (`lbl_gov_launch`) | "Стартовий газ, макс. (%)" | "Максимальний газ при переході (%)" (owner's wording) |
| Row label, en | "Start throttle limit (%)" | "Take-over throttle limit (%)" |
| Card help `gov_help` (uk / en) | "Стартовий газ, макс." / "Start throttle limit" paragraph | renamed, take-over role first |
| Field tuning `gov_tuning_help` | "Does not move off … raise the start throttle limit" | move-off advice only for zone off (engage 0) |
| Setter reply / `[GOV]` log | "Governor start throttle limit set to …" / "start limit" | "Governor take-over throttle limit set to …" / "take-over limit" |
| `Changelog.h`, `WEB_PORTAL_SETUP.md`, specs | "start throttle limit" | "take-over throttle limit" (two `vehicle-systems` scenario titles keep "Start throttle limit …": the OpenSpec archiver matches MODIFIED scenarios by title; their text uses the new name) |

**Identifiers stay** (so stored values survive and nothing migrates): NVS key `gov_launch`,
telemetry key `gov_launch`, web command `set_gov_launch`, the i18n keys `lbl_gov_launch` /
`gov_launch_help`, and the C++ names `GOV_LAUNCH_DEFAULT_PCT` / `_MIN_PCT` / `_MAX_PCT`,
`GOV_LAUNCH_NVS_KEY`, `GOV_LAW_LAUNCH_*`, `govLaunchValid()`, `govLaunchPct_`,
`SpeedGovernorParams::startCapPct`, `processSetGovLaunchCommand()`. Each gets (or keeps) a comment
"take-over throttle limit (formerly start throttle limit)". Renaming any of them buys nothing
functional: the NVS key and command are a compatibility contract with stored boards and any
script; renaming the C++ names would only add churn to the port onto `master` / `old-board`
(D13), where the same operator-facing rename is applied and the identifiers also stay.

**Proposed help text** (`gov_launch_help`; spec "Take-over throttle limit label and help"; no
default stated as a number):

- en: "<b>What it is:</b> the most throttle the governor inherits from your direct throttle when it
  takes over (at "Governor takes over from"). The throttle does not jump: it starts at the throttle
  you had, and only if that was above this limit does it close toward the governor's value at the
  throttle rate. After the take-over the governor may use up to 100 %.<br><b>More →</b> the
  governor keeps more of your throttle: smoother when you accelerate hard through the take-over
  speed. Too much: right after the take-over the speed can overshoot the set speed, or a low
  limit.<br><b>Less →</b> the governor starts from less throttle: less overshoot. Too little: a
  noticeable throttle drop (the vehicle sags) every time the governor takes over.<br><b>When to
  change:</b> the vehicle sags at the take-over — raise it by 5 %. The speed overshoots right after
  the take-over — lower it by 5 %, or lower "Direct throttle at low speed, max".<br><b>Also:</b>
  while the governor is active and the wheels do not turn — only with the direct zone off
  ("Governor takes over from" = 0) or for a moment — it is the most throttle the governor gives;
  with the zone off it must be enough to move off on the steepest slope you start on."
- uk: "<b>Що це:</b> найбільший газ, який регулятор успадковує від вашого прямого газу при
  переході на регулятор (на швидкості «Регулятор вмикається від»). Газ не стрибає: він починає з
  того газу, що був, і лише якщо той був більший за цю межу, прикривається до значення регулятора
  з плавністю газу. Після переходу регулятор може давати до 100 %.<br><b>Більше →</b> регулятор
  залишає більше вашого газу: плавніше, коли ви різко розганяєтеся через швидкість переходу.
  Занадто багато: одразу після переходу швидкість може проскочити задану (або низьке
  обмеження).<br><b>Менше →</b> регулятор починає з меншого газу: менше проскакування. Занадто
  мало: щоразу при переході на регулятор помітно скидає газ (машина просідає).<br><b>Коли
  міняти:</b> машина просідає у момент переходу — збільште на 5 %. Швидкість проскакує задану
  одразу після переходу — зменште на 5 % або зменште «Прямий газ на малій швидкості,
  макс.».<br><b>Також:</b>
  поки регулятор активний, а колеса не крутяться — лише з вимкненою зоною прямого газу
  («Регулятор вмикається від» = 0) або на мить — це найбільший газ, який дає регулятор; з
  вимкненою зоною його має вистачати, щоб рушити з найкрутішого схилу, з якого ви рушаєте."

- Alternatives considered:
  - **Ukrainian label "Газ при підхопленні, макс. (%)"** (the earlier draft's wording): owner
    chose his own wording. Rejected.
  - **Ukrainian label "Газ при перебиранні керування, макс. (%)"** (earlier wording alternative):
    owner chose his own wording. Rejected.
  - **Rename the identifiers** (`gov_takeover` key / `set_gov_takeover` command): would orphan the
    stored value on every existing board (it would fall back to the default) or need a migration
    path, for no functional gain. Rejected.
  - **Prime the integrator uncapped (`min(u0, 100)`) at the direct → governor hand-over only.**
    Code: a cap argument to `govPrime()` (the caller passes 100 when the previous mode was
    LOWSPEED, `gov_launch` otherwise). Perfectly smooth for small sticks, but a large stick would
    run far past the setpoint (the 60 % example above). Rejected.
  - **Reuse `gov_launch` as the direct-zone ceiling (D5):** its 40 % range top cannot express the
    wanted 100 % default, and it would lose its take-over role. Rejected.
  - **Deprecate `gov_launch`** (keep the key, hide the slider, fix the cap at 40 % or 100 %): loses
    the operator's knob for the take-over trade-off, the main mitigation for the D9 overshoot.
    Rejected.

### D7. Governor → direct hand-over: the existing blend-out
Leaving ACTIVE for LOWSPEED goes through `govSetMode()` and starts the blend from the governor's
last output (`govBlendOnModeChange()` in `include/SpeedGovernorLaw.h`):
- the throttle moves from the governor's last output toward today's direct value
  (`applySpeedLimit(min(stick, gov_dz_max))`) at `thr_slew` (`:2095-2106`);
- a stick in the dead-band ends the blend at once;
- a brake command closes to idle and continues from there (`:2091-2100`).

Nothing new is needed. One consequence: the direct value is the *stick*. Holding a small stick
while slowing below `releaseEff` on a ramp (rule (a)) moves the throttle up to the stick value at
`thr_slew`. That is the intended behaviour: the pilot takes over.

### D8. Brake in the zone holds idle
Today a web brake (target ≥ 5 %; `applyBrake()` zeroes targets below 5 %,
`src/VehicleController.cpp:3229-3237`, so `currentBrakeTarget_ > 0` ≡ ≥ 5 %) holds idle only in
ACTIVE (`stopRequested`). Rule (b) moves ACTIVE + brake at low speed into LOWSPEED. If LOWSPEED
passed the web throttle through like NOLIMIT, a standing web throttle would re-open under the brake.
So in LOWSPEED a brake command makes the output 0, exactly as in ACTIVE, and the standing demand
applies again when the brake ends. The RC brake is unaffected: below centre the RC throttle is
already 0. OFF / NOLIMIT / NOSPEED keep today's "web brake does not change the web throttle".

#### Review findings (independent review of the implementation)
- **B1 (fixed): throttle step leaving LOWSPEED for OFF / NOLIMIT / NOSPEED / BYPASS.** In LOWSPEED
  the output is `limiter(min(stick, gov_dz_max))`, in those modes `limiter(stick)`; only leaving
  ACTIVE started a blend, so switching the governor off while crawling, or the speed sensor's
  suspicious latch (→ NOSPEED), could step the throttle up by `stick − gov_dz_max`. Fix: leaving
  LOWSPEED for any non-governed mode now starts the same hand-over blend, from the throttle last
  commanded (`throttle_.getLastCommandedPct()`), toward the new mode's value at `thr_slew`, with the
  blend-out's rules (first step dt = 0; a stick in the dead-band ends it; a brake holds idle and
  continues from there; either direction otherwise). Into BYPASS the blend is **rise-only**: a
  value below the blend (the 8.5 % gear-change clip) applies at once and ends it, so the clip is
  never exceeded nor delayed. With nothing to blend (last throttle within 0.5 % of the new value,
  e.g. ceiling 100 % and no brake) it ends on its first step: unchanged behaviour. The decision
  (`govBlendOnModeChange()`) and the step (`govBlendEval()`) are pure functions in
  `include/SpeedGovernorLaw.h`, called by `govSetMode()` / `commandThrottlePct()` and by the native
  tests' `GlueSim`, so the two cannot drift. ACTIVE exits are unchanged (from the governor's output;
  into BYPASS no blend).
- **B2 (fixed): brake held in LOWSPEED, then the governor switched off / the speed lost.** The idle
  hold (above) applies only in LOWSPEED; on exit a standing web throttle reopened at once against
  the brake. Before this change that speed was ACTIVE, whose exit blend held idle under a brake.
  The B1 mechanism restores exactly that: the throttle last commanded is 0, the blend holds 0
  while the brake is commanded (also into BYPASS) and rises from 0 at `thr_slew` when it ends.
- **B3 (accepted, no code change): entry after a bypass / drive-away hold is now LOWSPEED.** With
  the governor on, after a gear-change bypass or a park-brake drive-away hold ends below the engage
  speed, the entry rule selects LOWSPEED, so the throttle goes straight to `min(stick, gov_dz_max)`
  instead of the governor rising from the last throttle — identical to the governor-off behaviour
  after those holds. Mitigation: a non-zero servo opening rate (`open_slew`).

### D9. Overshoot at low limits and the limiter in the zone
- **In LOWSPEED the ceiling limiter runs** (`applySpeedLimit()` is the direct path, `:2082`), with
  its own fail-open. Its taper starts at `L − band`:
  - 10 km/h: band 0.56 m/s → starts at 2.22 m/s (8.0 km/h), above engageEff 1.8;
  - 7 km/h: band 0.5 → starts at 1.44, about at engageEff 1.46;
  - below ≈ 7 km/h the taper starts inside the zone and does the limiting there.
- **Overshoot at the hand-over.** The governor engages at `engageEff` with the throttle the pilot
  had. The reading lags 0.2–0.3 s (one window plus pulse phase). At a 10 km/h limit the governor
  sees 6.5 km/h when the vehicle may already be at ≈ 7.5–8 km/h. With a large stick it inherits up
  to `u0` and closes toward `gov_launch + P` at `thr_slew`: from 100 % to 40 % takes 0.75 s at
  80 %/s, during which the Aztec gains several km/h. The speed can briefly exceed the limit; the
  limiter cannot help because it stands down in ACTIVE. The same is true today for the first launch
  after boot (direct until the first pulse, archived design D8). This change makes it the normal
  case for a large stick at low limits.
  - Mitigations, **operator side only**, because the owner set the ceiling default to 100 %: lower
    `gov_dz_max` (caps what can be carried in), lower the take-over throttle limit `gov_launch`
    (caps what is kept), lower `gov_dz_eng` (earlier take-over). No firmware mitigation is part of
    this change.
  - Field check: tasks 6.4 (buggy) and 8.4 (quad).
  - Quad bike: with its 10 % take-over limit the inherited throttle is closed further (toward
    10 % + P), but from 100 % that takes ≈ 1.1 s at 80 %/s, longer than the buggy's 0.75 s; the
    quad's overshoot at a 10 km/h limit is measured in tasks 8.4.
- Alternative considered: **keep the limiter evaluated during the first second of ACTIVE.**
  Rejected for now: two loops on one throttle is what the archived D7 removed. Revisit if the field
  check shows unacceptable overshoot.

### D10. Telemetry, web and GCS
- `gov_state` gets `lowspeed`; `gov_sp` / `gov_out` stay 0 outside ACTIVE.
- New keys: `gov_dz_eng`, `gov_dz_rel` (m/s, two decimals), `gov_dz_max` (whole %),
  `gov_dz_eng_eff`, `gov_dz_rel_eff` (m/s, two decimals, the D4 values; 0 when the zone is off or
  no limit). ≈ 5 × 16 B + ≈ 25 B copied strings ≈ 0.1 KB.
- Web governor row: "мала швидкість — газ напряму (регулятор від NN км/год)" with NN from
  `gov_dz_eng_eff`. The limiter's "Limiting" row stays visible in LOWSPEED (hidden only for
  `active`, `data/index.html:5039`).
- MAVLink carries no governor state today (`gov_state` is web-only; `report.govActive`
  `src/main.cpp:470` only gates the recovery text `src/MavlinkInterface.cpp:1191-1196`). The
  recovery `STATUSTEXT` is now sent when the warning ends because the speed became valid and the
  mode is ACTIVE *or LOWSPEED*. Otherwise the INFO would never follow a no-speed warning that ended
  with the first pulse, because that pulse now lands in LOWSPEED. No other MAVLink change.

### D11. Settings
NVS namespace `"speed"`, owned by `VehicleController`. Loaded in `initCAN()` beside the other
`gov_*` keys (`src/VehicleController.cpp:405-414`). Same rules: absent / invalid → build default,
never rewritten; setters validate → persist → apply (`GOV_SETTER` pattern `:2226`).

| Setting | Key | Type | Range | Buggy default (owner decision) | Quad default (port, proposed, to confirm on the vehicle) |
|---|---|---|---|---|---|
| engage speed | `gov_dz_eng` | float, m/s | 0 (off) or 0.5–4.0 | 1.8 | 1.8 (zone on) |
| release speed | `gov_dz_rel` | float, m/s | 0–3.0 | 1.0 | 1.0 |
| direct-zone throttle ceiling | `gov_dz_max` | float, % | 5–100 | 100 | 100 (owner decision) |

Fixed constants: `GOV_DZ_RELEASE_HOLD_MS` 600, `GOV_DZ_ENGAGE_MAX_FRAC` 0.75,
`GOV_DZ_RELEASE_MAX_FRAC` 0.75 (of vMin). The existing `static_assert(GOV_DEFAULTS_VEHICLE ==
VEHICLE_TYPE_CODE)` (`include/Constants.h:1356-1357`) checks only the vehicle tag of the governor
default block, not the values; the `GOV_DZ_*` defaults sit in the same tagged block, so the tag
covers them in the same way. Value checks are added in D12.

### D12. The pilot's field tuning becomes the compiled buggy defaults
**Decision (owner).** On `aztec`:

| Constant (`include/Constants.h`) | Line | Old | New | Range (validator, inclusive) | Position |
|---|---|---|---|---|---|
| `GOV_KP_DEFAULT` | 1069 | 1.0 | **7.0** % per m/s | 0.2–10 | inside |
| `GOV_KI_DEFAULT` | 1072 | 0.35 | **2.0** %/s per m/s | 0–5 | inside |
| `GOV_ACC_DEFAULT_MS2` | 1075 | 1.0 | **3.0** m/s² | 0.3–3.0 | on the maximum |
| `GOV_DEC_DEFAULT_MS2` | 1078 | 2.5 | **0.5** m/s² | 0.5–5.0 | on the minimum |
| `GOV_LAUNCH_DEFAULT_PCT` | 1081 | 4.0 | **40.0** % | 1–40 | on the maximum |

- **Valid on the range ends.** `govInRange()` is `v >= lo && v <= hi` (`include/SpeedGovernorLaw.h:189-191`),
  and the default and the bound are the same float literal, so 3.0 / 0.5 / 40.0 compare equal and
  pass. `govOrDefault()` returns the default without validating it, so nothing checks a default
  today; a set of `static_assert(GOV_x_MIN <= GOV_x_DEFAULT && GOV_x_DEFAULT <= GOV_x_MAX)` next to
  the range mirrors (`src/VehicleController.cpp:6-10`) makes a future out-of-range default a build
  error (spec "Default outside its range does not build").
- **`GOV_DEFAULTS_VEHICLE` stays 2**; the tag `static_assert` (`include/Constants.h:1356`) needs no
  change. The quad bike's defaults (`master`, `old-board`: 3.0 / 1.0 / 1.0 / 2.5 / 10) are
  untouched; the comment block above the constants (`:1059-1066`) is rewritten: it justifies
  1.0 / 0.35 / 4 % by a gain margin on the assumed "sharp" plant, which the new values do not have
  on that model (below).
- **Why.** These are the only values validated on the Aztec: 0 → 20 km/h in ≈ 2.5 s, holds
  19–22 km/h at a 20 km/h limit, gear L. The old defaults are unusable on this vehicle: with a 4 %
  standstill cap the model never breaks away, and with the direct zone a 4 % take-over limit would
  close the throttle toward 4 % + P at every hand-over (D6).
- **Caveat.** Kp 7.0, acceleration 3.0 and 40 % were tuned partly to compensate for the slow
  governed launch that the direct zone removes (D1). Kp 7.0 turns one speed quantum (0.69 m/s)
  into ≈ 4.8 % of throttle, so each quantum step of the reading moves the throttle by about that
  much. Three of the five values sit at a slider limit, so the operator has no room in that
  direction. They are adopted now because nothing better is validated; re-tuning after the direct
  zone is field-tested is a follow-up (proposal, Out of scope).
- **Existing boards** keep their NVS-stored values (spec "Stored values survive a change of
  defaults"). The defaults matter for a new board, an erased `"speed"` namespace, or a key the
  operator never saved.
- **Test model contradiction.** `test/test_speed_governor/test_main.cpp` mirrors the defaults as
  literals (`kBuggy`, `:19`) and runs closed-loop checks on a buggy plant model (`BUGGY_DESIGN` /
  `BUGGY_SHARP`, `:338-339`) whose comments put the ultimate gain at Ku ≈ 3–6 % per m/s
  (`include/Constants.h:1062-1064`). Kp 7.0 is above that, and `test_cl_old_defaults_hunt`
  (`:527-531`) asserts that Kp 10 / Ki 5 hunts on the same model. The field result contradicts
  the model (or the model ignores the reading's quantisation and the servo resolution). The tests
  that rely on the buggy defaults are therefore not simply re-numbered: the archived design set is
  kept as `kBuggyDesign` for the model-based design checks, a new `kBuggy` holds the new defaults
  for the default-specific checks, and the closed-loop checks with the new set are re-baselined or
  marked model-only (tasks 4.10). Re-fitting the plant to field data is a follow-up.
- Alternatives considered:
  - **Keep the old defaults, document the field values:** a new board would come up with a
    governor that does not move off and closes the throttle at every hand-over. Rejected.
  - **Middle values (e.g. Kp 3.5, start 20 %):** not validated on any vehicle. Rejected.

### D13. Quad bike port: zone on by default, after the `aztec` field validation
**Decision (owner):** port the change to the quad bike (`master`, then `old-board`) with the zone
**enabled by default**. Order: implement on `aztec`, field-validate there (tasks 6), then port
(tasks 7) and field-check on the quad (tasks 8). Reason for the order: the law and its tests are
shared, and the not yet measured hand-over and overshoot behaviour (D6, D9) is cheapest to settle on one
vehicle first.

**Quad numbers (from `master`):** `SPEED_SAMPLE_INTERVAL_MS` 200 (`include/Constants.h:795`),
70 pulses/rev and 1990 mm (`:825-826`) → q = 0.142 m/s; `GOV_KP_DEFAULT` 3.0 (`:907`),
`GOV_KI_DEFAULT` 1.0 (`:910`), `GOV_ACC_DEFAULT_MS2` 1.0 (`:913`), `GOV_DEC_DEFAULT_MS2` 2.5
(`:916`), `GOV_LAUNCH_DEFAULT_PCT` 10.0 (`:919`), `GOV_MIN_SETPOINT_MS` 1.4 (`:924`),
`GOV_DEFAULTS_VEHICLE` 1 (`:905`), `VEHICLE_TYPE_CODE` 1 (`:1169`), `SPEED_LIMIT_SLEW_DEFAULT_PCT_S`
80 (`:870`). `master` has **no `GEAR_SPEED_CEILING_*`**: the quad's only limit is the autopilot's
`SPEED_MAX` (up to 30 m/s), so `L` = `SPEED_MAX` and no gear question arises.

**Proposed quad defaults (to confirm on the vehicle):** engage 1.8 m/s, release 1.0 m/s, ceiling
100 % — the same as the buggy. Nothing in the code argues against it: the quad's quantum resolves
them well (12.7 and 7.0 quanta per window), both sit well below vMin 1.4 m/s at the usual limits,
and the launch delay the zone removes is a law effect (D1) present on the quad as well. Same
numbers on both vehicles also keep the shared web help free of per-vehicle values. Effective
thresholds with q = 0.142 m/s (D4 formulas):

| Limit | vMin | engageEff | releaseEff | Note |
|---|---|---|---|---|
| 30 km/h (8.33) | 1.40 | 1.80 | 1.00 | defaults unchanged |
| 20 km/h (5.56) | 1.40 | 1.80 | 1.00 | defaults unchanged |
| 10 km/h (2.78) | 1.39 | 1.80 | 1.00 | unchanged (0.75 L = 2.08, 0.75 vMin = 1.04) |
| 7 km/h (1.94) | 0.97 | 1.46 | 0.73 | clamped by L and vMin |
| 5 km/h (1.39) | 0.69 | 1.04 | 0.52 | clamped |
| 3 km/h (0.83) | 0.42 | 0.63 | 0.31 | speed release still available (engageEff − q = 0.48) |

Hysteresis is 0.8 m/s ≈ 5.6 quanta at 10–30 km/h; the release hold is less critical on the quad
(release 1.0 is ≈ 2.8 quanta below vMin) but stays the same constant.

**Knock-on: the quad's take-over throttle limit.** The quad keeps `gov_launch` 10 %, Kp 3.0,
Ki 1.0, acc 1.0, dec 2.5. With the zone on, every direct → governor hand-over at a direct throttle
above 10 % primes the integrator at 10 % and closes the output toward 10 % + P at `thr_slew`.
Example: pilot at 30 % at 6.5 km/h, 20 km/h limit; the 30 % stick's target is
1.4 + 25/95 × (5.56 − 1.4) ≈ 2.49 m/s, the setpoint starts at the measured 1.8 and ramps at
1.0 m/s², so the error is small at first and P ≈ 3.0 × (0–0.7) ≈ 0–2 %. The output falls from 30 %
to ≈ 10–12 % in ≈ 0.25 s at 80 %/s (a felt sag), then the integrator rebuilds at ≈ 1 %/s per m/s.
At 20 % the drop is ≈ 10 points; at ≤ 10 % none. Today (zone off) the quad does not see this except
on the first launch after boot, because its launch is governed from rest under the 10 % cap.
**Decision (owner): the quad default stays 10 %.** The sag is a known, accepted behaviour: a
higher value would remove it but let more inherited throttle carry the speed past a low limit (D9).
If the pilot finds the sag too strong he raises the take-over limit with its slider; the quad
field check (tasks 8.3) confirms that 10 % is acceptable and notes the value the pilot settles on.
Units with a stored `gov_launch` keep their own value. The operator-facing rename
("Take-over throttle limit" / "Максимальний газ при переході") applies on the quad too: the page
and the help text are shared, and the help names no default.

**Port effort (state of the branches at proposal time).**
- `master` (1.6.6) is fully merged into `aztec` (`git rev-list aztec..master` is empty), so the port
  is a re-application (cherry-pick / manual) of this change's commits onto `master`, never a merge
  of `aztec` into `master`.
- Identical on `aztec`, `master` and `old-board`: `include/SpeedGovernorLaw.h`,
  `test/test_speed_governor/test_main.cpp` (with `kBuggy` / `kQuad`), `src/ThrottleController.cpp`
  → the law, its tests and the re-baselining (tasks 1, 4) carry over unchanged.
- The glue `commandThrottlePct()` + `govSetMode()` differs from `master` only in the limit source
  (`aztec`: `speedLimitNow()` = min(SPEED_MAX, gear ceiling); `master` / `old-board`:
  `getSpeedLimitMs()`) and the limiter-log call; `master` and `old-board` are identical there.
- The governor exists in the same form on both quad branches (settings load, `GOV_SETTER`, the
  "start limit" log, the web card with `lbl_gov_launch` / `gov_launch_help`, telemetry keys, the
  GCS recovery text at `src/main.cpp:448` / `src/MavlinkInterface.cpp:1204` on `master`), but every
  touched file has diverged by line numbers and surrounding hardware code
  (`git diff --stat aztec master` over the touched files: 13 files, +1012 / −2959;
  `aztec old-board`: 14 files, +1192 / −5324). Expect conflicts in `include/Constants.h` (the quad
  governor block is at `:886-937`, the D12 buggy values must not land there), `data/index.html`,
  `include/Changelog.h`, `WEB_PORTAL_SETUP.md`, `MAVLINK_SETUP.md`, telemetry plumbing.
- `old-board` is 20 commits behind `master` (1.5.36) and is normally updated by merging `master`;
  the port reaches it the same way, after `master`.
- Telemetry: `master` / `old-board` use `StaticJsonDocument<9216>` with ≈ 0.8 KB headroom per the
  capacity comment; +5 keys (≈ 0.1 KB) fit, re-checked at port time.
- Quad-specific edits: `GOV_DZ_ENG_DEFAULT_MS` 1.8 etc. in the quad block (tag
  `GOV_DEFAULTS_VEHICLE` 1 unchanged), the compile-time range checks, `Changelog.h` / docs with the
  quad's defaults; no D12 change on the quad.

- Alternatives considered:
  - **Port with the zone off on the quad** (the earlier assumption): no behaviour change on quad
    units, but the owner wants the direct launch there too. Rejected by the owner.
  - **Port first, validate on both at once:** doubles the field work while D6 / D9 are not yet measured in the field.
    Rejected.
  - **Derive the quad defaults from its quantum** (e.g. 2.5 q / 1.5 q): 1.3 / 0.8 km/h, too small to
    remove the launch delay (D3). Rejected.

## Risks / Trade-offs
- **Overshoot above a low limit at the hand-over** (D9) → `gov_dz_max`, `gov_launch`; field check
  6.4; possible follow-up (limiter kept for a short time after engaging, or launch feed-forward).
- **The pilot owns low speed again.** Nothing holds the vehicle at a set crawl speed; a full stick
  from rest is full throttle up to `engageEff`, unless `gov_dz_max` is lowered. This is the owner's
  stated preference ("with no limit low-speed control is good").
- **Throttle moves to the stick value when the governor releases with the stick held** (D7). Bounded
  by `thr_slew` and `gov_dz_max`.
- **Low limits (< 7 km/h)**: thresholds compress toward one quantum (D4 table) → documented;
  creep mode and period measurement are follow-ups.
- **Stuck/blocked wheel after engaging**: up to ≈ 0.6 s of ACTIVE at a low reading with the start
  cap → bounded by `gov_launch`, then direct.
- **Telemetry budget** shared with the pending `reduce-web-heap-usage` → re-check whichever lands
  second.
- **New buggy defaults are partly launch compensation** (D12): with the zone on, Kp 7.0 / acc 3.0
  may be harsher than needed above the engage speed (≈ 4.8 % throttle per speed quantum) →
  field checks 6.3 / 6.7; re-tuning is a follow-up; existing boards are not affected (stored
  values win).
- **Native closed-loop tests disagree with the field** at Kp 7.0 (D12) → split the default set
  from the design set; re-fit the plant model later.
- **Quad: sag at every take-over above 10 %** (D13) → accepted by the owner (default stays 10 %);
  the pilot can raise the take-over limit per unit with its slider; field check 8.3.
- **Quad: the 10 % governed launch disappears** with the zone on (the standstill cap no longer acts
  at launch): a full stick from rest is full throttle up to 6.5 km/h → owner decision (zone on),
  `gov_dz_max` is the operator's cap; field check 8.1 / 8.4.
- **Quad defaults are analysis, not tuning** (D13) → field check 8, adjust the quad defaults before
  the port is released if the check says so.
- **Port drift** (D13): `old-board` lags `master` (1.5.36 vs 1.6.6), and the change's `aztec` line
  references do not apply on `master` → port by re-applying the commits, re-derive the line numbers,
  run the native tests and `pio run` on each branch.

## Migration Plan
1. Flash firmware 1.6.8 + LittleFS on the buggy. The absent `gov_dz_*` keys read as the defaults
   (zone on at 1.8 / 1.0 m/s, ceiling 100 %). The operator's stored `gov_*` tuning is kept, and
   the stored `gov_launch` shows under its new name "Максимальний газ при переході". A key never
   saved reads as the new buggy default (D12).
2. Rollback without reflash: set "Регулятор вмикається від" to 0. The governor is then exactly
   today's.
3. Full rollback: flash 1.6.7. The extra keys are ignored.
4. Quad bike, after the `aztec` field validation (D13): flash the ported firmware + LittleFS on
   `master` units (then `old-board`). Absent `gov_dz_*` keys read as the quad defaults (zone on,
   1.8 / 1.0 m/s, 100 %); the stored quad tuning is kept; `gov_launch` shows as "Максимальний
   газ при переході" (quad default stays 10 %). Rollback without reflash: engage 0. Full rollback: the previous quad
   firmware.

## Open Questions
None remain.

Decided by the owner: the low-speed direct-zone approach (D2); default thresholds 1.8 / 1.0 m/s
kept (D3); default direct-zone ceiling 100 % (D5); the zone applies in every gear with a limit, L,
H and R (D2); port to the quad with the zone on by default, after the `aztec` field validation,
with the same speed defaults proposed and confirmed on the vehicle (D13); `gov_launch` kept as the
take-over cap and renamed (D6); buggy defaults = field tuning, take-over limit 40 % (D12); quad
take-over limit default stays 10 %, the hand-over sag above it accepted (D13); Ukrainian label
"Максимальний газ при переході (%)", the owner's own wording (D6).
