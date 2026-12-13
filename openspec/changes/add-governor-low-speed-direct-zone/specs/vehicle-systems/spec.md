## MODIFIED Requirements
### Requirement: Speed Governor
The system SHALL provide an opt-in speed governor. While the governor switch is ON, an effective
speed limit `L` > 0 exists (the same limit the maximum-speed limiter enforces: the usable
`SPEED_MAX`, and on the buggy the lower of it and the fixed gear ceiling), the speed reading is
valid, no bypass condition holds and the low-speed direct zone does not apply (see "Speed Governor
Low-Speed Direct Zone"), the governor SHALL be ACTIVE: the throttle input — the RC throttle
(channel 2 above centre) or the standing web throttle demand — SHALL be a speed setpoint, and the
throttle SHALL be computed by a closed loop on the measured wheel speed. The law SHALL live in a
pure header (`include/SpeedGovernorLaw.h`) without Arduino dependencies. The governor SHALL apply
regardless of the autopilot's flight mode. It SHALL NOT command the brake: its lowest output SHALL
be the calibrated idle (0 %).

#### Scenario: Stick maps to a speed up to the limit
- **WHEN** the governor is ACTIVE with limit `L` and the throttle input is `s` %
- **THEN** for `s` ≤ `GOV_STICK_DEADBAND_PCT` (5 %) the target speed SHALL be 0
- **AND** above it the target SHALL be `vMin + (s − 5)/(100 − 5) × (L − vMin)`, with
  `vMin = min(GOV_MIN_SETPOINT_MS (1.4 m/s), 0.5 × L)`
- **AND** at `s` = 100 % the target SHALL equal `L`, so no speed above the limit can be commanded

#### Scenario: Setpoint is ramped
- **WHEN** the target speed changes
- **THEN** the setpoint used by the loop SHALL move toward it by at most the configured
  acceleration (m/s²) per second upward and the configured deceleration per second downward
- **AND** a lowered limit SHALL lower the target and the setpoint SHALL follow at the deceleration

#### Scenario: PI on the speed error with anti-windup
- **WHEN** the governor is ACTIVE with setpoint `vr` and measured speed `v`
- **THEN** the output SHALL be `clamp(Kp × (vr − v) + I, 0, uMax)`, where `I` integrates
  `Ki × (vr − v)` over time and is clamped to 0–`uMax`
- **AND** `v` SHALL be the speed reading as reported by the speed sensor, without additional
  filtering and without an error dead-band
- **AND** `I` SHALL NOT integrate further in the direction of a saturated output (output at `uMax`
  with a positive error, or at 0 with a negative error)
- **AND** the output SHALL move toward that value by at most the throttle rate `thr_slew` per second
- **AND** the elapsed time used SHALL be capped at one second

#### Scenario: Default gains at a 10 km/h limit
- **WHEN** the governor runs with the build's default settings (see "Speed Governor Settings") but
  with the low-speed direct zone switched off (engage speed 0), limit 10 km/h, stick at 100 %,
  integrator 0, and the speed is 0 with the setpoint already ramped to 10 km/h (2.78 m/s)
- **THEN** the proportional part SHALL ask for `Kp` × 2.78: about 19.5 % on the buggy (`aztec`,
  Kp 7.0) and about 8.3 % on the quad bike (`master`, `old-board`, Kp 3.0)
- **AND** the output SHALL be bounded by the build's default take-over throttle limit (40 % on the
  buggy, 10 % on the quad bike) until the wheels turn, so the first output SHALL be about 19.5 % on
  the buggy (the proportional part, below the limit) and 10 % on the quad bike (the limit)

#### Scenario: Start throttle limit while the wheels do not turn
- **WHEN** the governor is ACTIVE and the measured speed is below `GOV_STANDSTILL_MS`
- **THEN** `uMax` SHALL be the configured take-over throttle limit instead of 100 %
- **AND** the integrator SHALL therefore not wind up beyond the take-over throttle limit while the
  vehicle stands (engine off, clutch not engaged, stuck)
- **AND** with the low-speed direct zone switched on this state SHALL only occur transiently (a
  vehicle that stops after the governor engaged), until the direct zone takes over again

#### Scenario: Stick released means stop
- **WHEN** the throttle input is at or below the 5 % dead-band
- **THEN** the throttle SHALL go to idle at once, without the output rate limit
- **AND** the setpoint and the integrator SHALL be reset to 0
- **AND** once the speed reading is below the effective engage speed the governor SHALL leave
  ACTIVE for the low-speed direct zone (see "Speed Governor Low-Speed Direct Zone")

#### Scenario: Downhill, the governor cannot hold the speed
- **WHEN** the output is at idle and the speed stays above the setpoint
- **THEN** the governor SHALL leave the throttle at idle and SHALL NOT act on the brake
- **AND** the web-only saturation indicator (see "Speed Governor Telemetry") SHALL report it

#### Scenario: Autopilot mode is not consulted
- **WHEN** the autopilot reports any flight mode
- **THEN** the governor's behaviour SHALL be the same as in MANUAL

### Requirement: Speed Governor Settings
The governor SHALL be configured by persisted per-vehicle settings in NVS namespace `"speed"`
(owned by `VehicleController`, shared with the speed sensor and the limiter, never cleared):

| Setting | Key | Type | Range | Default, buggy (`aztec`) | Default, quad bike (`master`, `old-board`) |
|---|---|---|---|---|---|
| switch | `gov_en` | bool | — | off | off |
| proportional gain | `gov_kp` | float, % per m/s | 0.2–10 | 7.0 | 3.0 |
| integral gain | `gov_ki` | float, %/s per m/s | 0–5 | 2.0 | 1.0 |
| setpoint acceleration | `gov_acc` | float, m/s² | 0.3–3.0 | 3.0 | 1.0 |
| setpoint deceleration | `gov_dec` | float, m/s² | 0.5–5.0 | 0.5 | 2.5 |
| take-over throttle limit (named "start throttle limit" before this change) | `gov_launch` | float, % | 1–40 | 40 | 10 |
| direct-zone engage speed | `gov_dz_eng` | float, m/s | 0 (zone off) or 0.5–4.0 | 1.8 | 1.8 |
| direct-zone release speed | `gov_dz_rel` | float, m/s | 0–3.0 | 1.0 | 1.0 |
| direct-zone throttle ceiling | `gov_dz_max` | float, % | 5–100 | 100 | 100 |

The ranges SHALL be the same on every build and SHALL be inclusive at both ends; the defaults SHALL
be those of the vehicle the build is for (the column matching the build's vehicle type: 2 = buggy on
`aztec`, 1 = quad bike on `master` and `old-board`), every compiled default SHALL lie inside its
range (checked at compile time), and a build whose compiled governor defaults are tagged for another
vehicle type SHALL fail to compile. The take-over throttle limit SHALL keep the NVS key
`gov_launch` (and, see the web specifications, the telemetry key `gov_launch` and the command
`set_gov_launch`), so a value stored before it was renamed stays in use without migration. The
same values SHALL apply at every effective limit (no
scheduling by the limit; the direct-zone thresholds are clamped at use time as specified in "Speed
Governor Low-Speed Direct Zone", without rewriting the stored value). They SHALL be loaded at
start-up; an absent key SHALL read as the build's default; a stored NaN or out-of-range value SHALL
be logged and ignored (default used, not rewritten). A default SHALL apply only while the key is
absent or invalid: a valid stored value SHALL never be replaced by a default, including after a
firmware update that changes the defaults. A new value SHALL be validated, persisted first and
applied only after the write succeeded, and SHALL take effect on the next governor evaluation.

#### Scenario: Default on a unit without stored values
- **WHEN** the system starts and no `gov_*` key has been written
- **THEN** the governor switch SHALL be off and the throttle path SHALL be exactly as before this
  change
- **AND** when the switch is turned on the governor SHALL use, on the buggy, Kp 7.0, Ki 2.0,
  acceleration 3.0 m/s², deceleration 0.5 m/s² and a take-over throttle limit of 40 %, and on the
  quad bike Kp 3.0, Ki 1.0, acceleration 1.0 m/s², deceleration 2.5 m/s² and a take-over throttle
  limit of 10 %
- **AND** on both vehicles the low-speed direct zone SHALL be on with engage 1.8 m/s, release
  1.0 m/s and a direct-zone throttle ceiling of 100 %

#### Scenario: Buggy defaults on the range ends are valid
- **WHEN** the buggy build starts without stored `gov_*` values
- **THEN** the acceleration default 3.0 m/s² (range maximum), the deceleration default 0.5 m/s²
  (range minimum) and the take-over throttle limit default 40 % (range maximum) SHALL be in use
- **AND** the same values sent by the operator SHALL be accepted by the setters

#### Scenario: Defaults belong to the build's vehicle
- **WHEN** the firmware is built for the buggy (vehicle type 2) while the compiled governor
  defaults are tagged as the quad bike's (vehicle type 1), or the other way round
- **THEN** the build SHALL fail with a message naming the governor defaults

#### Scenario: Default outside its range does not build
- **WHEN** a compiled governor default lies outside its range
- **THEN** the build SHALL fail with a message naming that setting

#### Scenario: Stored values survive a change of defaults
- **WHEN** valid `gov_*` values are stored and a firmware with different compiled defaults is
  flashed
- **THEN** the stored values SHALL stay in use and SHALL NOT be rewritten
- **AND** in particular a buggy that stored its own tuning (or the earlier defaults Kp 1.0, Ki 0.35,
  acceleration 1.0, deceleration 2.5, limit 4 %) SHALL keep it after the firmware with the new
  buggy defaults is flashed; the new defaults SHALL apply only to absent or invalid keys (a new
  board, or an erased `"speed"` namespace)

#### Scenario: Start throttle limit down to low single digits
- **WHEN** the operator sets the take-over throttle limit to 1 % or 40 %
- **THEN** the value SHALL be accepted
- **AND** 0.5 % or 41 % SHALL be rejected

#### Scenario: Stored take-over throttle limit survives the rename
- **WHEN** a value was stored under `gov_launch` by a firmware that called the setting "start
  throttle limit", and the firmware with the new name is flashed
- **THEN** that value SHALL be in use as the take-over throttle limit, without migration

#### Scenario: Direct-zone setting ranges
- **WHEN** the operator sets the engage speed to 0, 0.5 or 4.0 m/s, the release speed to 0 or
  3.0 m/s, or the direct-zone throttle ceiling to 5 or 100 %
- **THEN** the value SHALL be accepted
- **AND** an engage speed of 0.3 or 4.1 m/s, a release speed of −0.1 or 3.1 m/s and a ceiling of
  4 or 101 % SHALL be rejected
- **AND** a release speed at or above the stored engage speed SHALL be accepted, its effect being
  limited by the use-time clamp

#### Scenario: Stored settings are restored
- **WHEN** the system starts with valid stored values
- **THEN** those values SHALL be in use, per vehicle

#### Scenario: Invalid stored value
- **WHEN** a stored `gov_*` value is NaN or outside its range
- **THEN** it SHALL be ignored and logged, the default SHALL be used, and the key SHALL NOT be
  rewritten

#### Scenario: Setting rejected
- **WHEN** a new value is outside its range or the NVS write fails
- **THEN** the value in use SHALL stay unchanged

### Requirement: Speed Governor Hand-Over and Speed-Sensor Fail-Open
Whenever the governor is not ACTIVE the throttle SHALL follow the path that existed before this
change (direct throttle, with the maximum-speed limiter where a limit exists); in the low-speed
direct zone that path SHALL additionally apply the direct-zone throttle ceiling and the brake hold
specified in "Low-Speed Direct Zone Throttle Ceiling". A change between the two SHALL NOT produce a
throttle step, except a closing to idle commanded by the operator or a safety clip. An invalid
speed reading SHALL make the governor stop governing (fail-open): the throttle input SHALL become a
direct throttle again without any governor restriction.

#### Scenario: Switch off is today's behaviour
- **WHEN** the governor switch is off
- **THEN** the commanded throttle SHALL be identical to the firmware without the governor, including
  the maximum-speed limiter

#### Scenario: No effective limit means direct throttle
- **WHEN** the switch is on and the effective limit is zero
- **THEN** the throttle input SHALL pass through as today

#### Scenario: Speed signal lost while governing
- **WHEN** the governor is ACTIVE and the speed reading becomes invalid
- **THEN** the governor SHALL stop governing and the throttle SHALL move from the governor's last
  output toward the direct (today's) value by at most `thr_slew` per second, in either direction
- **AND** once it has reached that value the throttle input SHALL be a direct throttle, so a stick
  at 100 % SHALL mean full throttle
- **AND** a stick moved into the dead-band or a brake command during the blend SHALL close the
  throttle to idle at once

#### Scenario: No pulse since boot counts as invalid
- **WHEN** the system has not seen a speed pulse since boot
- **THEN** the speed reading SHALL count as invalid for the governor and the throttle SHALL be direct
  until the first pulse, with the same no-speed warnings as any invalid speed
- **AND** with the first pulse the mode SHALL become the low-speed direct zone when the reading is
  below the effective engage speed (the normal case: the first pulse reads at most one speed
  quantum), or ACTIVE otherwise, in either case without a throttle step
- **AND** with the direct zone switched off the governor SHALL engage bumplessly from the throttle
  then commanded, as before

#### Scenario: Engagement is bumpless
- **WHEN** the governor becomes ACTIVE — switch turned on, a limit appears, the speed becomes valid,
  a bypass ends, the speed reaches the effective engage speed in the low-speed direct zone, or the
  first evaluation after a gap longer than `GOV_MAX_GAP_MS`
- **THEN** the setpoint SHALL start at the measured speed, the output at the throttle percent `u0`
  last commanded to the throttle controller, and the integrator at `u0` but not above the take-over
  throttle limit
- **AND** the first governor output SHALL equal `u0`
- **AND** after the take-over the governor's output SHALL be limited only by 100 % (and by the
  take-over throttle limit while the wheels do not turn)

#### Scenario: Take-over from a high direct throttle
- **WHEN** the governor becomes ACTIVE while the last commanded throttle is above the take-over
  throttle limit (for example 100 % on the first launch after boot with the direct zone off, 60 %
  when a 10 km/h limit appears at 25 km/h, or 60 % at the end of the direct zone with a take-over
  throttle limit of 40 %)
- **THEN** the first output SHALL equal that throttle, the integrator SHALL start at the take-over
  throttle limit
- **AND** the output SHALL then move toward the governor's value by at most `thr_slew` per second

#### Scenario: Take-over from the direct zone below the take-over throttle limit
- **WHEN** the speed reaches the effective engage speed in the direct zone while the last commanded
  throttle is 20 % and the take-over throttle limit is 40 %
- **THEN** the first output and the integrator SHALL both be 20 %, the setpoint SHALL be the
  measured speed, and the throttle SHALL change afterwards only as the speed error demands

#### Scenario: Turning the switch off while driving
- **WHEN** the switch is turned off while the governor is ACTIVE
- **THEN** the throttle SHALL blend to today's value at `thr_slew` as in the speed-loss case

#### Scenario: Leaving the low-speed direct zone for an ungoverned mode
- **WHEN** the mode changes from the low-speed direct zone to switch off, no limit, no speed signal
  or the gear-change bypass (for example the switch is turned off while crawling with a 30 %
  direct-zone ceiling and the stick at 80 %)
- **THEN** the throttle SHALL NOT step up: it SHALL move from the throttle last commanded toward the
  new mode's value by at most `thr_slew` per second
- **AND** into the gear-change bypass the throttle SHALL never exceed that mode's clip, and a clip
  below the throttle last commanded SHALL apply at once
- **AND** a stick moved into the dead-band SHALL close the throttle to idle at once, and while a
  brake is commanded the throttle SHALL stay at idle, rising from idle at `thr_slew` once the brake
  ends (a standing web throttle SHALL NOT re-open against the brake)
- **AND** when the throttle last commanded already equals the new mode's value the behaviour SHALL
  be that mode's own, without a blend

## ADDED Requirements
### Requirement: Speed Governor Low-Speed Direct Zone
While the governor switch is ON, an effective limit `L` > 0 exists, the speed reading is valid and
no bypass condition holds, the governor SHALL select between two modes by the measured speed with
hysteresis: `LOWSPEED` (the low-speed direct zone: the throttle input is a direct throttle,
not a speed setpoint) and ACTIVE. The selection SHALL be a pure function in
`include/SpeedGovernorLaw.h` with its own state, covered by native tests. It SHALL use the
effective thresholds, computed on every evaluation from the settings `gov_dz_eng` / `gov_dz_rel`,
the limit `L`, `vMin = min(GOV_MIN_SETPOINT_MS, 0.5 × L)` and the speed quantum
`q = (wheel circumference / pulses per revolution) / SPEED_SAMPLE_INTERVAL_MS`:

- `engageEff = min(gov_dz_eng, GOV_DZ_ENGAGE_MAX_FRAC (0.75) × L)`
- `releaseEff = max(0, min(gov_dz_rel, GOV_DZ_RELEASE_MAX_FRAC (0.75) × vMin, engageEff − q))`

The clamp SHALL NOT rewrite a stored setting. The zone SHALL apply in every gear that has an
effective limit (on the buggy L, H and R; on the quad bike wherever `SPEED_MAX` gives a limit). With
`gov_dz_eng` = 0 the zone SHALL be off and the mode SHALL be ACTIVE wherever it was ACTIVE before
this change.

#### Scenario: Entry from another mode
- **WHEN** the mode changes from OFF, NOLIMIT, BYPASS or NOSPEED (or the governor re-primes after a
  gap) into the governed conditions above
- **THEN** the mode SHALL be `LOWSPEED` if the speed reading is below `engageEff`, and ACTIVE
  otherwise

#### Scenario: Direct zone to governor
- **WHEN** the mode is `LOWSPEED` and the speed reading reaches `engageEff` or more
- **THEN** the mode SHALL become ACTIVE on that evaluation, with the bumpless engagement of "Speed
  Governor Hand-Over and Speed-Sensor Fail-Open"

#### Scenario: Governor to direct zone on low speed
- **WHEN** the mode is ACTIVE and the speed reading stays below `releaseEff` continuously for
  `GOV_DZ_RELEASE_HOLD_MS` (600 ms)
- **THEN** the mode SHALL become `LOWSPEED` and the throttle SHALL blend from the governor's last
  output to the direct value at `thr_slew`, as when leaving ACTIVE for any other non-bypass mode

#### Scenario: Stick release or brake at low speed returns to direct
- **WHEN** the mode is ACTIVE, the throttle input is at or below the 5 % dead-band or a brake is
  commanded, and the speed reading is below `engageEff`
- **THEN** the mode SHALL become `LOWSPEED` at once
- **AND** the next stick movement above the dead-band SHALL be a direct throttle until the speed
  reaches `engageEff`

#### Scenario: Stick release above the engage speed
- **WHEN** the mode is ACTIVE, the throttle input drops into the dead-band and the speed reading is
  at or above `engageEff`
- **THEN** the mode SHALL stay ACTIVE and the governor SHALL stop as specified in "Speed Governor"
  (idle at once, setpoint and integrator reset) until the reading falls below `engageEff`

#### Scenario: No chatter on quantised buggy readings
- **WHEN** the buggy defaults are in use (engage 1.8 m/s, release 1.0 m/s, q = 0.69 m/s, limit
  20 km/h) and successive readings are 0, 0.69, 1.38, 0.69, 1.38, 1.38
- **THEN** the mode SHALL stay `LOWSPEED`
- **AND** when a reading of 2.07 follows, the mode SHALL become ACTIVE, and further readings of
  1.38, 0.69, 1.38, 1.38, 0.69, 1.38 SHALL keep it ACTIVE, because no three consecutive readings are
  below 1.0 m/s
- **AND** only three consecutive readings of 0.69 or less (600 ms) SHALL return it to `LOWSPEED`

#### Scenario: Thresholds placed between speed quanta
- **WHEN** three pulses are counted in a sample window of 200 to 230 ms (reading 2.07 to 1.80 m/s)
- **THEN** the default engage speed of 1.8 m/s SHALL be reached
- **AND** a window with two pulses (reading at most 1.38 m/s) SHALL NOT reach it

#### Scenario: Release stays below the governor's lowest setpoint
- **WHEN** the limit is 10 km/h (2.78 m/s, vMin 1.39 m/s) and the stored release speed is 3.0 m/s
- **THEN** `releaseEff` SHALL be at most 0.75 × 1.39 ≈ 1.04 m/s and at most `engageEff − q`
- **AND** the stored value SHALL remain 3.0 m/s

#### Scenario: Low limit clamps the engage speed
- **WHEN** the buggy defaults are in use and the limit is 5 km/h (1.39 m/s)
- **THEN** `engageEff` SHALL be 0.75 × 1.39 ≈ 1.04 m/s and `releaseEff` SHALL be
  min(1.0, 0.75 × 0.69, 1.04 − 0.69) ≈ 0.35 m/s
- **AND** at a limit of 10 km/h the effective values SHALL equal the stored 1.8 / 1.0 m/s

#### Scenario: Very low limit leaves only the stop-request release
- **WHEN** `engageEff − q` is 0 or less (for example limit 3 km/h with q = 0.69 m/s)
- **THEN** `releaseEff` SHALL be 0, no speed reading SHALL return ACTIVE to `LOWSPEED`, and only a
  stop request below `engageEff` (or leaving the governed conditions) SHALL do so

#### Scenario: Fine speed quantum on the quad bike
- **WHEN** the quad bike's defaults are in use (engage 1.8 m/s, release 1.0 m/s, q = 0.142 m/s)
- **THEN** at limits of 10, 20 and 30 km/h `engageEff` SHALL be 1.8 m/s and `releaseEff` 1.0 m/s
- **AND** at a limit of 3 km/h (0.83 m/s) `engageEff` SHALL be ≈ 0.63 m/s and `releaseEff` ≈ 0.31 m/s,
  so a speed release SHALL still exist

#### Scenario: Direct zone in reverse
- **WHEN** the buggy is in reverse gear R (gear ceiling 20 km/h), the governor switch is on and the
  speed reading is below `engageEff`
- **THEN** the mode SHALL be `LOWSPEED` exactly as in L or H

#### Scenario: Zone switched off
- **WHEN** `gov_dz_eng` is 0 (on either vehicle, for example as a rollback without reflashing)
- **THEN** the mode SHALL never be `LOWSPEED` and the governor SHALL behave exactly as before this
  change, including the take-over throttle limit as the throttle cap at standstill

#### Scenario: Limiter stays active in the zone
- **WHEN** the mode is `LOWSPEED`
- **THEN** the maximum-speed ceiling limiter SHALL be evaluated on the direct throttle as in every
  other non-ACTIVE governor state, with its own fail-open, and its "Limiting" indication SHALL be
  shown as usual

#### Scenario: Gear change, neutral, calibration, fail-safe and park-brake hold
- **WHEN** a bypass condition, fail-safe or the parking-brake drive-away throttle hold occurs while
  the mode is `LOWSPEED`
- **THEN** it SHALL be handled exactly as in the other non-ACTIVE modes (bypass and reset, idle,
  hold), and the zone selection SHALL start again from the entry rule when the condition ends

### Requirement: Low-Speed Direct Zone Throttle Ceiling
In the low-speed direct zone (`LOWSPEED`) the commanded throttle SHALL be the maximum-speed limiter
applied to `min(throttle input, gov_dz_max)`, and the same capped value SHALL be the target of a
hand-over blend that ends in the zone. A brake command (the web brake target of 5 % or more that
already stops the governor in ACTIVE) SHALL hold the throttle at idle in the zone while it lasts;
when the brake ends the throttle input SHALL apply again directly. The ceiling and the brake hold
SHALL NOT apply in OFF, NOLIMIT, BYPASS, NOSPEED or ACTIVE. The parking-brake drive-away latch SHALL
keep reading the uncapped throttle input.

#### Scenario: Default ceiling passes the stick through
- **WHEN** the mode is `LOWSPEED`, the ceiling is 100 % and the stick is at 35 %
- **THEN** the throttle SHALL be the limiter applied to 35 %, with no governor delay (only the
  configured opening rate limit at the servo)

#### Scenario: Lowered ceiling caps an accidental full stick
- **WHEN** the mode is `LOWSPEED`, the ceiling is 30 % and the stick is at 100 %
- **THEN** the throttle SHALL be the limiter applied to 30 %
- **AND** when the speed then reaches `engageEff` the governor SHALL take over from that throttle

#### Scenario: Brake in the zone
- **WHEN** the mode is `LOWSPEED`, a web throttle of 20 % is standing and a web brake of 10 % is
  commanded
- **THEN** the throttle SHALL be at idle while the brake target stays at 5 % or more
- **AND** when the brake is released the throttle SHALL return to the direct 20 % (subject to the
  opening rate limit)

#### Scenario: Drive-away not blocked by a low ceiling
- **WHEN** the ceiling is 5 % and the parking brake is applied in gear with the ignition on
- **THEN** a stick above the drive-away threshold SHALL still release the parking brake, and the
  throttle SHALL stay held at idle until the release point, as before
