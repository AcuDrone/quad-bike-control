## MODIFIED Requirements
### Requirement: Speed Governor
The system SHALL provide a speed governor with a persisted switch (default on, see "Speed Governor
Settings"; a stored switch state is kept). While the governor switch is ON, an effective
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
| switch | `gov_en` | bool | — | on | off |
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
- **THEN** on the buggy the governor switch SHALL be on, so the governor governs as soon as an
  effective limit exists and the speed reading is valid (until then the throttle is direct, see
  "Speed Governor Hand-Over and Speed-Sensor Fail-Open"; below the effective engage speed the
  low-speed direct zone applies)
- **AND** on the quad bike the governor switch SHALL be off and the throttle path SHALL be exactly as
  without the governor
- **AND** with the switch on the governor SHALL use, on the buggy, Kp 7.0, Ki 2.0,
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

#### Scenario: Stored switch state survives the buggy's new switch default
- **WHEN** a buggy on which `gov_en` was stored as off (or on) is flashed with the firmware whose
  switch default is on
- **THEN** the stored state SHALL stay in use and `gov_en` SHALL NOT be rewritten
- **AND** a buggy on which `gov_en` was never written SHALL start with the governor on
- **AND** the buggy's other governor defaults (Kp 7.0, Ki 2.0, acceleration 3.0 m/s², deceleration
  0.5 m/s², take-over throttle limit 40 %, direct zone 1.8 / 1.0 m/s / 100 %) SHALL be unchanged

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

