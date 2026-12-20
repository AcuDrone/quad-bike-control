## MODIFIED Requirements
### Requirement: Speed Governor
The system SHALL provide a speed governor with a persisted switch (default per vehicle, see "Speed
Governor Settings": off on the buggy, on on the quad bike). While the governor switch is ON, an effective
speed limit `L` > 0 exists (the same limit the maximum-speed limiter enforces: the usable
`SPEED_MAX`, and on the buggy the lower of it and the fixed gear ceiling), the speed reading is
valid and no bypass condition holds, the governor SHALL be ACTIVE: the throttle input — the RC
throttle (channel 2 above centre) or the standing web throttle demand — SHALL be a speed setpoint,
and the throttle SHALL be computed by a closed loop on the measured wheel speed. The law SHALL live
in a pure header (`include/SpeedGovernorLaw.h`) without Arduino dependencies. The governor SHALL
apply regardless of the autopilot's flight mode. It SHALL NOT command the brake: its lowest output
SHALL be the calibrated idle (0 %).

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
- **WHEN** the governor runs with the build's default settings (see "Speed Governor Settings"),
  limit 10 km/h, stick at 100 %, integrator 0, and the speed is 0 with the setpoint already ramped
  to 10 km/h (2.78 m/s)
- **THEN** the proportional part SHALL ask for `Kp` × 2.78: about 2.8 % on the buggy (`aztec`,
  Kp 1.0) and about 19.4 % on the quad bike (`master`, Kp 7.0)
- **AND** the output SHALL be bounded by the build's default start throttle limit (4 % on the
  buggy, 40 % on the quad bike) until the wheels turn

#### Scenario: Start throttle limit while the wheels do not turn
- **WHEN** the governor is ACTIVE and the measured speed is below `GOV_STANDSTILL_MS`
- **THEN** `uMax` SHALL be the configured start throttle limit instead of 100 %
- **AND** the integrator SHALL therefore not wind up beyond the start throttle limit while the
  vehicle stands (engine off, clutch not engaged, stuck)

#### Scenario: Stick released means stop
- **WHEN** the throttle input is at or below the 5 % dead-band
- **THEN** the throttle SHALL go to idle at once, without the output rate limit
- **AND** the setpoint and the integrator SHALL be reset to 0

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

| Setting | Key | Type | Range | Default, buggy (`aztec`) | Default, quad bike (`master`) |
|---|---|---|---|---|---|
| switch | `gov_en` | bool | — | off | on |
| proportional gain | `gov_kp` | float, % per m/s | 0.2–10 | 1.0 | 7.0 |
| integral gain | `gov_ki` | float, %/s per m/s | 0–5 | 0.35 | 2.0 |
| setpoint acceleration | `gov_acc` | float, m/s² | 0.3–3.0 | 1.0 | 3.0 |
| setpoint deceleration | `gov_dec` | float, m/s² | 0.5–5.0 | 2.5 | 0.5 |
| start throttle limit | `gov_launch` | float, % | 1–40 | 4 | 40 |

The ranges SHALL be the same on every build; the defaults SHALL be those of the vehicle the build
is for (the column matching the build's vehicle type: 2 = buggy on `aztec`, 1 = quad bike on
`master`; the quad bike's column holds the values the owner tuned in the field on the vehicle,
firmware 1.6.11), and a build whose compiled governor defaults are tagged for another
vehicle type SHALL fail to compile. The same values SHALL apply at every effective limit (no
scheduling by the limit). They SHALL be loaded at start-up; an absent key SHALL read as the
build's default; a stored NaN or out-of-range value SHALL be logged and ignored (default used, not
rewritten). A default SHALL apply only while the key is absent or invalid: a valid stored value
SHALL never be replaced by a default, including after a firmware update that changes the
defaults. A new value SHALL be
validated, persisted first and applied only after the write succeeded, and SHALL take effect on the
next governor evaluation.

#### Scenario: Default on a unit without stored values
- **WHEN** the system starts and no `gov_*` key has been written
- **THEN** on the buggy the governor switch SHALL be off and the throttle path SHALL be exactly as
  without the governor
- **AND** on the quad bike the governor switch SHALL be on, so the governor governs as soon as an
  effective limit exists and the speed reading is valid (until then the throttle is direct, see
  "Speed Governor Hand-Over and Speed-Sensor Fail-Open")
- **AND** with the switch on the governor SHALL use, on the buggy, Kp 1.0, Ki 0.35,
  acceleration 1.0 m/s², deceleration 2.5 m/s² and a start throttle limit of 4 %, and on the quad
  bike Kp 7.0, Ki 2.0, acceleration 3.0 m/s², deceleration 0.5 m/s² and a start throttle limit of
  40 %

#### Scenario: Defaults belong to the build's vehicle
- **WHEN** the firmware is built for the buggy (vehicle type 2) while the compiled governor
  defaults are tagged as the quad bike's (vehicle type 1), or the other way round
- **THEN** the build SHALL fail with a message naming the governor defaults

#### Scenario: Stored switch state survives the quad bike's new switch default
- **WHEN** a quad bike on which `gov_en` was stored as off (or on) is flashed with the firmware whose
  switch default is on
- **THEN** the stored state SHALL stay in use and `gov_en` SHALL NOT be rewritten
- **AND** a quad bike on which `gov_en` was never written SHALL start with the governor on

#### Scenario: Stored values survive a change of defaults
- **WHEN** valid `gov_*` values are stored and a firmware with different compiled defaults is
  flashed
- **THEN** the stored values SHALL stay in use and SHALL NOT be rewritten

#### Scenario: Start throttle limit down to low single digits
- **WHEN** the operator sets the start throttle limit to 1 %
- **THEN** the value SHALL be accepted
- **AND** 0.5 % or 41 % SHALL be rejected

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
