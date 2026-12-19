## ADDED Requirements
### Requirement: Brake Motor Current Sense
The system SHALL sample the brake actuator's BTS7960 current-sense signal through the CD4051 mux
(see gpio-expander "Current-Sense Mux Expander") on `PIN_ADC_IS_MUX` (GPIO3, ADC1, `ADC_11db`):
- every `BRAKE_IS_SAMPLE_MS` (10 ms);
- each sample the average of `BRAKE_IS_ADC_AVG` (4) calibrated conversions, in millivolts at the
  ADC node.

The primary quantity SHALL be node millivolts. An amps figure SHALL be only a labelled estimate
from the nominal `BRAKE_IS_MV_PER_A` (476, i.e. a 10 kΩ IS resistor on the IBT-2 and kILIS
8500), because kILIS and the module's IS resistor are not known on the vehicle.

The sampling SHALL add no I2C traffic other than the channel switch on a drive-direction change.

The sense SHALL be **valid** exactly when the mux expander is configured and verified. A reading
of about zero SHALL NOT make the sense invalid: on the retract channel it is the normal reading
once the actuator's internal limit switch has opened.

#### Scenario: Sampling while the actuator is driven
- **WHEN** the brake actuator is driven in either direction and the sense is valid
- **THEN** a sample SHALL be taken every 10 ms from the channel matching the direction
- **AND** a sample at or above `BRAKE_IS_SAT_MV` (3000) SHALL be flagged saturated, not rejected

#### Scenario: Duty-normalised current
- **WHEN** a consumer needs a current comparable across drive duties
- **THEN** it SHALL use mV × 255 / |drive|, because the IS output conducts only while the
  half-bridge's high side is on and the filtered node reads about duty × motor current

#### Scenario: Sense unavailable
- **WHEN** the mux expander is faulted
- **THEN** the sense SHALL report invalid and publish no sample values
- **AND** the brake actuator SHALL continue to be driven by the brake logic

#### Scenario: Zero current is a valid reading
- **WHEN** the sense is valid and the retract channel reads about zero while a retraction is
  driven
- **THEN** the sense SHALL stay valid; whether the zero means "at the internal limit" or "dead
  signal" SHALL be decided only by the zero-detection rules of "Brake Zero Point by Retract
  Current"

#### Scenario: Stage 1 does not change the brake except the retract time limit
- **WHEN** firmware 1.6.10 (stage 1) runs
- **THEN** `updateBrakeControl()` SHALL behave as before this change except the retract time limit
  (see "Brake Retract Time Limit"); the current is measured, displayed and recorded only

### Requirement: Brake Stroke Recorder and Bench Test Stroke
The system SHALL record brake strokes into a static RAM buffer (not heap) of
`BRAKE_TRACE_SAMPLES` (800) samples at `BRAKE_IS_SAMPLE_MS` (10 ms), 8 s in total. Each sample
SHALL hold:
- the time from the start of the recording;
- the drive;
- the mux channel;
- node mV;
- the raw In5 sensor state (diagnostic only);
- a saturation flag;
- from stage 2, the brake state.

The system SHALL also provide a bench test stroke that drives the actuator at a given duty and
time and records it.

#### Scenario: Arm and record
- **WHEN** the operator arms the recorder (accepted from any input source)
- **THEN** the recorder SHALL start on the first control-loop iteration with a non-zero brake
  drive, or at once if the drive is already non-zero
- **AND** it SHALL stop when the buffer is full or on a stop command, and the trace SHALL then be
  ready for download
- **AND** arming again SHALL discard the previous trace

#### Scenario: Test stroke
- **WHEN** `brake_test` is received with a duty of −100…100 % (positive = extend) and a time of
  `BRAKE_TEST_MS_MIN`–`BRAKE_TEST_MS_MAX` (100–4000 ms)
- **AND** the input source is WEB and no gear change is active
- **THEN** the recorder SHALL be armed, and the actuator SHALL be driven at that duty
  (`round(duty × 255 / 100)`) for that time, bypassing the brake control logic while it runs
- **AND** the reply SHALL be "Brake test N % for M ms"

#### Scenario: Test stroke refused or aborted
- **WHEN** `brake_test` arrives outside the WEB source, during a gear change, or with values out
  of range
- **THEN** it SHALL be refused with a reason and the actuator SHALL NOT move
- **AND** a running test SHALL be aborted by `set_brake`, an input-source change, fail-safe, or
  `brake_test` with duty 0, replying "Brake test aborted"

#### Scenario: After a test stroke
- **WHEN** a test stroke ends or is aborted
- **THEN** the brake position estimate SHALL be set to 100 %, so the next release retracts fully,
  as after boot, under the retract time bound

### Requirement: Brake Retract Time Limit
From stage 1 (firmware 1.6.10) every retraction of the brake actuator toward target 0 SHALL be
bounded in time, without relying on the In5 "released" sensor, which is broken on the quad. The
bound SHALL be `BRAKE_RETRACT_LIMIT_FACTOR` (2) × `travel_ms` from the start of the retraction.
The check SHALL be a pure, wrap-safe function in `include/BrakeLaw.h`, covered by
`test_brake_law`.

In stage 1 the bound SHALL be a normal, silent stop, because with a sensor that never asserts it
ends every release. From stage 2 the warning `retract_timeout` SHALL mean only "retract current
was seen but never collapsed" (see "Brake Zero Point by Retract Current").

#### Scenario: Sensor never asserts (stage 1)
- **WHEN** a retraction toward 0 has not seen In5 asserted within
  `BRAKE_RETRACT_LIMIT_FACTOR` × `travel_ms` of its start
- **THEN** the actuator SHALL stop and the position estimate SHALL be 0 %
- **AND** no warning SHALL be journaled; at most one `BRAKE I retract_bound ms=<n>` SHALL be
  journaled per boot, the first time a retraction ends this way
- **AND** nothing SHALL be driven until the next non-zero brake target

#### Scenario: Sensor asserts or is stuck asserted (stage 1)
- **WHEN** In5 reads asserted in a valid snapshot once the estimate has reached 0
- **THEN** the existing path SHALL apply unchanged: retract for `BRAKE_SENSOR_OVERRUN_TIME`
  (1000 ms), then stop
- **AND** the time bound SHALL still stop the retraction if it is reached first

#### Scenario: Retract bound from stage 2
- **WHEN** firmware 1.6.11 or later retracts toward the zero point (retreat, time-based fallback)
- **THEN** the same bound SHALL apply, and its outcome SHALL be classified by "Brake Zero Point by
  Retract Current"; In5 SHALL NOT end or extend the retraction

### Requirement: Brake Zero Point by Retract Current
From stage 2 (firmware 1.6.11) the brake's zero point (fully retracted) SHALL be found by the motor
current, not by the In5 sensor. A retreat drives the actuator at full retract drive (−255) on the
retract channel (X7 L_IS = mux CH1) until the actuator's internal limit switch opens. The
firmware SHALL see that as the retract current collapsing to about zero. The decision logic SHALL
live in `include/BrakeContactLaw.h`. The thresholds SHALL be compile-time constants set from the
stage-1 recordings:

| Constant | Placeholder |
|---|---|
| `BRAKE_RETRACT_BLANK_MS` | 100 ms |
| `BRAKE_RETRACT_SEEN_MV` | 150 mV |
| `BRAKE_RETRACT_SEEN_CONFIRM` | 3 samples |
| `BRAKE_RETRACT_REF_SAMPLES` | 10 samples |
| `BRAKE_RETRACT_COLLAPSE_PCT` | 30 % |
| `BRAKE_RETRACT_COLLAPSE_CONFIRM` | 3 samples |
| `BRAKE_RETRACT_EXPECT_MS` | 300 ms |

The brake SHALL track how the current zero was reached: `current` (confirmed by a collapse),
`time` (assumed: the bound was reached with no retract current seen), or `unknown` (at boot before
the first retreat ends, and after a retract timeout).

#### Scenario: Retract current seen
- **WHEN** a retreat runs and, after `BRAKE_RETRACT_BLANK_MS`, `BRAKE_RETRACT_SEEN_CONFIRM`
  consecutive samples read at or above `BRAKE_RETRACT_SEEN_MV`
- **THEN** retract current SHALL count as seen for this retreat
- **AND** the reference SHALL be the mean of the latest `BRAKE_RETRACT_REF_SAMPLES` samples at or
  above `BRAKE_RETRACT_SEEN_MV`

#### Scenario: Collapse confirms the zero
- **WHEN** retract current has been seen in this retreat
- **AND** `BRAKE_RETRACT_COLLAPSE_CONFIRM` consecutive samples read below
  `BRAKE_RETRACT_COLLAPSE_PCT` of the reference and below `BRAKE_RETRACT_SEEN_MV`
- **THEN** the zero SHALL be reached with kind `current`, the drive SHALL stop at once (both low
  sides on), and the estimate SHALL be set to 0 %

#### Scenario: Zero current from the start
- **WHEN** no retract current is seen before the bound of "Brake Retract Time Limit"
  (`BRAKE_RETRACT_LIMIT_FACTOR` × `travel_ms`) because the signal is dead or the rod was already
  at the internal limit
- **THEN** the drive SHALL stop at the bound, the estimate SHALL be 0 %, and the zero SHALL be of
  kind `time`
- **AND** if the position estimate at the retreat start was at least `BRAKE_RETRACT_EXPECT_MS` of
  full-drive travel, and this is not the boot retreat, the retract signal SHALL be treated as dead
  (fallback reason `no_retract`, see "Brake Time-Based Fallback")
- **AND** otherwise, at boot or from a short extend, it SHALL be silent

#### Scenario: Current seen but never collapses
- **WHEN** retract current was seen but no collapse is confirmed within the bound
- **THEN** the drive SHALL stop, the estimate SHALL be 0 %, the zero SHALL be of kind `unknown`
- **AND** `BRAKE W retract_timeout ms=<n>` SHALL be journaled and the learned contact time SHALL
  be invalidated (reason `retract_timeout`)

#### Scenario: Which zero allows what
- **WHEN** the brake decides whether to start a pre-take-up or to learn a contact time
- **THEN** a pre-take-up SHALL start only from a zero of kind `current`
- **AND** a contact time SHALL be learned only on a stroke that started from a zero of kind
  `current`, except the boot probe (see "Brake Contact Probe After Power-On")
- **AND** a brake command SHALL work from any zero kind (fresh-baseline search)

#### Scenario: In5 is not used
- **WHEN** the stage-2 brake logic runs
- **THEN** it SHALL NOT read In5; `isBrakeReleased()` SHALL be used for telemetry and the
  recorder only

### Requirement: Brake Contact Detection by Motor Current
From stage 2 (firmware 1.6.11) pad contact SHALL be detected by a rise of the duty-normalised
motor current above a baseline. A contact search SHALL run **only** where touching the pads is
intended: during a brake command and in the boot probe. It SHALL never run on throttle release,
and the timed pre-take-up SHALL NOT monitor the current for contact. Every search SHALL drive at
full drive (+255) until contact; there SHALL be no reduced-duty approach. There SHALL be no
free-travel setting.

The decision logic SHALL live in the pure header `include/BrakeContactLaw.h`, covered by the native
test suite `test_brake_contact_law`. The thresholds SHALL be compile-time constants set from the
stage-1 bench recordings:

| Constant | Placeholder |
|---|---|
| `BRAKE_IS_BLANK_MS` | 150 ms |
| `BRAKE_IS_BASE_MS` | 100 ms |
| `BRAKE_IS_MIN_BASE_MV` | 60 mV |
| `BRAKE_CONTACT_RATIO` | 1.4 |
| `BRAKE_CONTACT_MIN_RISE_MV` | 100 mV |
| `BRAKE_CONTACT_CONFIRM` | 3 samples |
| `BRAKE_IS_RESTART_BLANK_MS` | 40 ms |

#### Scenario: Baseline on a stroke from the zero point
- **WHEN** an extend stroke with search starts at the zero point (any zero kind)
- **THEN** samples during `BRAKE_IS_BLANK_MS` SHALL be ignored
- **AND** the baseline SHALL be the mean duty-normalised current over the following
  `BRAKE_IS_BASE_MS`, and SHALL be stored for later searches from standby

#### Scenario: Search from standby uses the stored baseline
- **WHEN** a brake command starts a search away from the zero point (from standby, or mid-stroke)
- **THEN** the baseline SHALL be the one stored from the latest pre-take-up or zero-point stroke
  since boot, and only `BRAKE_IS_RESTART_BLANK_MS` SHALL be ignored
- **AND** without a stored baseline the search SHALL proceed as a stroke from the zero point from
  where the rod stands

#### Scenario: Contact confirmed
- **WHEN** the duty-normalised current is at or above baseline × `BRAKE_CONTACT_RATIO` and at or
  above baseline + `BRAKE_CONTACT_MIN_RISE_MV`
- **AND** this holds for `BRAKE_CONTACT_CONFIRM` consecutive samples
- **THEN** contact SHALL be declared at the first of those samples

#### Scenario: Short rise is not contact
- **WHEN** the condition holds for fewer than `BRAKE_CONTACT_CONFIRM` consecutive samples
- **THEN** no contact SHALL be declared

#### Scenario: Implausible baseline
- **WHEN** the baseline is below `BRAKE_IS_MIN_BASE_MV` or saturated
- **THEN** the search SHALL end with reason `bad_base`

#### Scenario: Search limit
- **WHEN** a search reaches the end of the stroke by the time estimate (`travel_ms` at full drive
  from the zero point) without contact
- **THEN** it SHALL end with reason `no_rise`

#### Scenario: Early contact from standby
- **WHEN** a search from standby confirms contact on the first `BRAKE_CONTACT_CONFIRM` samples
  after the restart blanking
- **THEN** the contact SHALL be used to switch to the stick PWM
- **AND** the learned contact time SHALL be invalidated (reason `early`)

### Requirement: Learned Brake Contact Time
From stage 2 the brake SHALL keep a learned contact time `C`: the time at full drive from the start
of the extend at a zero point to pad contact. It therefore includes the actuator's variable coast
past its internal limit switch at the preceding retreat. It SHALL be held in RAM only, cleared at
boot, and SHALL be valid only within `BRAKE_CONTACT_MIN_MS` (500 ms = margin floor + blanking +
baseline)–`travel_ms`.

#### Scenario: Learning strokes
- **WHEN** contact is found on a stroke that started at a zero of kind `current` and whose whole
  path since then was an uninterrupted full-drive extend (a brake take-up from the zero point, a
  take-up continuing a pre-take-up, or the first brake take-up from a standby reached by a
  pre-take-up)
- **THEN** the measured time from the start of the extend SHALL become `C` if no `C` exists, or if
  it lies within ±`BRAKE_CONTACT_JUMP_PCT` (25 %) of `C`

#### Scenario: Strokes that do not update the learned time
- **WHEN** contact is found on a stroke that started at a zero of kind `time` or `unknown` (other
  than the boot probe), from a standby reached by a release, on a take-up started during a
  retreat, or as an early contact (confirmed on the first samples after the restart blanking)
- **THEN** the contact SHALL be used to switch to the stick PWM but SHALL NOT update `C`

#### Scenario: Invalidation
- **WHEN** a learning measurement lies outside ±25 % of `C`, any fallback is entered, a retract
  timeout occurs, or an early contact occurs
- **THEN** `C` SHALL be cleared (the outlying measurement is not adopted), and
  `BRAKE W contact_invalid reason=<jump|fallback|retract_timeout|early>` SHALL
  be journaled
- **AND** no pre-take-up SHALL run until a new `C` is learned

### Requirement: Brake Contact Probe After Power-On
From stage 2, once per boot, the brake SHALL learn `C` by a probe touch of the pads while the
vehicle is presumed stationary. The probe SHALL start right after the boot retreat has ended with
a zero of kind `current` or `time` (not after a retract timeout), and only when all of the
following hold:
- the reset reason is power-on (`ESP_RST_POWERON`);
- the current sense is valid;
- the speed sensor has counted no pulse since boot;
- the ignition relay state is OFF, and no valid CAN RPM ≥ `ENGINE_HOURS_MIN_RPM` (300) is seen;
- the brake and throttle commands are 0;
- less than `BRAKE_PROBE_WINDOW_MS` (30 s) has passed since boot.

This gate is the owner's decision (2026-12-18): there SHALL be no gear condition and no web
button. These signals do not prove standstill; they are the best available on `master` (design
D8, risk R7).

#### Scenario: Probe succeeds
- **WHEN** the gate holds
- **THEN** the actuator SHALL extend at full drive with the zero-point search, limited to
  `travel_ms`
- **AND** on contact the rod SHALL retreat to the zero point, so the vehicle is not left braked
- **AND** if the boot retreat ended with a zero of kind `current`, the measured time SHALL become
  `C` at once
- **AND** if it ended with a zero of kind `time` (the normal case for a quad parked released), the
  measured time SHALL become `C` only when the probe's own retreat ends with a zero of kind
  `current`, which proves the retract signal works and so that the boot retreat had started at
  the internal limit
- **AND** when `C` is adopted, `BRAKE I probe ms=<C> base_mv=<n>` SHALL be journaled

#### Scenario: Probe skipped
- **WHEN** any gate condition fails
- **THEN** no probe SHALL run, `BRAKE I probe_skip reason=<first failed condition>` SHALL be
  journaled, and there SHALL be no learned contact

#### Scenario: Probe fails or is aborted
- **WHEN** the probe search ends with `no_rise` or `bad_base`, the probe's retreat does not end
  with a zero of kind `current` after a boot zero of kind `time`, or the throttle command becomes
  non-zero, a speed pulse is counted, the sense faults, or the input source changes during the
  probe
- **THEN** the rod SHALL retreat to the zero point and `BRAKE W probe_fail
  reason=<no_rise|bad_base|no_zero|aborted>` SHALL be journaled
- **AND** no fallback SHALL be latched by the probe; there SHALL simply be no learned contact

#### Scenario: Brake command during the probe
- **WHEN** a brake command arrives during the probe
- **THEN** the probe SHALL continue as a normal brake take-up, and a contact found SHALL be learned
  under the same zero-kind rule as the probe

#### Scenario: Not after other resets
- **WHEN** the reset reason is brown-out, watchdog, panic or software
- **THEN** no probe SHALL run

### Requirement: Brake Pre-Take-Up and Standby
From stage 2, when the throttle command falls to zero, a learned contact time `C` exists and the
rod is at a zero of kind `current`, the brake actuator SHALL run **by time** from the zero point
to the standby point and stop there with the motor off. It SHALL never reach the pads on throttle
release.

The standby time SHALL be `S = C − margin`, where margin = max(`BRAKE_STANDBY_MARGIN_MS` 250 ms,
`BRAKE_STANDBY_MARGIN_PCT` 25 % × `C`), the owner-requested larger starting margin (numbers
chosen by the implementer); both are bench-tunable constants, and
`BRAKE_STANDBY_MARGIN_MS` SHALL be at least the spread of `C` measured on the stage-1 bench plus
60 ms.

The throttle command SHALL be the operator's command before the speed limiter and governor:
- `MavlinkInterface::getThrottle()` (0 inside `RC_THROTTLE_DEADBAND`) under MAVLink;
- the web throttle demand under WEB.

#### Scenario: Throttle released with a learned contact
- **WHEN** the rod is released at a zero of kind `current`, the throttle command falls from above
  0 to 0, the brake command is 0, and `C` is learned
- **THEN** the actuator SHALL extend at full drive for `S` ms and stop (standby), with no contact
  search and no contact monitoring
- **AND** during this run the baseline SHALL be measured and stored for the next search from
  standby

#### Scenario: No learned contact
- **WHEN** the throttle command falls to 0 and no `C` is learned, or the zero is of kind `time`
  or `unknown`
- **THEN** the rod SHALL stay at the zero point
- **AND** the next brake application SHALL run the full take-up with contact search, with the full
  free-travel delay

#### Scenario: Level is not an edge
- **WHEN** the throttle command is already 0 and the rod is at the zero point
- **THEN** no pre-take-up SHALL start until the next falling edge of the throttle command
- **AND** a falling edge during a retreat SHALL be served when the zero point is reached, if the
  throttle command is still 0

#### Scenario: Neutral timeout
- **WHEN** the rod is in standby and the throttle command has stayed 0 with no brake command for
  `BRAKE_STANDBY_TIMEOUT_MS` (5000 ms), counted from the later of entering standby and the end of
  the last brake
- **THEN** the rod SHALL retreat to the zero point

#### Scenario: Throttle returns
- **WHEN** the throttle command becomes non-zero while the brake command is 0, during the
  pre-take-up, standby or release
- **THEN** the rod SHALL retreat to the zero point

### Requirement: Proportional Brake Force by PWM
From stage 2, a brake command SHALL be turned into a continuous extend PWM, held for as long as
the command is non-zero. The motor SHALL stay energised because the hydraulics push the rod back.

The PWM SHALL be `pwm_min + (B − 5) / 95 × (pwm_max − pwm_min)` in % duty, for a brake command B
of 5–100 %, driven as `round(PWM × 255 / 100)`. `pwm_min` (default 30 %) and `pwm_max`
(default 60 %) (owner decisions 2026-12-19) SHALL set only the duty after pad contact; every move toward contact (pre-take-up,
contact search, boot probe, time-based moves to position) SHALL keep full drive.

#### Scenario: Brake from standby
- **WHEN** a brake command arrives with the rod in standby
- **THEN** the actuator SHALL extend at full drive (owner decision; no reduced-duty final
  approach) with the search from standby
- **AND** on contact it SHALL be driven at PWM(B)

#### Scenario: Full brake after contact is capped at the full-brake PWM
- **WHEN** a 100 % brake command is held with the default settings and the rod has reached the pads
- **THEN** the drive SHALL be 60 % duty (`round(60 × 255 / 100)` = 153), not full drive
- **AND** the take-up to the pads before contact SHALL have run at full drive (+255)

#### Scenario: Lightest brake after contact uses the lightest-brake PWM
- **WHEN** a 5 % brake command is held with the default settings and the rod has reached the pads
- **THEN** the drive SHALL be 30 % duty (`round(30 × 255 / 100)` = 77)
- **AND** a 50 % brake command SHALL give `30 + 45 / 95 × 30` ≈ 44 % duty

#### Scenario: Brake from the zero point
- **WHEN** a brake command arrives with the rod released at the zero point
- **THEN** the actuator SHALL extend at full drive with the zero-point search, reaching the pads at
  full drive as before this change
- **AND** on contact it SHALL switch to PWM(B)
- **AND** without a learned contact this application SHALL have the full free-travel delay

#### Scenario: Brake while the rod is between zero and contact (proposed by the implementer, design D11)
- **WHEN** a brake command arrives during a pre-take-up or a retreat
- **THEN** the actuator SHALL extend at full drive at once, searching for contact against the
  stored baseline after `BRAKE_IS_RESTART_BLANK_MS`
- **AND** without a stored baseline the zero-point search SHALL run from where the rod stands
- **AND** a take-up continuing a pre-take-up SHALL be a learning stroke; one started during a
  retreat SHALL NOT

#### Scenario: Force follows the stick
- **WHEN** the brake command changes while braking
- **THEN** the PWM SHALL follow it in both directions
- **AND** a change smaller than `BRAKE_STICK_DEADBAND_PCT` (2 %) from the value in use SHALL NOT
  change the PWM (owner-accepted, design D12), except a return to 0

#### Scenario: Heat cap
- **WHEN** the PWM has been above `BRAKE_HEAT_CAP_PCT` (50 %) continuously for
  `BRAKE_HEAT_AFTER_MS` (5000 ms)
- **THEN** the PWM SHALL be capped at `BRAKE_HEAT_CAP_PCT` until the brake command maps to that
  value or less, or returns to 0, after which the timer SHALL restart
- **AND** `BRAKE I heat_cap` SHALL be journaled
- **AND** both numbers SHALL be bench-tunable constants (50 % / 5 s accepted by the owner as the
  starting values)

#### Scenario: Web brake slider
- **WHEN** the brake is commanded from the web slider under the WEB input source
- **THEN** it SHALL follow the same logic as the RC brake

### Requirement: Brake Release and Retreat
From stage 2, releasing the stick SHALL return the rod to the standby point by a timed move
relative to the contact just found, and a retreat SHALL run the rod to the zero point of "Brake
Zero Point by Retract Current", bounded by "Brake Retract Time Limit".

#### Scenario: Stick back to neutral
- **WHEN** the brake command returns to 0 while braking
- **THEN** the PWM SHALL go to 0 for `BRAKE_RELAX_MS` (200 ms), letting the hydraulics push the rod
  back
- **AND** the actuator SHALL then retract at full drive for the margin of `C` and stop in standby,
  the time estimate being set to `S`
- **AND** without a learned `C` it SHALL retract for `BRAKE_RELEASE_BACKOFF_MS` (100 ms) and then
  retreat to the zero point
- **AND** a new brake command during this SHALL go straight back to PWM(B)

#### Scenario: Retreat to the zero point
- **WHEN** a retreat starts (throttle returned, neutral timeout, after the probe, at boot)
- **THEN** the actuator SHALL retract at full drive on the retract channel until the zero point is
  reached by a retract-current collapse or by the time bound, then stop with the estimate at 0 %
- **AND** there SHALL be no overrun after a collapse, because the internal limit switch has
  already cut the motor

#### Scenario: Start-up
- **WHEN** the system starts
- **THEN** the brake SHALL begin with a retreat to the zero point (the position is unknown, the
  zero kind `unknown`), followed by the contact probe if its gate holds

### Requirement: Brake Time-Based Fallback
From stage 2, the brake SHALL keep working when current sensing cannot show contact during a brake
command, or shows a dead retract signal. It SHALL fall back to the open-loop time-based behaviour
that existed before this change, journal a warning, and invalidate the learned contact time, so
there is no pre-take-up in the fallback.

#### Scenario: Sense fault
- **WHEN** the current sense is invalid (mux expander fault)
- **THEN** the brake SHALL use the time-based mode with fallback reason `is_fault`
- **AND** `BRAKE W fallback reason=is_fault` SHALL be journaled once per entry
- **AND** when the sense is valid again the next retreat SHALL use current zero detection and the
  next stroke from its zero SHALL use current contact detection, journaling `BRAKE I fallback_end`

#### Scenario: No rise or implausible baseline
- **WHEN** a brake-command search ends with `no_rise` or `bad_base`
- **THEN** `BRAKE W fallback reason=<r> base_mv=<n> ms=<search ms>` SHALL be journaled
- **AND** the time-based mode SHALL stay in force until reboot

#### Scenario: Dead retract signal
- **WHEN** a retreat other than the boot retreat, started with the estimate at least
  `BRAKE_RETRACT_EXPECT_MS` of travel from zero, sees no retract current before the bound
- **THEN** `BRAKE W fallback reason=no_retract ms=<bound>` SHALL be journaled
- **AND** the time-based mode SHALL stay in force until reboot

#### Scenario: Brake command with no detected contact
- **WHEN** a brake-command search reaches the end of the stroke without contact
- **THEN** the actuator SHALL have pressed at full drive for the whole stroke, the estimate SHALL
  read 100 %, and the brake SHALL continue in the time-based mode toward the commanded position

#### Scenario: Probe failures do not latch
- **WHEN** the boot probe ends without contact
- **THEN** no fallback SHALL be entered by it

#### Scenario: Time-based mode
- **WHEN** the time-based mode is in force (owner decision: the stick still doses; it is not
  always a full brake)
- **THEN** the brake command SHALL be followed as a target position by time at full drive, using
  `brakeRatePctPerMs(travel_ms)`
- **AND** at the target the actuator SHALL be driven at PWM(B) of "Proportional Brake Force by
  PWM"
- **AND** a release SHALL retract until the time bound of "Brake Retract Time Limit", silently,
  without In5 and without zero detection
- **AND** the heat cap SHALL apply as in normal mode

## MODIFIED Requirements
### Requirement: Brake Control System
The system SHALL control braking force through a linear actuator-driven brake mechanism. The
opto-isolated brake limit sensor (In5) SHALL still be read through the input expander rather than
from a dedicated GPIO, but on the quad it is broken from the factory and SHALL NOT be the release
reference:
- up to firmware 1.6.10 the time-based logic uses it when it asserts, and the retract time bound
  ends every retraction whatever it reads;
- from firmware 1.6.11 the release reference is the zero point found by the retract current
  (actuator internal limit switch opening), and In5 is reported only.

From firmware 1.6.11 the brake SHALL be a state machine:
- a zero point found by the retract current;
- a contact time learned by motor current (boot probe and brake applications);
- a timed pre-take-up on throttle release that stops short of the pads (standby);
- force by a PWM proportional to the brake command;
- relax to standby;
- retreat to the zero point;
- a time-based fallback.

These are specified in "Brake Zero Point by Retract Current", "Brake Contact Detection by Motor
Current", "Learned Brake Contact Time", "Brake Contact Probe After Power-On", "Brake Pre-Take-Up
and Standby", "Proportional Brake Force by PWM", "Brake Release and Retreat" and "Brake Time-Based
Fallback". From firmware 1.6.10 every retraction SHALL be bounded by "Brake Retract Time Limit".
An open-loop position estimate SHALL still be advanced by time while the actuator is driven, at a rate derived from the configured full travel time (see "Configurable
Brake Travel Time and PWM Range").

#### Scenario: Set brake position by percentage
- **WHEN** a brake command from 0 to 100 % is applied (RC channel 2 below centre, or the web
  slider under WEB)
- **THEN** commands below 5 % SHALL be treated as 0 (released)
- **AND** commands of 5–100 % SHALL be braking force, scaled from `pwm_min` to `pwm_max`
- **AND** 100 % SHALL map to maximum braking force, i.e. `pwm_max` (60 % duty by default) after pad
  contact

#### Scenario: Release brakes
- **WHEN** BrakeSystem.release() is called
- **THEN** brake actuator retracts to 0% position
- **AND** brakes are confirmed released

#### Scenario: Detect the released endstop via the input expander
- **WHEN** `VehicleController::isBrakeReleased()` is called
- **THEN** it SHALL read the brake limit sensor state (In5) from the `BoardInputs` snapshot
- **AND** it SHALL NOT perform a `digitalRead()` or issue its own I2C transaction
- **AND** the added latency (up to `BOARD_INPUT_POLL_MS`, 25 ms) SHALL be acceptable against the
  `BRAKE_SENSOR_OVERRUN_TIME` (1000 ms) overrun window
- **AND** from firmware 1.6.11 its result SHALL be used for telemetry and the stroke recorder
  only, not by the brake logic

#### Scenario: Emergency braking
- **WHEN** BrakeSystem.emergencyStop() is called
- **THEN** brakes are immediately applied to 100%
- **AND** throttle is forced to idle
- **AND** transmission remains in current gear
- **AND** emergency braking SHALL NOT depend on the input expander being healthy

#### Scenario: Brake hold on startup
- **WHEN** system powers on or resets
- **THEN** brakes are automatically applied to 30% (parking brake)
- **AND** brakes remain engaged until explicitly released by user command

#### Scenario: Position estimate follows the configured travel time
- **WHEN** the actuator is driven at full drive (±255) toward the target
- **THEN** the position estimate SHALL move toward the target by
  `brakeRatePctPerMs(travel_ms) × |speed| / 255 × dt` per control-loop iteration, `dt` capped at
  100 ms, and SHALL be clamped to 0–100 %
- **AND** with the default travel time of 1500 ms the estimate SHALL go from 0 to 100 % in 1.5 s

#### Scenario: Held position uses the configured hold drive
- **WHEN** the brake is held at a non-zero command (normal mode in APPLY, or the time-based
  fallback at its target position)
- **THEN** the actuator SHALL be driven in the apply direction with PWM(B) from `pwm_min`–`pwm_max`
  (see "Proportional Brake Force by PWM"), which replaces the former fixed hold drive `hold_pwm`
- **AND** the motor SHALL stay energised for as long as the brake is commanded, subject to the heat
  cap

#### Scenario: Endstop logic unchanged
- **WHEN** a retraction toward 0 runs
- **THEN** in firmware 1.6.10, if In5 asserts once the estimate is 0, the actuator SHALL keep
  retracting for `BRAKE_SENSOR_OVERRUN_TIME` and then stop, as before
- **AND** in firmware 1.6.10 a retraction on which In5 never asserts SHALL be ended silently by the
  retract time bound
- **AND** from firmware 1.6.11 the retraction SHALL end at the zero point found by the retract
  current or at the time bound, and In5 SHALL NOT end or extend it

#### Scenario: Fail-safe does not command the brake
- **WHEN** fail-safe is entered or left
- **THEN** the brake actuator SHALL be stopped once on entry and once on exit, exactly as before
  this change
- **AND** fail-safe SHALL NOT issue any brake command
- **AND** the brake logic SHALL keep acting on the last brake and throttle commands received
  before the fail-safe (braking continues with the heat cap; at neutral, standby when a contact
  time is learned and the 5 s retreat; while throttling, released)
- **AND** a fail-safe during the boot contact probe SHALL abort the probe (input-source change)

### Requirement: Degraded Operation on Board I/O Fault
The system SHALL define safe, observable degraded behavior when the opto-input expander or the
relay expander becomes unavailable, since the gear interlock and the ignition/starter path now
depend on I2C.

#### Scenario: Gear inputs unavailable
- **WHEN** the opto-input snapshot is invalid (stale beyond `BOARD_INPUT_STALE_MS`)
- **THEN** `TransmissionController::getPhysicalGear()` SHALL report `GEAR_UNKNOWN`
- **AND** the existing unknown-gear behavior SHALL apply: throttle capped at
  `TRANS_UNKNOWN_GEAR_THROTTLE_MAX` (5%) and gear-change confirmation blocked
- **AND** no additional interlock SHALL be introduced — the existing unknown-gear path is the
  intended degraded mode
- **AND** the fault SHALL be visible in telemetry

#### Scenario: Brake limit sensor unavailable
- **WHEN** the opto-input snapshot is invalid
- **THEN** `VehicleController::isBrakeReleased()` SHALL return `false` ("not confirmed released")
- **AND** brake retraction SHALL remain bounded by the retract time bound
  (`BRAKE_RETRACT_LIMIT_FACTOR` × `travel_ms` from the retraction start, from firmware 1.6.10),
  exactly as with a sensor that never asserts
- **AND** from firmware 1.6.11 the brake logic SHALL NOT depend on the snapshot at all
- **AND** the system SHALL NOT report the brake as released on the basis of a failed read

#### Scenario: Relay expander unavailable
- **WHEN** the relay expander failed to initialize or is faulted
- **THEN** ignition, starter, front light and wheel lock commands SHALL become logging no-ops
- **AND** the reported ignition state SHALL be `OFF`
- **AND** steering, throttle, brake, MAVLink and web telemetry SHALL continue to operate
- **AND** the fault SHALL be visible in telemetry

#### Scenario: Faults recover without a reboot
- **WHEN** a faulted expander begins responding again
- **THEN** the affected subsystem SHALL resume normal operation automatically
- **AND** the recovery SHALL be logged
- **AND** the telemetry fault flag SHALL clear

### Requirement: Configurable Brake Travel Time and PWM Range
The brake full travel time and the PWM range SHALL be persisted, operator-set, per-vehicle values
owned by `VehicleController`, stored in the NVS namespace `"brake"`:

| Key | Meaning | Unit | Range | Default |
|---|---|---|---|---|
| `travel_ms` | full travel time | whole ms | `BRAKE_TRAVEL_MS_MIN`–`BRAKE_TRAVEL_MS_MAX`, 1000–3000 | `BRAKE_FULL_TRAVEL_TIME`, 1500 |
| `pwm_min` | lightest brake (duty after pad contact) | % duty | 5–100, not above `pwm_max` | 30 |
| `pwm_max` | full brake (duty after pad contact) | % duty | `pwm_min`–100 | 60 |

The former `hold_pwm` key SHALL no longer be read; it is left in NVS. The rate and the range checks
SHALL be implemented by the pure header `include/BrakeLaw.h`, covered by the native test suite
`test_brake_law`.

#### Scenario: Rate from travel time
- **WHEN** `brakeRatePctPerMs(travelMs)` is called
- **THEN** it SHALL return `100 / travelMs` %/ms (0.0667 %/ms at 1500 ms, 0.1 at 1000 ms, 0.0333 at
  3000 ms)

#### Scenario: Defaults on a unit without stored values
- **WHEN** the system starts and the `"brake"` namespace or a key is missing
- **THEN** the travel time SHALL be 1500 ms, `pwm_min` 30 % and `pwm_max` 60 % (owner decisions
  2026-12-19)

#### Scenario: Stored values are restored
- **WHEN** the system starts and `travel_ms` / `pwm_min` / `pwm_max` hold values within their
  ranges
- **THEN** those values SHALL be used

#### Scenario: Invalid stored value is ignored
- **WHEN** the system starts and a stored value lies outside its range, or the stored `pwm_min`
  exceeds the stored `pwm_max`
- **THEN** that value (both PWM values in the second case) SHALL be ignored and logged, and the
  default SHALL be used
- **AND** the stored value SHALL NOT be rewritten

#### Scenario: Change applied immediately
- **WHEN** a valid new travel time is set
- **THEN** it SHALL be persisted first and, once the write succeeded, used for the estimate's rate
  from the next control-loop iteration, without resetting or rescaling the current estimate
- **AND** a valid new `pwm_min` / `pwm_max` SHALL be persisted first and used from the next
  control-loop iteration, including a brake being held
- **AND** if the NVS write fails, the value in use SHALL stay unchanged

#### Scenario: Out-of-range value refused
- **WHEN** a travel time outside 1000–3000 ms, a `pwm_min` outside 5–100 or above `pwm_max`, or a
  `pwm_max` below `pwm_min` or above 100 is requested
- **THEN** it SHALL be refused, and neither the stored nor the in-use value SHALL change

#### Scenario: Travel time uses beyond the fallback
- **WHEN** the travel time is in use
- **THEN** it SHALL set the contact search limit and the probe limit (the end of the stroke at
  full drive), the upper bound of the learned contact time, the retract time bound (2 ×) and the
  time-based fallback rate

## RENAMED Requirements
- FROM: `### Requirement: Configurable Brake Travel Time and Hold Drive`
- TO: `### Requirement: Configurable Brake Travel Time and PWM Range`
