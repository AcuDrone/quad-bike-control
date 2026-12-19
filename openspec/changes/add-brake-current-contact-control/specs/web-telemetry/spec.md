## ADDED Requirements
### Requirement: Brake Motor Current Telemetry
From stage 1 (firmware 1.6.10) the telemetry stream SHALL report the brake motor current sense and
the stroke recorder state, in four scalar keys. The stroke trace itself SHALL NOT be sent in
telemetry.

#### Scenario: Report the current
- **WHEN** a telemetry frame is produced and the current sense is valid
- **THEN** it SHALL include `brake_is_mv` (the latest sample, whole mV) and `brake_is_pk` (the
  highest sample since the previous frame, whole mV), and `brake_is_ok` true
- **AND** with the sense invalid `brake_is_mv` and `brake_is_pk` SHALL be −1 and `brake_is_ok`
  false

#### Scenario: Report the recorder
- **WHEN** a telemetry frame is produced
- **THEN** it SHALL include `brake_rec`: 0 idle, 1 armed, 2 recording, 3 ready

#### Scenario: Capacity
- **WHEN** the four keys are added
- **THEN** the worst-case document SHALL still fit `StaticJsonDocument<10240>` (≈ 9.07 KB
  estimated), and the capacity comment SHALL be updated

## MODIFIED Requirements
### Requirement: Brake Position and Tuning Telemetry
The telemetry stream SHALL report the brake position estimate, the brake tuning values in use, the
raw In5 sensor state (diagnostic), and (from stage 2, firmware 1.6.11) the brake state, the
fallback reason, the zero-point kind and the learned contact time, so the operator can tune the brake from the web portal.

#### Scenario: Report the position estimate
- **WHEN** a telemetry frame is produced
- **THEN** `brake_pct` SHALL be the firmware's current brake position estimate, 0–100, instead of
  a constant 0
- **AND** the panel's "Гальмо" / "Brake" tile SHALL show it as a whole percentage

#### Scenario: Report the tuning values
- **WHEN** a telemetry frame is produced
- **THEN** it SHALL include `brake_travel_ms` (whole ms), `brake_pwm_min` and `brake_pwm_max`
  (whole % duty), the values in use
- **AND** `brake_hold_pwm` SHALL no longer be sent

#### Scenario: Report the endstop
- **WHEN** a telemetry frame is produced
- **THEN** it SHALL include `brake_released`, true when the released endstop (In5) is asserted in a
  valid input-expander snapshot
- **AND** it SHALL be false when the endstop is not asserted or the snapshot is invalid
- **AND** it SHALL be a diagnostic only; on the quad In5 is broken, and from stage 2 the brake
  logic does not use it

#### Scenario: Report the brake state
- **WHEN** a telemetry frame is produced
- **THEN** it SHALL include `brake_state`, one of `released`, `probe`, `pretakeup`, `standby`,
  `takeup`, `apply`, `relax`, `retreat`, `timebased`
- **AND** `brake_fb`: `""` when current detection is in use, otherwise `is_fault`, `bad_base`,
  `no_rise` or `no_retract`
- **AND** `brake_zero`: how the present zero point was reached, `current`, `time` or `unknown`
- **AND** `brake_contact_ms`: the learned contact time from the start of the extend at the zero
  point in whole ms, 0 when not learned

#### Scenario: Telemetry document capacity
- **WHEN** the stage-2 keys are added and `brake_hold_pwm` is removed
- **THEN** the worst-case telemetry document SHALL still fit `StaticJsonDocument<10240>` with
  headroom (≈ 9.16 KB estimated), and the capacity comment SHALL be updated
