## ADDED Requirements
### Requirement: Brake Current Display and Stroke Recording
From stage 1 (firmware 1.6.10) the web portal SHALL show the brake motor current, let the operator
record a brake stroke and download it, and run a bench test stroke. The display and the controls
SHALL be in the Tests section next to the manual brake slider, because they are bench actions, not
persisted settings. The Calibration brake card SHALL show the current read-only. The commands
SHALL be routed through `WebPortal::WebCommand` → `VehicleController::processWebCommand`.

#### Scenario: Current line
- **WHEN** telemetry reports `brake_is_ok` true
- **THEN** the Tests brake area and the Calibration brake card SHALL show "Струм гальма: N мВ
  (≈ X.X А)" / "Brake current: N mV (≈ X.X A)" from `brake_is_mv`, with the peak from
  `brake_is_pk`
- **AND** the amps SHALL be computed with the nominal 476 mV/A and marked "≈"
- **AND** with `brake_is_ok` false the line SHALL read "датчик струму недоступний" / "current
  sensor unavailable"

#### Scenario: Record and download
- **WHEN** the operator presses "Записати хід (8 с)" / "Record stroke (8 s)"
- **THEN** `brake_rec_arm` SHALL be sent and the button SHALL show the recorder state from
  `brake_rec` (armed / recording / ready)
- **AND** when `brake_rec` is 3 the link "Завантажити CSV" / "Download CSV" SHALL be enabled and
  SHALL fetch `GET /api/brake/trace`

#### Scenario: Trace endpoint
- **WHEN** `GET /api/brake/trace` is requested and a trace is ready
- **THEN** the response SHALL be a chunked `text/csv` attachment named `<ssid>-brake-trace.csv`
- **AND** it SHALL start with `#` header lines (firmware version, uptime, `travel_ms`, the brake
  PWM settings in use, `BRAKE_IS_MV_PER_A`), followed by the columns
  `t_ms,drive,ch,mv,in5,sat` (stage 2 adds `state`)
- **AND** it SHALL NOT block the control loop
- **AND** with no trace ready it SHALL answer 409 `{"error":"no trace"}`
- **AND** if a new recording is armed during the download, the response SHALL end early

#### Scenario: Test stroke controls
- **WHEN** web control is active and the operator chooses a direction (Натиснути / Відпустити —
  Apply / Release), a duty (slider 10–100 %, step 5, labelled "% ШІМ" / "% duty") and a time
  (slider 0.1–4 s) and presses "Тест" / "Test"
- **THEN** one `brake_test` command carrying the signed duty and the time in ms SHALL be sent
- **AND** the reply ("Brake test N % for M ms", "Brake test aborted" or a refusal) SHALL be shown
  under the controls
- **AND** the button SHALL be disabled while web control is not active

#### Scenario: Translations
- **WHEN** the page is shown in either language
- **THEN** every new label, state, message and help text SHALL exist in the English and the
  Ukrainian dictionary
- **AND** the help SHALL say that the reading is node millivolts and the amps an estimate

## MODIFIED Requirements
### Requirement: Brake Tuning Card
The web portal SHALL provide a card "🛑 Гальмо" / "🛑 Brake" in the Calibration section, placed
right after the "Throttle Calibration" card. It SHALL:
- set the brake full travel time and the brake PWM range: lightest brake and full brake, both in
  % duty;
- show the raw In5 sensor state (diagnostic), the motor current, the brake state, the zero-point
  kind, the fallback reason and the learned contact time.

The commands SHALL be routed through `WebPortal::WebCommand` →
`VehicleController::processWebCommand`, SHALL be accepted regardless of the active input source,
and SHALL persist before applying.

#### Scenario: Set the travel time
- **WHEN** the operator drags the travel time slider (range input 1000–3000 ms, step 50, default
  1500) and releases it
- **THEN** the value label next to the slider SHALL show "N мс" / "N ms" live while dragging, and
  no command SHALL be sent before the release
- **AND** on release (`change`) one `set_brake_travel_ms` command carrying the slider value SHALL be
  sent
- **AND** the firmware SHALL round it to a whole ms, validate 1000–3000, persist, apply, and
  respond "Brake travel time set to N ms"
- **AND** an out-of-range value SHALL be answered "Brake travel time out of range (1000-3000 ms)"

#### Scenario: Set the PWM range
- **WHEN** the operator releases the slider "ШІМ найлегшого гальмування, %" / "Lightest brake
  PWM, %" or "ШІМ повного гальмування, %" / "Full brake PWM, %" (range 5–100, step 5, defaults 30
  and 60, value label "N %")
- **THEN** one `set_brake_pwm_min` or `set_brake_pwm_max` command carrying the value SHALL be sent
  on `change`, nothing while dragging
- **AND** the firmware SHALL round it, validate it (min 5–100 and not above max; max min–100),
  persist, apply, and respond "Brake PWM min set to N %" / "Brake PWM max set to N %"
- **AND** an invalid value SHALL be answered "Brake PWM min out of range (5-100 %, not above max)"
  / "Brake PWM max out of range (min-100 %)"
- **AND** the page SHALL refuse min above max locally, with a translated message

#### Scenario: Set the hold drive
- **WHEN** an old cached page sends `set_brake_hold_pwm`
- **THEN** the firmware SHALL respond "Brake hold setting removed - use brake PWM min / max" and
  change nothing

#### Scenario: Save failure
- **WHEN** the NVS write fails on any of the commands
- **THEN** the firmware SHALL respond "Failed to save the brake setting" and keep the value in use
  unchanged

#### Scenario: Card fills from telemetry and validates locally
- **WHEN** telemetry arrives and a slider is not being dragged
- **THEN** the sliders and their value labels SHALL show `brake_travel_ms`, `brake_pwm_min` and
  `brake_pwm_max`
- **AND** out-of-range values and a lightest-brake PWM above the full-brake PWM SHALL be refused
  locally before sending, with a translated message
- **AND** replies starting with "Brake travel", "Brake PWM", "Brake hold setting removed" or
  "Failed to save the brake" SHALL be shown in the card's status line

#### Scenario: Endstop status line
- **WHEN** telemetry reports `brake_released`
- **THEN** up to firmware 1.6.10 the card SHALL show "Кінцевик: відпущено" / "Endstop: released"
  when true and "Кінцевик: ні" / "Endstop: no" when false
- **AND** from firmware 1.6.11 the line SHALL stay, as a diagnostic, labelled "Датчик In5 (не
  використовується): так / ні" / "In5 sensor (not used): yes / no"

#### Scenario: State, fallback and contact lines
- **WHEN** telemetry reports `brake_state`, `brake_fb` and `brake_contact_ms`
- **THEN** the card SHALL show the translated state
- **AND** a non-empty `brake_fb` SHALL be shown in the warning colour as "Резервний режим за
  часом: <reason>" / "Time-based fallback: <reason>"
- **AND** the zero point SHALL be shown from `brake_zero` as "Нуль: за струмом" / "Zero: by
  current", "Нуль: за часом" / "Zero: by time" or "Нуль: невідомо" / "Zero: unknown"
- **AND** the learned contact SHALL be shown as "Контакт: N мс від нуля" / "Contact: N ms
  from zero", or "не визначено — перше гальмування з повною затримкою" / "not learned —
  the first brake has the full delay" for 0
- **AND** the states `probe` and `pretakeup` SHALL be shown as "Перевірка точки контакту" /
  "Probing the contact point" and "Підведення (без контакту)" / "Pre-take-up (no contact)"

#### Scenario: Help and translations
- **WHEN** the operator opens the card help (ⓘ)
- **THEN** it SHALL explain:
  - the cycle: the zero point is found by the retract current, when the actuator's own limit
    switch cuts the motor (the In5 sensor is not used); the contact point is learned by a brief
    touch after power-on (vehicle stationary) and on brake applications; on throttle release the rod moves by time to just short of
    the pads (standby) without touching them; the brake finds the pads by current and then
    follows the stick; on release it returns to standby; it retreats after 5 s at neutral or
    when the throttle returns; with no learned point the first brake has the full delay;
  - that both PWM sliders are % duty after pad contact (lightest brake at the first stick
    movement, default 30 %; full brake at full stick, default 60 %), and that very low values
    may not move the rod at all;
  - that the travel time drives the time-based fallback and the time limits;
  - that a fallback is journaled
- **AND** every new label, hint, message and help text SHALL be present in both the English and
  the Ukrainian dictionary
