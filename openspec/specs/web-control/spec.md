# web-control Specification

## Purpose
TBD - created by archiving change add-web-portal. Update Purpose after archive.
## Requirements
### Requirement: Web-Based Manual Control
The system SHALL accept manual control commands from the web interface when the MAVLink
command stream is inactive.

#### Scenario: Receive brake control command from web
- **WHEN** set_brake command is received via WebSocket with value 0 to 100
- **AND** input source is WEB (MAVLink inactive)
- **THEN** brake value is validated (0 to 100 range, integer or float)
- **AND** BrakeController or BTS7960Controller is called with brake percentage
- **AND** success response is sent to web client
- **AND** brake position updates in real-time

#### Scenario: Reject brake control when MAVLink active
- **WHEN** set_brake command is received via WebSocket
- **AND** input source is MAVLINK (MAVLink command stream valid)
- **THEN** command is rejected
- **AND** error response is sent with reason "MAVLink control active"
- **AND** no brake actuator state change occurs

#### Scenario: Validate brake command value range
- **WHEN** set_brake command is received with value <0 or >100
- **THEN** command is rejected
- **AND** error response is sent with validation error message "Value must be 0-100"
- **AND** no brake actuator state change occurs

### Requirement: Input Source Priority Management
The system SHALL enforce input source priority to prevent control conflicts.

#### Scenario: Activate web control when MAVLink inactive
- **WHEN** the MAVLink command stream is lost or times out (>500ms)
- **AND** no recent `SERVO_OUTPUT_RAW` commands received
- **THEN** input source switches to WEB (if web control commands present) or FAILSAFE (if no commands)
- **AND** web control commands are accepted
- **AND** web interface enables manual control UI

#### Scenario: Deactivate web control when MAVLink reconnects
- **WHEN** the MAVLink command stream becomes valid after being inactive
- **THEN** input source switches to MAVLINK immediately
- **AND** web control commands are rejected
- **AND** web interface disables manual control UI (read-only telemetry only)
- **AND** MAVLink commands take control of vehicle

#### Scenario: Apply fail-safe when both sources inactive
- **WHEN** the MAVLink command stream is inactive (>500ms timeout)
- **AND** no web control commands received for >1 second
- **THEN** input source switches to FAILSAFE
- **AND** fail-safe commands are applied (brakes on, neutral, center steering, idle throttle)
- **AND** telemetry shows FAILSAFE input source

### Requirement: Web Control User Interface
The system SHALL provide web interface controls for manual operation.

#### Scenario: Display brake control slider
- **WHEN** web page loads
- **THEN** manual control section includes brake slider
- **AND** brake slider range is 0% to 100% (released to fully applied)
- **AND** slider default position is 0% (released)
- **AND** slider is styled consistently with steering/throttle sliders

#### Scenario: Enable brake control when web control active
- **WHEN** input source is WEB
- **THEN** brake slider is enabled
- **AND** brake slider position reflects telemetry feedback
- **AND** brake percentage value is displayed next to slider

#### Scenario: Disable brake control when MAVLink active
- **WHEN** input source is MAVLINK
- **THEN** brake slider is disabled (greyed out)
- **AND** brake slider shows current MAVLink-controlled position (read-only)
- **AND** slider cannot be moved by user

#### Scenario: Send brake command from web UI
- **WHEN** user moves brake slider
- **THEN** set_brake command is sent via WebSocket with slider value (0-100)
- **AND** commands are rate-limited (max 10 Hz, one per 100ms) to avoid flooding
- **AND** slider position shows visual feedback during command transmission

### Requirement: Web Control Safety
The system SHALL enforce safety constraints on web-based control commands.

#### Scenario: Apply rate limiting to brake commands
- **WHEN** web client moves brake slider rapidly
- **THEN** brake commands are sent at maximum 10 Hz (one command per 100ms)
- **AND** intermediate slider values are debounced
- **AND** final position is always sent after user stops sliding

#### Scenario: Reset brake on client disconnect
- **WHEN** WebSocket client disconnects
- **AND** brake was being controlled via web
- **THEN** brake is released to 0% (fail-safe)
- **AND** system switches to FAILSAFE input source
- **AND** fail-safe brake state is applied (fully released unless emergency)

### Requirement: Ignition Control via Web Interface
The system SHALL accept ignition control commands from the web interface to manage vehicle ignition states.

#### Scenario: Set ignition state via WebSocket
- **WHEN** set_ignition command is received via WebSocket with value OFF/ACC/IGNITION/START
- **THEN** ignition state value is validated (must be one of: OFF, ACC, IGNITION, START)
- **AND** VehicleController.setIgnitionState() is called with the requested state
- **AND** success response is sent to web client
- **AND** ignition state updates in real-time telemetry

#### Scenario: Reject invalid ignition state command
- **WHEN** set_ignition command is received with invalid state value
- **THEN** command is rejected
- **AND** error response is sent with validation error message "Invalid ignition state"
- **AND** no ignition state change occurs

#### Scenario: Display ignition control buttons in web UI
- **WHEN** web page loads
- **THEN** "Vehicle Ignition & Lighting" card is displayed
- **AND** card includes four ignition buttons: OFF, ACC, IGNITION, START
- **AND** active ignition state button is visually highlighted
- **AND** buttons are always enabled regardless of S-bus status (ignition control available in all modes)

#### Scenario: Highlight active ignition state
- **WHEN** telemetry updates ignition state
- **THEN** corresponding button is highlighted with active styling
- **AND** other ignition buttons show inactive styling
- **AND** START button returns to inactive after cranking completes

#### Scenario: Send ignition command on button click
- **WHEN** user clicks ignition button
- **THEN** set_ignition command is sent via WebSocket with button value (OFF/ACC/IGNITION/START)
- **AND** button shows visual feedback during command transmission

### Requirement: Front Light Control via Web Interface
The system SHALL accept front light control commands from the web interface.

#### Scenario: Set front light state via WebSocket
- **WHEN** set_light command is received via WebSocket with boolean value
- **THEN** light state is validated (boolean true/false)
- **AND** VehicleController.setFrontLight() is called with on/off state
- **AND** success response is sent to web client
- **AND** light state updates in real-time telemetry

#### Scenario: Reject invalid light command
- **WHEN** set_light command is received with non-boolean value
- **THEN** command is rejected
- **AND** error response is sent with validation error message "Invalid light state"
- **AND** no light state change occurs

#### Scenario: Display front light toggle in web UI
- **WHEN** web page loads
- **THEN** "Vehicle Ignition & Lighting" card includes front light toggle switch
- **AND** toggle switch reflects current light state from telemetry
- **AND** toggle is always enabled regardless of S-bus status

#### Scenario: Toggle light state on user interaction
- **WHEN** user clicks light toggle switch
- **THEN** set_light command is sent via WebSocket with new state (true/false)
- **AND** toggle shows visual feedback during command transmission

### Requirement: Ignition and Light Telemetry Broadcasting
The system SHALL broadcast current ignition state, front light status and lock status in telemetry
updates.

#### Scenario: Include ignition state in WebSocket telemetry
- **WHEN** telemetry update is broadcast via WebSocket
- **THEN** telemetry includes ignition_state field with current state (OFF/ACC/IGNITION/CRANKING)
- **AND** telemetry includes is_cranking boolean field (true during starter motor operation)

#### Scenario: Include light state in WebSocket telemetry
- **WHEN** telemetry update is broadcast via WebSocket
- **THEN** telemetry includes front_light_on boolean field with current light state
- **AND** light state reflects actual relay output

#### Scenario: Update ignition display in telemetry section
- **WHEN** web page receives telemetry update
- **THEN** ignition state indicator updates to show current state
- **AND** cranking indicator shows animated/highlighted state during START operation
- **AND** front light indicator updates to show ON/OFF state

#### Scenario: Report the front-wheel lock as not fitted
- **WHEN** telemetry update is broadcast via WebSocket
- **THEN** telemetry includes `wheel_lock_fitted` boolean field, `true` on the aztec buggy (the lock
  on Relay_4 + Relay_5 + Relay_6) and `false` only on a build with `RELAY_WHEEL_LOCK_FITTED = 0`
- **AND** `wheel_lock_on` SHALL report the commanded lock state (`true` while Relay_4..Relay_6 are
  energized); it SHALL be `false` whenever the lock is not fitted

#### Scenario: Wheel-lock control disabled when not fitted
- **WHEN** web page receives telemetry with `wheel_lock_fitted` equal to `false`
- **THEN** the lock button SHALL be disabled and its status SHALL read "not fitted" (localized)
- **AND** clicking it SHALL NOT send a `set_wheel_lock` command
- **AND** telemetry without the `wheel_lock_fitted` field SHALL be treated as fitted

#### Scenario: Lock control enabled on the aztec buggy
- **WHEN** web page receives telemetry with `wheel_lock_fitted` equal to `true`
- **THEN** the lock card ("Lock" / "Блокування") SHALL offer an enabled toggle whose status follows
  `wheel_lock_on` (LOCKED / UNLOCKED, localized)
- **AND** clicking it SHALL send `set_wheel_lock` with the inverted state
- **AND** a `set_wheel_lock` command SHALL be answered "Lock LOCKED" / "Lock UNLOCKED" on success

#### Scenario: Wheel-lock command rejected when not fitted
- **WHEN** a `set_wheel_lock` command is received via WebSocket and the lock is not fitted
- **THEN** an error response "Front-wheel lock not fitted on this vehicle" SHALL be sent
- **AND** no relay SHALL change state

### Requirement: Gear Position Default Configuration via Web Interface
The system SHALL allow the user to view and update the default transmission servo position
(0.0–100.0 %) for each gear through the web portal, without requiring a firmware recompile.

#### Scenario: Set a gear's default position via WebSocket
- **WHEN** a `set_gear_default` WebSocket command is received with a valid gear string (`"R"`, `"N"`, `"L"`, `"H"`) and a position value
- **THEN** the system SHALL call `setDefaultPosition()` on the transmission controller
- **AND** SHALL respond with success naming the gear and the stored position
- **AND** this command SHALL be accepted regardless of the active input source (same privilege level as calibration commands)

#### Scenario: Reject invalid gear or out-of-range position
- **WHEN** a `set_gear_default` command is received with an unrecognised gear string or a position outside 0.0–100.0 %
- **THEN** the system SHALL respond with `{"ok": false, "error": "<reason>"}` and leave NVS unchanged

#### Scenario: Display gear position defaults editor in web UI
- **WHEN** the Calibration section is shown
- **THEN** a "Gear position defaults" card SHALL show one "Положення серво" / "Servo position"
  slider (0–100 %, 0.1 % steps) that follows `hall_position` from telemetry while it is not being
  dragged
- **AND** four large buttons "Зберегти як R/N/H/L" / "Save as R/N/H/L" in a 2×2 grid (order R, N,
  H, L), each with the saved position from telemetry on a second line (`--` when unknown)
- **AND** a compact row of "▶ R", "▶ N", "▶ H", "▶ L" buttons
- **AND** the boost RPM target input with its Save button, and beside it the "Перегазовка при
  перемиканні" / "Gear-change RPM boost" on/off toggle
- **AND** there SHALL be no per-gear number inputs, no 📍 capture button and no per-row Move/Save
  buttons

#### Scenario: Start and finish positioning
- **WHEN** the engineer presses "Почати" / "Start"
- **THEN** the slider and the ▶ row SHALL become enabled and "Готово" / "Done" SHALL replace "Почати"
- **WHEN** the engineer presses "Готово"
- **THEN** the slider and the ▶ row SHALL be disabled again
- **AND** this active state SHALL exist only in the page; no WebSocket command SHALL be sent for
  Почати or Готово, and a reloaded page SHALL start locked
- **WHEN** the WebSocket disconnects while the card is active
- **THEN** the slider and the ▶ row SHALL be disabled and "Почати" shown again, and reconnecting
  SHALL NOT unlock them by itself

#### Scenario: Drag the slider to move the servo
- **WHEN** the slider is enabled and the engineer drags it
- **THEN** the existing `move_to_position` command SHALL be sent with the slider value
- **AND** commands SHALL be rate-limited to at most one per 100 ms, and the final value SHALL
  always be sent when the drag ends

#### Scenario: Save a default from the web UI
- **WHEN** the engineer presses "Зберегти як <gear>" (enabled whether or not "Почати" was pressed,
  because saving does not move the servo)
- **THEN** the web UI SHALL send a `set_gear_default` WebSocket command with that gear and the
  current slider value
- **AND** on the next telemetry the button's second line SHALL show the saved value

#### Scenario: Highlight the gear at the current position
- **WHEN** the current slider value is within ±0.3 % of a gear's saved position
- **THEN** that gear's "Зберегти як" button SHALL be highlighted with the active-gear style
- **AND** the other buttons SHALL not be highlighted

#### Scenario: Move to a saved position
- **WHEN** the card is active and the engineer presses "▶ <gear>"
- **THEN** `move_to_position` SHALL be sent with that gear's saved position

#### Scenario: Show live encoder count near gear controls
- **WHEN** the Manual Control card is displayed
- **THEN** the current transmission servo position in percent (from `hall_position` telemetry; formerly an encoder count) SHALL be visible adjacent to the gear buttons
- **AND** it SHALL update in real time

### Requirement: ECU Capability Probe Command via Web Interface
The system SHALL accept a `can_probe` command from the web interface to trigger a one-shot ECU
capability probe, and SHALL surface the probe's progress and outcome back to the web client.

#### Scenario: Trigger probe via WebSocket
- **WHEN** a `can_probe` command is received via WebSocket
- **AND** CAN data is valid and no gear change is active
- **THEN** the command SHALL be routed through `VehicleController::processWebCommand` to
  `CANController::startProbe()`
- **AND** the controller SHALL enter probe mode and begin the capability sweep
- **AND** the command SHALL be accepted regardless of the active input source (diagnostic
  privilege level, same as calibration commands)

#### Scenario: Reject or defer probe while busy or unavailable
- **WHEN** a `can_probe` command is received while a probe is already running, or while a gear
  change is active
- **THEN** the command SHALL be rejected/deferred without disrupting the in-progress probe or gear
  change
- **AND** the response SHALL indicate a busy/deferred status
- **WHEN** a `can_probe` command is received while CAN data is invalid (ECU disconnected)
- **THEN** the probe SHALL short-circuit with a "no ECU / disconnected" result and no bus traffic

#### Scenario: Deliver probe results to the web client
- **WHEN** the probe completes
- **THEN** the probe results (supported-PID bitmaps, per-PID supported/answered/raw/decoded, and
  the DTC summary) SHALL be delivered to connected web clients via the existing telemetry
  WebSocket broadcast while the results are fresh
- **AND** the results SHALL also be mirrored to the serial log via the CAN debug feature

#### Scenario: Display probe control and results in web UI
- **WHEN** the web page loads
- **THEN** a "Probe ECU" button SHALL be available to send the `can_probe` command
- **AND** the button SHALL show an in-progress state and reject further clicks while a probe is
  running
- **AND** a results panel SHALL display the returned bitmaps, per-PID results, and DTC summary
  when results are received

### Requirement: Steering Speed-Scaling Configuration via Web Interface
The web portal SHALL allow the operator to set the steering speed-scaling base without a reflash,
and to inject a test speed for bench verification, following the same command pattern as the
existing speed calibration setters. Both commands SHALL be routed through
`WebPortal::WebCommand` → `VehicleController::processWebCommand`.

#### Scenario: Set the scaling base from the portal
- **WHEN** the operator enters a base speed in metres per second and saves it
- **THEN** a `set_steer_sca_base` WebSocket command carrying that value SHALL be sent
- **AND** on success the system SHALL respond with an acknowledgement naming the stored value
- **AND** the command SHALL be accepted regardless of the active input source, at the same
  privilege level as the existing `speed_cal_ppr` and `speed_cal_circ` commands

#### Scenario: Zero clears the local base
- **WHEN** a `set_steer_sca_base` command carries zero
- **THEN** the stored base SHALL be cleared to "not set" and persisted as such
- **AND** the portal SHALL show that the base now comes from the autopilot's `MOT_SPD_SCA_BASE`,
  or that there is none

#### Scenario: Reject an out-of-range base from the portal
- **WHEN** a `set_steer_sca_base` command carries a value that is not-a-number, negative, or above
  `STEER_SCALE_BASE_MAX_MS`
- **THEN** the system SHALL respond with an error naming the accepted range
- **AND** the stored base SHALL be left unchanged

#### Scenario: Inject a bench test speed
- **WHEN** the operator enters a test speed and sends it
- **THEN** a `set_test_speed` WebSocket command carrying that value in metres per second SHALL be
  sent
- **AND** the system SHALL apply it to the steering speed-scaling calculation only
- **AND** the response SHALL state that the override is temporary and when it will expire
- **AND** the command SHALL be accepted regardless of the active input source

#### Scenario: Reject an out-of-range test speed
- **WHEN** a `set_test_speed` command carries a value that is not-a-number, negative, or above
  `STEER_SCALE_TEST_SPEED_MAX_MS`
- **THEN** the system SHALL respond with an error and no override SHALL be applied

#### Scenario: Show the scaling state in the portal
- **WHEN** the web portal renders a telemetry frame
- **THEN** it SHALL show the base currently in use, which source that base came from, and the
  scale being applied
- **AND** a live test-speed override SHALL be shown prominently, with its value and the fact that
  it expires by itself
- **AND** every label SHALL be present in both the English and the Ukrainian dictionary

### Requirement: Gear Code Calibration via Web Interface
The system SHALL let the operator assign the current live 3-bit gear code to a gear from the web
interface, so the code table can be matched to the actual gear selector on the bench.

The runtime table SHALL start from the `GEAR_CODE_*` defaults in `Constants.h` and SHALL be
persisted in the NVS namespace `"transmission"` under the keys `code_r`, `code_n`, `code_h` and
`code_l`. Commands SHALL go through the queued web-command path (`WebCommand` →
`VehicleController::processWebCommand()` → `TransmissionController`) and SHALL be refused while the
engine is running, like throttle calibration.

#### Scenario: Show the live bits
- **WHEN** telemetry arrives with `gear_code`
- **THEN** the web interface SHALL show bits A (port bit 0), B (port bit 1) and C (port bit 6) as
  individual indicators and the packed code as `0bABC` with its decoded gear
- **AND** the indicators SHALL show "no data" while `gear_code` is `-1`
- **AND** labels SHALL have i18n keys present in both the `en` and `uk` dictionaries

#### Scenario: Capture the current code for a gear
- **WHEN** the operator presses "Save as R" (or N, L, H), sending `{"cmd":"set_gear_code","value":"R"}`
- **AND** the engine is not running, no gear change is in progress and the opto-input snapshot is valid
- **THEN** the live code SHALL be stored as that gear's code in NVS
- **AND** it SHALL take effect immediately for `getPhysicalGear()` and `gear_sensed`
- **AND** the response SHALL be success with the message `Gear code for R saved: XYZ`
- **AND** a TRANSMISSION debug line SHALL be logged

#### Scenario: Reject the reserved codes 000 and 111
- **WHEN** a capture is requested while the live code is `000` (all lines open, mid-shift) or `111`
  (opto feed lost)
- **THEN** the capture SHALL be rejected with an error naming the code as reserved for UNKNOWN
- **AND** the table SHALL be unchanged

#### Scenario: Reject a stale or missing input snapshot
- **WHEN** a capture is requested while the opto-input snapshot is stale or the reader is not bound
- **THEN** the capture SHALL be rejected with an error that the opto inputs are unavailable

#### Scenario: Take over a code assigned to another gear
- **WHEN** a capture for a gear is requested and the live code is the active code of a different gear
- **THEN** the capture SHALL succeed and the code SHALL be assigned to the requested gear
- **AND** the other gear SHALL become UNSET (sentinel `0xFF` in the runtime table and in NVS)
- **AND** the response SHALL name the other gear, e.g. `Gear code for R saved: 011 (was N; N is now unset)`
- **AND** an UNSET gear SHALL never decode, so the physical gear SHALL read `GEAR_UNKNOWN` while the
  lever is in that gear until it is captured again
- **AND** the assigned codes SHALL stay distinct

#### Scenario: Reject while the engine runs or the servo moves
- **WHEN** a capture or reset is requested while the engine is running
- **THEN** it SHALL be rejected with an error
- **AND** a capture SHALL also be rejected while a gear change is in progress

#### Scenario: Reset to defaults
- **WHEN** the operator presses "Reset to defaults", sending `{"cmd":"reset_gear_codes"}`
- **THEN** all four entries SHALL be restored to the `GEAR_CODE_*` defaults immediately, including UNSET ones
- **AND** the `code_r`/`code_n`/`code_h`/`code_l` NVS keys SHALL be removed
- **AND** a TRANSMISSION debug line SHALL be logged

#### Scenario: Codes persist across reboot
- **WHEN** a code was captured and the controller reboots
- **THEN** `TransmissionController::begin()` SHALL load the stored codes from NVS
- **AND** a gear with no stored key SHALL keep its default code

#### Scenario: Invalid NVS content falls back to defaults
- **WHEN** the loaded table assigns `000`, `111` or a value above 7 (other than the UNSET sentinel
  `0xFF`), or assigns the same code to two gears
- **THEN** the whole table SHALL fall back to the `GEAR_CODE_*` defaults
- **AND** an error SHALL be logged on the TRANSMISSION debug feature

#### Scenario: Show the active table
- **WHEN** telemetry arrives with `gear_codes`
- **THEN** the four "Зберегти як" / "Save as" buttons SHALL be shown as large buttons in a 2×2 grid
  in the order R, N, H, L, styled identically to the gear position default buttons
- **AND** each button's second line SHALL show that gear's active code as three binary digits,
  followed by "(типовий)" / "(default)" when its `gear_codes_custom` bit is clear
- **AND** an UNSET entry (`-1`) SHALL be shown as "не задано" / "not set" in a warning colour
- **AND** the button whose code equals the live `gear_code` (when `gear_code` ≥ 0) SHALL be
  highlighted with the active-gear style
- **AND** no separate text table of the codes SHALL be shown

#### Scenario: Help text for take-over
- **WHEN** the engineer opens the card's ⓘ help
- **THEN** the help text SHALL tell the operator that after a take-over the other gear must be
  captured, and that the engine must be off

### Requirement: Web Relay Test Control
The web portal SHALL provide a relay test for wiring checks: one on/off button per relay
(Relay_1..Relay_8), sent as the WebSocket command
`{"cmd":"set_relay_test","relay":<1..8>,"value":<true|false>}` and handled in
`VehicleController::processWebCommand()` through the queued web-command path into
`RelayController::setRelayTest()`. The command SHALL NOT be gated by input source; its gate is the
relay-test gate (ignition `OFF`, no function relay energized — the lock included).

#### Scenario: Toggle a relay on from the web UI
- **WHEN** the operator clicks a relay's button while it is off, the ignition is OFF and the lock is
  released
- **THEN** a `set_relay_test` command with that relay number and `value: true` SHALL be sent
- **AND** the response SHALL be success ("Relay test: Relay_N ON") and the relay SHALL energize

#### Scenario: Toggle a relay off from the web UI
- **WHEN** the operator clicks an energized test relay's button
- **THEN** `set_relay_test` with `value: false` SHALL be sent and the relay SHALL release
- **AND** switching OFF SHALL remain possible whatever the ignition state

#### Scenario: Relay outside 1..8 is rejected
- **WHEN** a `set_relay_test` command carries a missing relay number or one outside 1..8
- **THEN** an error response "Relay test: Relay number must be 1-8" SHALL be sent
- **AND** no relay SHALL change state

#### Scenario: Relay test rejected while the ignition is on
- **WHEN** a `set_relay_test` ON command arrives while the ignition is not OFF, the front light is on
  or the lock is engaged
- **THEN** an error response starting with "Relay test:" SHALL be sent and no relay SHALL change

#### Scenario: Relay test card in the UI
- **WHEN** the Tests section is shown
- **THEN** a "Relay Test" card SHALL show eight equal-size buttons in a 2-column grid (1 column at
  768 px or less), styled like the gear buttons
- **AND** each button SHALL show "Реле N" / "Relay N" on its first line and the relay's function on
  a smaller second line — on the aztec buggy 1 ignition, 2 starter (max 2 s), 3 light, 4 lock (with
  5+6), 5 lock (with 4+6), 6 lock (with 4+5), 7 spare, 8 headlight washer ("омивач фар") — in
  English and Ukrainian ("блокування (з 5+6)" …; the quad labels likewise name Relay_8 the headlight
  washer and Relay_7 spare)
- **AND** the aztec label set SHALL be chosen when the telemetry carries the aztec-only `gear_codes`
  object, and the quad bike's set otherwise (`wheel_lock_fitted` is `true` on both vehicles and no
  longer tells them apart)
- **AND** an energized relay SHALL be shown with the same highlight as the active gear button and
  `aria-pressed="true"`; the button SHALL NOT carry ON/OFF text, and its tooltip SHALL name the
  relay, its function and its ON/OFF state
- **AND** each button's state SHALL follow the telemetry `relay_test` bitfield, not the last click
- **AND** a button that is off SHALL be disabled while the ignition is not OFF, the front light is
  on, the lock is engaged, the relay board is faulted or the WebSocket is disconnected; a button that
  is on SHALL stay clickable while connected so it can be switched off
- **AND** the response to a relay test command SHALL be shown in the card

### Requirement: Steering Calibration and Sensor Zero via Web Interface
The web portal SHALL provide steering calibration controls for the Bosch LWS sensor: jog and nudge that are always available, a "Set sensor zero" action, and Left/Right limit capture. These commands SHALL be accepted regardless of the active input source (same privilege level as the other calibration commands). The calibration card SHALL hold the actions and a compact readout only; the full sensor diagnostics SHALL be shown in the Diagnostics section ("Кермо: стан").

#### Scenario: Set sensor zero
- **WHEN** the operator presses "Set sensor zero" and confirms it with a second press of the same button, as defined by "Two-Press Confirmation for Destructive Web Actions", after the status line has warned that the current position becomes the steering center and that the stored limits will be erased
- **THEN** a `steer_lws_zero` WebSocket command SHALL be sent
- **AND** the firmware SHALL start the zero-set sequence with no ignition, engine-RPM or standstill precondition
- **AND** the firmware SHALL report success only after an accepted sensor frame shows sensor OK, no fault code, the calibrated bit set and an angle within `STEER_LWS_ZERO_TOLERANCE` of zero, within `STEER_LWS_ZERO_CONFIRM_MS` of the second frame
- **AND** otherwise it SHALL report failure with a reason: `busy`, `can_unavailable`, `tx_failed`, `range_latched` (restart the vehicle and retry), `no_frames` or `not_confirmed`
- **AND** the "Кермо: стан" card SHALL show the progress (`steer_zero_state`) and the reason (`steer_zero_error`), and the calibration card's status line SHALL show the command response

#### Scenario: No connection to the board
- **WHEN** the operator presses "Set Left", "Set Right" or "Set sensor zero" while the WebSocket to the board is not open
- **THEN** no command SHALL be sent and "Set sensor zero" SHALL NOT be armed
- **AND** the calibration card's status line SHALL show «Немає з'єднання з платою» / "No connection to the board" in the danger colour instead of silently doing nothing

#### Scenario: Capture limits only
- **WHEN** the operator presses "Set Left" or "Set Right"
- **THEN** a `steer_cal_left` or `steer_cal_right` command SHALL be sent
- **AND** the response SHALL report the captured angle in degrees on success, or name the reason on failure (sensor fault, too close to zero, or a reading that contradicts the stored opposite limit together with the "Set sensor zero" remedy)
- **AND** when the capture toggled the sensor-direction flag, the success response SHALL say so (e.g. "sensor direction detected: mirrored — capture the right limit again") and SHALL NOT claim the calibration is complete
- **AND** a capture beyond ±550° (`STEER_LWS_SAFE_RANGE`) SHALL succeed, and its response SHALL carry a warning that the sensor's latched-fault threshold is near
- **AND** no center capture button SHALL be shown
- **AND** a `steer_cal_center` command SHALL be answered with a failure that points to "Set sensor zero"

#### Scenario: Jog and nudge always enabled
- **WHEN** the calibration card is shown
- **THEN** the jog and nudge controls SHALL NOT be disabled because of the steering sensor state or the calibration state
- **AND** while `steer_sensor_ok` is false the card SHALL show a note that jog is running without a sensor and without stall protection

#### Scenario: Compact readout in the calibration card
- **WHEN** the calibration card is shown
- **THEN** it SHALL show the jog speed slider, the current angle, the Left/Right limits (with the ⚠ beyond-550° note when `steer_range_warning` is true), and one status line with the sensor state and the calibration state
- **AND** it SHALL NOT show the LWS status bits, fault code, frame rate, error counters, zero-set state, motor current, FET temperature or driver state, which are shown in "Кермо: стан"
- **AND** readouts shown both here and in "Кермо: стан" SHALL be rendered from the same telemetry frame so the two never disagree

#### Scenario: Calibration help text
- **WHEN** the engineer opens the calibration card's ⓘ help
- **THEN** its help text (en/uk) SHALL describe the flow: jog to straight-ahead, restart the vehicle, press "Set sensor zero", then jog to each lock and capture Left and Right
- **AND** it SHALL state that the sensor direction (normal or mirrored mount) is detected automatically from the first limit capture, and that after re-mounting the sensor the operator sets the sensor zero again and captures both limits
- **AND** it SHALL tell the operator to check, right after the first capture, that Jog ▶ makes the angle grow, and that a shrinking angle means Left and Right were captured at the wrong locks
- **AND** it SHALL state that a sensor reporting `range_latched` is cleared only by restarting the vehicle, and that jogging past about 550° risks that latch

### Requirement: Service Console Navigation
The web portal SHALL be organised as a service console for the engineer, with a left sidebar
navigation and exactly four sections, of which exactly one is visible at a time: Діагностика /
Diagnostics, Калібрування / Calibration, Тести / Tests and Система / System. The sidebar SHALL
show the brand "Сервісна консоль" / "Service console", one button per section, and the WebSocket
and firmware status items at its bottom. The portal SHALL NOT include an operator dashboard or
overview tiles. All cards SHALL stay in the page while hidden, so switching sections never shows
stale data.

#### Scenario: Default section on first visit
- **WHEN** the page loads and no section has been stored
- **THEN** the Diagnostics section SHALL be shown and its sidebar button SHALL be highlighted
- **AND** the other three sections SHALL be hidden

#### Scenario: Switching sections
- **WHEN** the engineer clicks a section button in the sidebar
- **THEN** that section SHALL be shown, the previously shown one hidden, and the button highlighted
- **AND** the section title in the content header SHALL show the localized section name
- **AND** the page SHALL NOT reload and the WebSocket SHALL stay connected

#### Scenario: Last section is remembered
- **WHEN** the engineer selects a section and later reloads the page
- **THEN** the same section SHALL be shown, restored from `localStorage` key `ui_section`
- **AND** a stored value that is not one of the four sections SHALL fall back to Diagnostics

#### Scenario: Storage unavailable
- **WHEN** `localStorage` throws or is unavailable (private mode, blocked storage)
- **THEN** every read and write SHALL be caught, no JavaScript error SHALL escape
- **AND** the page SHALL start on Diagnostics and section switching SHALL still work

#### Scenario: Narrow screen
- **WHEN** the viewport is 768 px wide or less
- **THEN** the sidebar SHALL be replaced by a sticky top bar with a ☰ button and the current
  section title
- **AND** ☰ SHALL open the navigation (including the WebSocket and firmware status items) and
  choosing a section SHALL close it
- **AND** a small round connection dot next to ☰ SHALL show the WebSocket state: green while
  connected, red while disconnected, with a localized tooltip
- **AND** cards SHALL be laid out in one column with no horizontal scrolling at 375 px

### Requirement: Service Console Section Layout
Each card SHALL belong to exactly one section. The Diagnostics section SHALL be read-only: apart
from the existing "Probe ECU" diagnostic button in the CAN card it SHALL contain no control that
sends a WebSocket command. Every command-sending control SHALL be in Calibration, Tests or System.

#### Scenario: Diagnostics content
- **WHEN** the Diagnostics section is shown
- **THEN** it SHALL show, in order, the attention box (when not empty), Telemetry, "Кермо: стан" /
  "Steering: state", Vehicle Data (CAN), MAVLink Command Channels and the read-only "Швидкість" /
  "Speed" card

#### Scenario: Calibration content
- **WHEN** the Calibration section is shown
- **THEN** it SHALL show Steering calibration, Throttle calibration, Gear position defaults, Gear
  sensor codes, the "Датчик швидкості" / "Speed sensor" card (pulses per revolution, the
  pulses-per-revolution measurement, wheel circumference) and, directly after it, the "Обмеження
  швидкості та кермо" / "Speed limit and steering" card (limiter floor, speed-limit readout with
  the limiter row, steering authority, steering scaling base, bench test speed), followed by the
  "Оберти (TACHO)" / "Tacho (RPM) calibration" card
- **AND** each of the two speed cards and the tacho card SHALL have its own status line, and the
  reply to a save SHALL be shown in the status line of the card the save came from

#### Scenario: Tests content
- **WHEN** the Tests section is shown
- **THEN** it SHALL show a one-line note "Ручне керування виконавчими механізмами для перевірки на
  стенді" / "Manual actuator control for bench checks", then Manual control, Ignition & lighting
  and Relay test

#### Scenario: System content
- **WHEN** the System section is shown
- **THEN** it SHALL show System maintenance (debug toggle, boost test, firmware upload, and a "Що
  нового" / "What's new" button that opens the existing changelog modal)
- **AND** a read-only "Мережа" / "Network" card showing the access point SSID and IP address from
  telemetry (`wifi_ssid`, `wifi_ip`) with a note that the settings will come later, offering no
  input or command
- **AND** there SHALL be no separate "What's new" card

### Requirement: Card Help Modal
Cards whose long instruction paragraph was shown inline SHALL instead offer a small ⓘ help button
in their title that opens one shared help modal. The modal SHALL reuse the changelog modal styles,
use the card title as its title and render the card's existing i18n help string(s) as HTML. The
long paragraphs SHALL be removed from the cards; one-line field hints and state-dependent warning
boxes SHALL stay in the cards.

#### Scenario: Cards with a help button
- **WHEN** the page is rendered
- **THEN** an ⓘ button SHALL be present in the titles of Steering calibration, Throttle
  calibration, Gear position defaults, Gear sensor codes, Speed sensor (the sensor help, including
  the pulses-per-revolution measuring procedure), Speed limit and steering (one modal with an
  introduction that this card uses the speed from the sensor card, followed by the limiter,
  limiter-floor, steering-scaling and test-speed help texts), Manual control, Ignition & lighting
  (24 V rail note), Relay test and System maintenance (firmware update warning)
- **AND** each ⓘ button SHALL have a localized accessible label

#### Scenario: Open and close the help
- **WHEN** the engineer clicks an ⓘ button
- **THEN** the shared modal SHALL open with the card title and that card's help text
- **AND** it SHALL close on ✕, on a click on the overlay outside the dialog, and on Escape

#### Scenario: Language switch with the help open
- **WHEN** the language is switched while the help modal is open
- **THEN** the modal title and body SHALL re-render in the new language without closing

#### Scenario: Warnings stay in the cards
- **WHEN** a state-dependent warning applies (MAVLink control active in Manual control, sensorless
  jog in Steering calibration, a steering limit beyond ±550°)
- **THEN** the warning SHALL be shown inside the card, not only in the help modal

### Requirement: Throttle Calibration Card
The Throttle calibration card SHALL always show the idle and full endpoint sliders with the saved
values from telemetry (`throttle_idle_us`, `throttle_full_us`), disabled until a calibration
session is active. The session logic in the firmware (`throttle_cal_begin`, `throttle_cal_save`,
`throttle_cal_cancel`, engine-off gate, live servo follow) SHALL be unchanged.

#### Scenario: Idle card
- **WHEN** telemetry reports `throttle_calibrating` false
- **THEN** both sliders SHALL be visible, show the saved endpoints in µs, and be disabled and
  visually muted
- **AND** only the "Почати" / "Start" button SHALL be shown

#### Scenario: Calibration session active
- **WHEN** the engineer presses "Почати" and telemetry then reports `throttle_calibrating` true
- **THEN** both sliders SHALL be enabled and drive the servo live as before
- **AND** "Зберегти" / "Save" and "Скасувати" / "Cancel" SHALL replace "Почати"

#### Scenario: Session ends
- **WHEN** telemetry reports `throttle_calibrating` false after Save or Cancel
- **THEN** the sliders SHALL be disabled again and show the endpoints now stored

### Requirement: Steering Slider Lock Without Sensor
The web portal SHALL lock the percent steering controls in Тести → Ручне керування / Tests → Manual control (the steering slider and the Left / Center / Right test buttons) whenever `steer_mode` is not `position`, and SHALL explain why. The steering jog and nudge controls and the other manual controls SHALL be unaffected.

#### Scenario: Slider locked in rate mode
- **WHEN** a telemetry frame has `steer_mode` equal to `rate`
- **THEN** the steering slider and the three steering test buttons SHALL be disabled, in addition to the existing input-source gating
- **AND** a hint SHALL be shown under the slider: "Без датчика кута кермо керується стіком як швидкістю (тільки MANUAL). Повзунок вимкнено, Jog/Nudge працюють." / "No angle sensor: the stick steers by rate (MANUAL only). Slider disabled; Jog/Nudge still work."

#### Scenario: Slider locked while blocked
- **WHEN** a telemetry frame has `steer_mode` equal to `blocked`, including after the operator has taken web control with the sensor unhealthy
- **THEN** the steering slider and the three steering test buttons SHALL be disabled
- **AND** a hint SHALL be shown: "Немає датчика кута: повзунок вимкнено, використовуйте Jog/Nudge у Калібруванні." / "No angle sensor: slider disabled, use Jog/Nudge in Calibration."

#### Scenario: Slider unlocked again
- **WHEN** a later frame has `steer_mode` equal to `position`
- **THEN** the lock and the hint SHALL be removed on that frame, and the controls SHALL follow the existing input-source gating only

#### Scenario: Other controls unaffected
- **WHEN** the steering slider is locked by the steering mode
- **THEN** the steering jog and nudge controls SHALL remain enabled exactly as before (see "Steering Calibration and Sensor Zero via Web Interface")
- **AND** "take control" and the throttle, brake and gear controls SHALL keep their existing behaviour

#### Scenario: Firmware rejects a percent command without a sensor
- **WHEN** a `set_steering` command reaches the firmware while the steering angle sensor is unhealthy
- **THEN** it SHALL be rejected without driving the motor, and the response SHALL say that there is no steering sensor and that Jog/Nudge should be used

### Requirement: Speed-Limiter Floor Configuration via Web Interface
The web portal SHALL allow the operator to set the speed-limiter throttle floor without a reflash,
from a number input in the "Обмеження швидкості та кермо" / "Speed limit and steering" card,
following the same command pattern as the existing speed calibration setters. The command SHALL
be routed through `WebPortal::WebCommand` → `VehicleController::processWebCommand`.

#### Scenario: Set the floor from the portal
- **WHEN** the operator enters a floor in percent and saves it
- **THEN** a `set_speed_limit_floor` WebSocket command carrying that value SHALL be sent
- **AND** on success the system SHALL persist the value and respond with an acknowledgement naming
  the stored value in percent
- **AND** the command SHALL be accepted regardless of the active input source, at the same
  privilege level as the existing `speed_cal_ppr` and `speed_cal_circ` commands

#### Scenario: Reject an out-of-range floor
- **WHEN** a `set_speed_limit_floor` command carries a value that is not-a-number, below
  `SPEED_LIMIT_FLOOR_MIN_PCT` or above `SPEED_LIMIT_FLOOR_MAX_PCT`
- **THEN** the system SHALL respond with an error naming the accepted range (0–20 %)
- **AND** the stored floor SHALL be left unchanged
- **AND** the portal SHALL also refuse the value locally, before sending, with a translated
  message

#### Scenario: The input follows the stored value
- **WHEN** the portal renders a telemetry frame and the floor input is not being edited
- **THEN** the input SHALL show `speed_limit_floor`, as the pulses-per-revolution and
  circumference inputs show their stored values

#### Scenario: The help explains the floor
- **WHEN** the operator opens the help (ⓘ) of the Speed limit and steering card
- **THEN** it SHALL explain that the floor is the lowest throttle the speed limiter may leave at
  and above the limit, that 0 % means idle and holds the limit most tightly, and that a higher
  floor softens engine braking at the cost of a limit that may not hold
- **AND** every new label, message and help text SHALL be present in both the English and the
  Ukrainian dictionary

### Requirement: Pulses-per-Revolution Measurement via Web Interface
The "Датчик швидкості" / "Speed sensor" card SHALL offer a measurement of pulses per revolution:
the operator turns the wheel by hand an entered number of turns, and the page divides the pulses
counted by the turns. The measurement SHALL run entirely in the page from the `speed_pulse_total`
telemetry value. The only command it sends SHALL be the existing `speed_cal_ppr`, and only when
the operator saves the result.

#### Scenario: Start a measurement
- **WHEN** the WebSocket is connected, the last telemetry frame carried a numeric
  `speed_pulse_total`, and the operator enters a number of wheel turns (1–20, default 5) and
  presses "Почати" / "Start"
- **THEN** the page SHALL record the last received `speed_pulse_total` as the start value
- **AND** it SHALL lock the turns input and show "Зупинити" / "Stop" and "Скасувати" / "Cancel"
- **AND** it SHALL show a hint to lift the wheel, select neutral, turn the wheel by hand exactly
  that many turns in one direction, and press Stop only once the live count has stopped changing
- **AND** no command SHALL be sent

#### Scenario: Start is unavailable
- **WHEN** the WebSocket is disconnected, or the telemetry frames carry no numeric
  `speed_pulse_total`
- **THEN** "Почати" / "Start" SHALL be disabled
- **AND** the measurement SHALL NOT require taking web control, as `speed_cal_ppr` does not

#### Scenario: Live count
- **WHEN** a telemetry frame arrives while measuring
- **THEN** the page SHALL show "Pulses: N · turns: T", where N is
  `(speed_pulse_total − start) >>> 0`, so a 32-bit wrap of the total does not corrupt the count

#### Scenario: Stop and show the result
- **WHEN** the operator presses "Stop"
- **THEN** the page SHALL freeze the count at once, from the last `speed_pulse_total` received
  before the press, with no settle delay
- **AND** it SHALL show the division and the rounded value, "Result: N / T = x.x → R pulses/rev",
  with one decimal and a decimal comma in Ukrainian
- **AND** it SHALL offer "Зберегти як імпульсів/оберт" / "Save as pulses/rev" and "Виміряти знову" /
  "Measure again"

#### Scenario: Large fractional part warns
- **WHEN** the result is shown and `|N / T − R| ≥ 0.2`, evaluated exactly as
  `5 × |N − R × T| ≥ T`
- **THEN** the page SHALL show a warning that the turns were inexact or pulses were missed and the
  measurement should be repeated
- **AND** saving SHALL still be offered

#### Scenario: No pulses or an out-of-range result cannot be saved
- **WHEN** the result has N = 0, or R is below `SPEED_PPR_MIN` (1) or above `SPEED_PPR_MAX` (1000)
- **THEN** the page SHALL show "No pulses counted. Repeat." for N = 0, or the existing
  pulses-per-revolution range message otherwise
- **AND** "Save as pulses/rev" SHALL NOT be offered

#### Scenario: Save the result
- **WHEN** the operator presses "Save as pulses/rev" on a savable result
- **THEN** the page SHALL put R into the pulses-per-revolution input and send `speed_cal_ppr` with
  R through the same validation path as the input's own Save button
- **AND** the firmware's reply SHALL be shown in the Speed sensor card's status line
- **AND** the value SHALL persist across a reboot, as for any `speed_cal_ppr`

#### Scenario: Cancel and measure again
- **WHEN** the operator presses "Cancel" while measuring, or "Measure again" after a result
- **THEN** the block SHALL return to its idle state with the turns input unlocked and no command
  sent

#### Scenario: The measurement is not persisted
- **WHEN** the page is reloaded, or the WebSocket disconnects, during or after a measurement
- **THEN** the block SHALL show its idle state and the measured count SHALL be discarded
- **AND** nothing about the measurement SHALL be stored in the browser or in the firmware

#### Scenario: Help and translations
- **WHEN** the operator opens the help (ⓘ) of the Speed sensor card
- **THEN** it SHALL describe the procedure: lift the wheel and select neutral, chalk mark on the
  tyre, set the turns, Start, turn the wheel by hand exactly that many turns in one direction, wait
  until the count stops changing, Stop, and that a whole number is reliable while a large
  fractional part means repeat
- **AND** every new label, message and help text of the block SHALL be present in both the English
  and the Ukrainian dictionary, and SHALL re-render on a language switch

### Requirement: Relay Board Selection via Web Interface
The web portal SHALL let the operator choose the relay board setting `auto`, `pca9557` or `xl9535`
with the WebSocket command `{"cmd":"set_relay_board","value":"<auto|pca9557|xl9535>"}`, handled in
`VehicleController::processWebCommand()` through the queued web-command path. The command SHALL be
accepted regardless of the active input source and the ignition state, because it only changes the
stored value; the running relay board SHALL NOT change until reboot.

#### Scenario: Valid selection is persisted
- **WHEN** a `set_relay_board` command carries `auto`, `pca9557` or `xl9535`
- **THEN** the value SHALL be written to NVS namespace `relay`, key `board`, before anything else
- **AND** the response SHALL be success with a text that says the change takes effect after reboot
  (e.g. "Relay board set to xl9535 — takes effect after reboot")
- **AND** the active relay board, its address and the relay states SHALL NOT change

#### Scenario: Invalid selection is rejected
- **WHEN** a `set_relay_board` command carries a missing or unknown value
- **THEN** an error response "Relay board must be auto, pca9557 or xl9535" SHALL be sent
- **AND** nothing SHALL be written to NVS

#### Scenario: NVS write fails
- **WHEN** the NVS write fails
- **THEN** an error response "Failed to save the relay board setting" SHALL be sent

#### Scenario: Relay board card in the UI
- **WHEN** the System section is shown
- **THEN** a "Relay board" / "Плата реле" card SHALL show a three-way selector (Auto / PCA9557 /
  XL9535) reflecting `relay_board_cfg`, the active board line (e.g. "XL9535 @0x20 (auto)"), and a
  note that a change takes effect after reboot
- **AND** while `relay_board_reboot` is `true` the card SHALL show "Reboot to apply" / "Перезавантажте
  для застосування"
- **AND** while `relay_board_error` is not `null` the card SHALL show the localized reason (both
  boards found, no board found, several XL9535 addresses, setting does not match the bus,
  initialization failed)
- **AND** the card SHALL have an ⓘ help text (en/uk) explaining auto detection and the reboot rule
- **AND** the Relay Test card SHALL show the active board in its subtitle

### Requirement: Throttle Opening Rate Configuration via Web Interface
The web portal SHALL allow the operator to set the throttle opening rate without a reflash, from a
number input under the "Плавність обмежувача (%/с)" / "Limiter throttle rate (%/s)" row in the
"Обмеження швидкості та кермо" / "Speed limit and steering" card, following the same command
pattern as `set_speed_limit_slew`. The command SHALL be routed through `WebPortal::WebCommand` →
`VehicleController::processWebCommand`.

#### Scenario: Set the rate from the portal
- **WHEN** the operator enters a rate in %/s and saves it
- **THEN** a `set_throttle_open_slew` WebSocket command carrying that value SHALL be sent
- **AND** the firmware SHALL round it to a whole %/s, persist it, then apply it, and respond
  "Throttle open rate set to N %/s", or "Throttle open rate off" for 0, shown in the card's status
  line
- **AND** the command SHALL be accepted regardless of the active input source, like
  `set_speed_limit_slew`

#### Scenario: Turn a stored rate off from the portal
- **WHEN** a rate is stored in NVS (for example 60 %/s saved before the default became 0) and the
  operator enters 0 and saves it
- **THEN** 0 SHALL be persisted and the opening limit SHALL be off from the next percentage command
- **AND** after a reboot the input SHALL show 0

#### Scenario: Reject an out-of-range rate
- **WHEN** a `set_throttle_open_slew` command carries a value that is not-a-number, negative,
  between 0 and `THROTTLE_OPEN_SLEW_MIN_PCT_S` exclusive, or above `THROTTLE_OPEN_SLEW_MAX_PCT_S`
- **THEN** the system SHALL respond "Throttle open rate out of range (0 or 30-100 %/s)"
- **AND** the stored rate SHALL be left unchanged
- **AND** the portal SHALL also refuse the value locally, before sending, with a translated message

#### Scenario: Save failure
- **WHEN** the NVS write fails
- **THEN** the system SHALL respond "Failed to save the throttle open rate" and keep the rate in use
  unchanged

#### Scenario: The input follows the stored value
- **WHEN** the portal renders a telemetry frame and the rate input is not being edited
- **THEN** the input SHALL show `throttle_open_slew`, which is 0 on a unit without a stored value

#### Scenario: Live hint and help
- **WHEN** the input holds a value
- **THEN** a one-line hint under it SHALL show the idle-to-full time, "0 → 100 % за X.X с" /
  "0 → 100 % in X.X s" computed as 100 / value, or "0 = вимкнено" / "0 = off" when the value is 0
- **AND** the input SHALL use step 5 and bounds 0–100
- **AND** the card help (ⓘ) SHALL carry one sentence describing the setting: it slows only the
  opening of the throttle, closing stays instant, 0 is off, 30–100 %/s, default 0 (off), and
  60 %/s means idle to full in 1.7 s
- **AND** no label, hint or help text SHALL present 60 as the default
- **AND** every new label, hint, message and help text SHALL be present in both the English and
  the Ukrainian dictionary

### Requirement: CAN Sniffer Command via Web Interface
The system SHALL accept a `can_sniff` WebSocket command that starts a 10-second CAN sniff, routed
like `can_probe` and accepted regardless of the active input source (diagnostic).

#### Scenario: Start from the web console
- **WHEN** the operator presses "CAN sniffer (10 s)" on the diagnostics page
- **THEN** the page SHALL send `{"cmd":"can_sniff"}`
- **AND** the firmware SHALL call `startSniff(10000)` and reply "CAN sniffer started"

#### Scenario: Refused
- **WHEN** the sniffer cannot start (probe active, LWS zero-set active, gear change, already
  running, CAN not initialised)
- **THEN** the reply SHALL be unsuccessful with a message that starts with "CAN sniffer refused"
- **AND** the page status line SHALL show the localised reason

#### Scenario: Results table
- **WHEN** sniffer results are present in telemetry
- **THEN** the page SHALL show the status (running with elapsed time, or done), a table ordered by
  ID with ID (hex, EXT marker), count, rate in Hz (count / window), and the last data bytes in hex
  with the changed bytes highlighted
- **AND** a summary line with IDs beyond 32, total frames and overflow events
- **AND** all labels SHALL exist in Ukrainian and English

### Requirement: Event Journal Card
The System section SHALL contain an «Журнал подій» / "Event journal" card, placed after the Network
card, that shows the persistent event journal. It SHALL offer no vehicle command; its only actions
are refresh, download, clear and the journal's flash-write switch.

#### Scenario: Show the last lines
- **WHEN** the System section is opened
- **THEN** the card SHALL fetch `GET /api/events?tail=100` and show the lines in a monospace,
  scrollable list with the newest line at the bottom
- **AND** it SHALL refresh every 5 s while the System section is visible and stop when it is hidden

#### Scenario: Source filter
- **WHEN** the engineer selects a source (All, SYS, SRC, STEER, VESC, CAN, I2C, RELAY, SNAP, RTC)
- **THEN** only lines of that source SHALL be shown, filtered in the browser

#### Scenario: Download
- **WHEN** the engineer clicks "Завантажити" / "Download"
- **THEN** the browser SHALL download `GET /api/events/download` as a text file

#### Scenario: Clear
- **WHEN** the engineer clicks "Очистити" / "Clear" and confirms it with a second press of the same
  button within 5 s (two-press confirmation, change `replace-web-dialogs-with-two-press-confirm`)
- **THEN** the card SHALL send `POST /api/events/clear` and reload the list

#### Scenario: Counters and availability
- **WHEN** telemetry arrives
- **THEN** the card header SHALL show `vesc_resync`, `can_reinit`, `i2c_unlock` and the journal size
- **AND** when `journal_bytes` is −1 the card SHALL show a localized note that the journal cannot be
  written to flash

#### Scenario: Flash-write toggle
- **WHEN** the card is shown
- **THEN** it SHALL show a «Запис у flash» / "Write to flash" toggle reflecting telemetry
  `journal_fs`, with a localized hint that while it is off the journal lives only in RAM (and the
  RTC ring) and is lost at power-off
- **AND** a status row SHALL show «лише RAM» / "RAM only" or "flash" and the number of lines held in
  RAM (header `X-Journal-Ram-Lines` of the last tail request)
- **WHEN** the operator clicks the toggle
- **THEN** the card SHALL send `POST /api/events/config` with `{"fs":<new state>}`, show the state
  from the reply, and reload the list so that the `journal_fs on=…` line appears; a failure SHALL
  show a localized error

#### Scenario: Help
- **WHEN** the ⓘ button of the card is clicked
- **THEN** the help modal SHALL explain what is journaled, the flash-write switch (off by default,
  RAM only while off), the line format, and that `uploadfs` or a filesystem update erases the
  journal, in the active language

### Requirement: 12 V Battery Calibration via Web Interface
The web portal SHALL let the operator calibrate the 12 V battery sense against a multimeter: the
operator types the measured voltage and the firmware computes, validates, stores and applies the
correction factor.

#### Scenario: Calibrate from a multimeter reading
- **WHEN** the operator enters the measured battery voltage (number input, step 0.01) and presses
  "Калібрувати" / "Calibrate"
- **THEN** a `cal_bat_v` command SHALL be sent with `value` = the measured volts
- **AND** the firmware SHALL compute `cal = measured / raw` from the CURRENT averaged raw reading
- **AND** SHALL accept it only when the measured value is within 8.0–16.0 V, the raw reading is
  above 5 V (a battery is connected) and the factor is within 0.80–1.20
- **AND** on acceptance SHALL persist the factor to NVS (`BAT12_CAL_NVS_NS` "bat12", key "cal")
  BEFORE applying it, apply it immediately and reply with the new factor and the corrected voltage
- **AND** on any refusal or a failed NVS write SHALL keep the previous factor and reply with an error
  stating the reason
- **AND** the command SHALL be accepted regardless of the active input source

#### Scenario: Reset the calibration
- **WHEN** the operator presses "Скинути" / "Reset"
- **THEN** a `reset_bat_v_cal` command SHALL be sent and the firmware SHALL store and apply a factor
  of 1.0

#### Scenario: Load the calibration at boot
- **WHEN** the firmware boots
- **THEN** the stored factor SHALL be loaded; an absent, NaN or out-of-range (0.80–1.20) value SHALL
  be ignored and 1.0 used, without rewriting NVS

#### Scenario: Boost command on a vehicle without a boost board
- **WHEN** a `set_boost` command is received
- **THEN** it SHALL be recognised (not "unknown command"), SHALL NOT change any output, and SHALL be
  answered and logged as "boost rail not fitted"

### Requirement: Parking Brake Card
The web portal SHALL provide a card "🅿️ Стоянкове гальмо" / "🅿️ Parking brake" in the Tests
section, placed after the "Vehicle Ignition & Lighting" card, to apply and release the aztec parking
brake, show its state, and set its travel time and drive direction.

Its commands are `park_brake` (`value` `"apply"` or `"release"`), `set_park_brake_travel_ms`
(`value` ms), `set_park_brake_thr_pass_pct` (`value` %) and `set_park_brake_invert` (`value`
bool). They SHALL be routed through
`WebPortal::WebCommand` → `VehicleController::processWebCommand` → `commandParkBrake()` or the
setting setters. They SHALL be accepted regardless of the active input source and of web control,
like `set_wheel_lock`.

The card SHALL be hidden when telemetry carries no `pbrake_state` field.

#### Scenario: Apply with two-press confirmation
- **WHEN** the operator presses "Затягнути" / "Apply"
- **THEN** nothing SHALL be sent on the first press
- **AND** the button SHALL be armed through the shared two-press confirmation helper, with the
  label "Підтвердити затягування" / "Confirm apply"
- **AND** the card status line SHALL show the warning "Стоянкове гальмо буде затягнуто. Газ на
  передачі — лише холостий." / "The parking brake will be applied. Throttle in gear stays at idle."
- **AND** a second press within 5 s SHALL send `{"cmd":"park_brake","value":"apply"}`

#### Scenario: Release with two-press confirmation
- **WHEN** the operator presses "Відпустити" / "Release" twice within 5 s
- **THEN** the first press SHALL arm the button with the label "Підтвердити відпускання" / "Confirm
  release" and the warning "Стоянкове гальмо буде відпущено — на схилі багі може покотитися." / "The
  parking brake will be released — on a slope the buggy may roll."
- **AND** the second press SHALL send `{"cmd":"park_brake","value":"release"}`

#### Scenario: Command replies
- **WHEN** a `park_brake` command is processed
- **THEN** the reply SHALL be one of:
  - "Park brake applying" or "Park brake applying (speed unknown)";
  - "Park brake releasing", with a " (state not saved)" suffix when the moving state was not saved;
  - "Park brake reversing to apply" or "Park brake reversing to release";
  - "Park brake already applying" or "Park brake already releasing";
  - "Park brake apply refused: moving at N.N km/h (max 3.0)";
  - "Failed to save the park brake state — apply refused";
  - "Park brake driver not available";
  - "Park brake: unknown request" for a value other than `"apply"` or `"release"`.
- **AND** the reply SHALL be shown in the card's status line, in the danger colour for a failure

#### Scenario: State display
- **WHEN** telemetry arrives
- **THEN** the card SHALL show the state from `pbrake_state` in the current language:
  - "Відпущено" / "Released";
  - "Затягнуто" / "Applied";
  - "Затягується…" / "Applying…";
  - "Відпускається…" / "Releasing…";
  - "Невідомо" / "Unknown".
- **AND** while a run is in progress it SHALL show the remaining time from `pbrake_remaining_ms` in
  whole seconds
- **AND** while `pbrake_thr_hold` is true it SHALL show "Газ утримується на холостому" / "Throttle
  held at idle"
- **AND** while a release run is in progress and `pbrake_thr_hold` is false, it SHALL show "Газ
  пропускається, гальмо ще відпускається" / "Throttle passing, brake still releasing"
- **AND** when `pbrake_da_wait` is `"ign_off"` it SHALL show "Запалювання вимкнено — газ не
  відпускає стоянкове гальмо" / "Ignition off — throttle does not release the parking brake"
- **AND** when `pbrake_da_wait` is `"rearm"` it SHALL show "Відпустіть газ нижче 10 % і натисніть
  знову" / "Drop the throttle below 10 % and press again"
- **AND** the Apply and Release buttons SHALL stay enabled during a run

#### Scenario: Set the travel time
- **WHEN** the operator drags the travel time slider (range input 1000–5000 ms, step 100, default
  2000) and releases it
- **THEN** the value label SHALL show "N мс" / "N ms" live while dragging, and nothing SHALL be sent
  before the release
- **AND** on release (`change`) one `set_park_brake_travel_ms` command SHALL be sent
- **AND** the firmware SHALL round it to a whole ms, validate 1000–5000, persist, apply, and reply
  "Park brake travel time set to N ms"
- **AND** an out-of-range value SHALL be answered "Park brake travel time out of range (1000-5000 ms)"
- **AND** telemetry SHALL NOT move the slider while it is being dragged

#### Scenario: Set the throttle release point
- **WHEN** the operator drags the throttle release point slider (range input 20–100 %, step 5,
  default 50) and releases it
- **THEN** the value label SHALL show "N %" together with the matching time "≈ M мс" / "≈ M ms"
  (N % of the travel time in use, or "до кінця ходу" / "until the run ends" at 100 %) live while
  dragging, and nothing SHALL be sent before the release
- **AND** on release (`change`) one `set_park_brake_thr_pass_pct` command SHALL be sent
- **AND** the firmware SHALL round it to a whole number, validate 20–100, persist, apply, and reply
  "Park brake throttle release point set to N %"
- **AND** an out-of-range value SHALL be answered "Park brake throttle release point out of range
  (20-100 %)"
- **AND** telemetry SHALL NOT move the slider while it is being dragged

#### Scenario: Change the direction
- **WHEN** the operator presses the direction toggle ("Напрямок: звичайний / інвертований" /
  "Direction: normal / inverted") twice within 5 s
- **THEN** the first press SHALL arm it with the warning "Напрямок зміниться, стан стане
  «невідомо»." / "The direction will change and the state becomes unknown."
- **AND** the second press SHALL send `set_park_brake_invert` with the inverted value
- **AND** the firmware SHALL reply "Park brake direction inverted — state unknown" or "Park brake
  direction normal — state unknown", or "Park brake direction change refused: actuator moving"
  during a run

#### Scenario: Save failure for a setting
- **WHEN** the NVS write fails for `set_park_brake_travel_ms`, `set_park_brake_thr_pass_pct` or
  `set_park_brake_invert`
- **THEN** the firmware SHALL reply "Failed to save the park brake setting" and keep the value in
  use unchanged

#### Scenario: No connection to the board
- **WHEN** the operator presses any park-brake control while the WebSocket is not open
- **THEN** nothing SHALL be sent, no button SHALL be armed, and the card's status line SHALL show
  «Немає з'єднання з платою» / "No connection to the board" in the danger colour

#### Scenario: Help text
- **WHEN** the operator opens the card's ⓘ help
- **THEN** it SHALL explain, in uk and en:
  - apply only by command, refused above 3 km/h;
  - the drive-away release above 10 % throttle in L/H/R with the ignition on (a new press is needed
    if the throttle was already up), and no release in N or with the ignition off;
  - the throttle release point: idle is held for that share of the travel time, then the throttle
    ramps up while the brake finishes releasing (anti roll-back on a slope; 100 % = hold until the
    end);
  - the end of travel by time;
  - the state after a power loss mid-run ("Невідомо" / "Unknown");
  - the bench procedure: with the rear wheels free, press Release from "Unknown". If the cable
    tightens, change the direction and press Release again. Then time a full travel each way and
    set the longer one.
- **AND** Ukrainian text SHALL call the vehicle "багі"

### Requirement: Parking Brake Card Service-Brake Release Help
The help (ⓘ) of the Parking brake card ("🅿️ Стоянкове гальмо" / "🅿️ Parking brake") SHALL state, in
uk and en, that:
- pressing the service brake (RC handset, GCS joystick or the web Brake control) releases an applied
  parking brake once the service brake reports that it has reached the pressed position;
- with the ignition off (the iBooster asleep), or with the service brake unavailable, a press
  releases the parking brake at once while the service brake does **not** hold: the buggy ("багі")
  is then held by nothing;
- this includes the **automatic brake on RC loss**: the parking brake then releases, and when the
  automatic brake ends (15 s by default) the buggy ("багі") is held by nothing;
- a brake already held when the parking brake is applied does not release it; let go and press again.

The card SHALL get no new setting, switch or status line for this feature.

#### Scenario: Help text present
- **WHEN** the operator opens the Parking brake card's help
- **THEN** it SHALL contain the service-brake release rule, the no-brake warning for an unavailable
  service brake and the RC-loss warning in the current language

#### Scenario: No new controls
- **WHEN** the card is rendered
- **THEN** it SHALL show the same controls and status lines as before, apart from the help text

### Requirement: Service Brake Card
The web portal SHALL provide, in the Calibration section, a card "🛑 Гальмо (iBooster)" / "🛑 Brake
(iBooster)" in place of the former brake tuning card, to set the maximum stroke, the apply rate and
the release rate, and to show the unit's state. Its commands SHALL be routed through
`WebPortal::WebCommand` → `VehicleController::processWebCommand`, SHALL be accepted regardless of the
active input source, and SHALL persist before applying.

#### Scenario: Sliders send on release
- **WHEN** the operator drags one of the sliders — maximum stroke 2.0–16.0 mm step 0.5, apply rate
  1–40 ml/s step 1, release rate 1–40 ml/s step 1, defaults 16.0 mm / 8 / 8 — and releases it
- **THEN** the value label SHALL follow live while dragging and no command SHALL be sent before the
  release
- **AND** on release one command SHALL be sent: `set_brake_max_mm`, `set_brake_apply_rate` or
  `set_brake_release_rate`
- **AND** the firmware SHALL validate, persist, apply and answer "Brake max stroke set to N mm",
  "Brake apply rate set to N ml/s" or "Brake release rate set to N ml/s"
- **AND** an out-of-range value (for the maximum stroke also one off the 0.5 mm grid) SHALL be
  answered "Brake … out of range (…)" and a failed write
  "Failed to save the brake setting"

#### Scenario: Refused while braking
- **WHEN** a setting arrives while a brake request is active
- **THEN** the firmware SHALL answer "Brake settings: not while braking" and change nothing

#### Scenario: Status lines
- **WHEN** telemetry arrives
- **THEN** the card SHALL show the brake state in words, the unit's status / internal state /
  driver_brake_apply numbers, the rod position in mm, whether the unit sees our frames and the
  available pressure in bar
- **AND** the sliders SHALL show the values in use unless being dragged

#### Scenario: Help and translations
- **WHEN** the operator opens the card help (ⓘ)
- **THEN** it SHALL explain that 100 % brake is the maximum stroke, that the rates limit how fast the
  rod moves when applying and releasing, that there is no service brake with the ignition off or on
  fail-safe, and what to do on a fault (ignition off and on; if that does not help, remove the
  iBooster's power)
- **AND** every new label, hint, message and help text SHALL be present in both the English and the
  Ukrainian dictionary, the Ukrainian text calling the vehicle "багі"

### Requirement: Exact Steering Angle via Web Interface
The web portal SHALL provide, in the steering calibration card next to Jog / Nudge, a numeric "Target angle, °" input (step 0.1°, bounded by the captured Left / Right limits) with a "Go" button and a "0°" button. They SHALL send the WebSocket command `steer_angle` with `value` = the target angle in degrees (float, + = right); the browser SHALL NOT convert it to percent. The firmware SHALL convert the angle to 0.1° units, clamp it to the captured limits and the ±550° safe range, and move through the same closed-loop command path as `set_steering`. The steering jog speed slider SHALL span the firmware's jog duty range (80–255, default 120 = `STEER_JOG_DUTY`).

#### Scenario: Angle command accepted
- **WHEN** web control is active, `steer_mode` is `position`, the limits are captured, the VESC link is up and the USB diagnostics lock is off
- **AND** the operator enters 12.3 and presses Go
- **THEN** the firmware SHALL drive the wheels to 12.3° (clamped to the captured limits) and reply with a success response
- **AND** the `steering_pct` telemetry SHALL keep reporting the measured position as before

#### Scenario: Angle command refused
- **WHEN** `steer_angle` arrives while MAVLink has control, the USB diagnostics console holds the steering, the sensor is unhealthy, the steering is not calibrated or the value is not a finite number
- **THEN** the firmware SHALL NOT move the steering and SHALL reply with an error response in the same style as `set_steering` ("MAVLink control active", "held by the USB diagnostics console", "no steering sensor — use Jog/Nudge", "not calibrated or sensor fault", "Invalid steering angle")

#### Scenario: Angle controls locked like the percent slider
- **WHEN** web control is not active, or `steer_mode` is not `position`
- **THEN** the angle input, Go and 0° SHALL be disabled
- **AND** while `steer_mode` is not `position` the same lock hint as the percent slider SHALL be shown under them

### Requirement: Steering Park Correction Configuration via Web Interface
The web portal SHALL provide a card "Доводка центру керма" / "Steering park correction", placed right after the "Steering Calibration" card, to switch the park correction on or off, set the three ladder rungs, the done tolerance and the maximum pulses, and show the last parking result. The commands SHALL be routed through `WebPortal::WebCommand` → `VehicleController::processWebCommand`, SHALL be accepted regardless of the active input source, and SHALL persist before applying.

#### Scenario: Toggle the correction
- **WHEN** the operator presses the enable toggle
- **THEN** a `set_steer_park_enabled` command with a boolean value SHALL be sent
- **AND** the reply SHALL be "Park correction enabled" or "Park correction disabled", and the button state SHALL follow telemetry (no optimistic update)

#### Scenario: Set a rung
- **WHEN** the operator saves rung N with duty D and length T ms
- **THEN** a `set_steer_park_rung` command with `value` N (1–3) and `strValue` "D,T" SHALL be sent
- **AND** a valid rung SHALL be answered "Park rung N set to D×T"
- **AND** a duty outside 40–150 or a length outside 40–200 ms SHALL be refused with "Park rung out of range (duty 40-150, 40-200 ms)"
- **AND** a rung that would make the ladder decrease SHALL be refused with "Park ladder must not decrease (rung N)"

#### Scenario: Set the done tolerance and the maximum pulses
- **WHEN** the operator saves a done tolerance in degrees or a maximum pulse count
- **THEN** `set_steer_park_tol` (rounded to 0.1°) or `set_steer_park_max` (whole number) SHALL be sent
- **AND** the replies SHALL be "Park tolerance set to X°" / "Park max pulses set to N", or "Park tolerance out of range (0.1-0.5°)" / "Park max pulses out of range (1-10)"
- **AND** an NVS failure on any park command SHALL be answered "Failed to save the park correction setting"

#### Scenario: Card fills from telemetry and validates locally
- **WHEN** telemetry arrives and an input is not being edited
- **THEN** the card SHALL show the stored values from telemetry
- **AND** it SHALL refuse out-of-range or decreasing values locally before sending

#### Scenario: Last-result line
- **WHEN** telemetry reports the last parking result
- **THEN** the card SHALL show, in uk / en, "Останнє паркування: 3 імпульси, залишок 0.15°, останній 85×90" / "Last parking: 3 pulses, residual 0.15°, last 85×90" for done, "Здалось на 0.6° після 5 імпульсів" / "Gave up at 0.6° after 5 pulses" for gave up, "Скасовано рухом стіка" / "Cancelled by stick movement" for cancelled and "ще не було" / "none yet" for none
- **AND** the card help SHALL explain that the first rung should be lowered if a pulse overshoots and the rungs raised if the correction gives up

### Requirement: Web Gear Selection Initialises the Transmission
The web `set_gear` command SHALL be accepted whether or not the engine is running (it is needed
for gear calibration with the engine off), and SHALL never start a shift from an uninitialised
transmission.

#### Scenario: Gear request before the transmission is initialised
- **WHEN** a `set_gear` command with `"R"`, `"N"`, `"H"` or `"L"` is received and the transmission
  is not initialised
- **THEN** the system SHALL first run the transmission initialisation (physical sensor, else valid
  NVS state, else the initialisation step into NEUTRAL)
- **AND** after an initialisation from the sensor or NVS the gear change SHALL start from the
  initialised gear and servo position, with the usual "Moving to <gear> gear" reply

#### Scenario: Gear unknown
- **WHEN** a `set_gear` command is received, the transmission is not initialised, the physical gear
  reads `GEAR_UNKNOWN` and NVS holds no valid state
- **THEN** the initialisation step into NEUTRAL SHALL start, and the requested gear SHALL be queued
  as during any active step, with the usual "Moving to <gear> gear" reply
- **AND** the requested gear SHALL be shifted to after the initialisation step completes
- **AND** no "gear unknown" refusal SHALL be sent

#### Scenario: Engine running is not required on the web
- **WHEN** a `set_gear` command is received with the engine stopped
- **THEN** it SHALL be processed as above; only the MAVLink gear path SHALL require the engine to
  be running

### Requirement: Gear-Change Boost Enable via Web Interface
The web portal SHALL let the operator switch the gear-change RPM boost on or off per vehicle
without a reflash, from a toggle in the "Gear Position Defaults" card next to the "RPM Boost
Target" row, using the `set_boost_enabled` WebSocket command.

#### Scenario: Switch the boost off or on
- **WHEN** the operator toggles "Перегазовка при перемиканні" / "Gear-change RPM boost"
- **THEN** a `set_boost_enabled` WebSocket command carrying a boolean value SHALL be sent
- **AND** the system SHALL persist the value to NVS `boost/enabled` first and apply it only after
  the write succeeded
- **AND** it SHALL respond with an English acknowledgement naming the new state ("Gear boost
  enabled" / "Gear boost disabled"), shown in the card's status line
- **AND** the command SHALL be accepted regardless of the active input source, like `set_boost_rpm`

#### Scenario: Persisting fails
- **WHEN** a `set_boost_enabled` command is received and the NVS write fails
- **THEN** the system SHALL respond with an English error and the switch state in use SHALL be
  left unchanged

#### Scenario: The toggle follows the stored value
- **WHEN** the portal renders a telemetry frame carrying `boost_enabled`
- **THEN** the toggle SHALL show that state rather than the last click

#### Scenario: Target RPM stays editable while disabled
- **WHEN** the boost is switched off
- **THEN** the "RPM Boost Target" input and its Save button SHALL remain enabled

#### Scenario: Labels and help
- **WHEN** the card is shown
- **THEN** the card help (ⓘ) SHALL include one sentence explaining that the switch turns the
  RPM blip on gear changes on or off, that with it off the throttle is still held at idle during
  the shift, and that the manual boost test is not affected
- **AND** the toggle label and help sentence SHALL be present in both the English and the
  Ukrainian dictionary

### Requirement: Speed-Limiter Ceiling Rate Configuration via Web Interface
The web portal SHALL allow the operator to set the speed-limiter throttle rate (ceiling slew)
without a reflash, from a number input in the "Обмеження швидкості та кермо" / "Speed limit and
steering" card, following the same command pattern as `set_speed_limit_floor`.

#### Scenario: Set the rate from the portal
- **WHEN** the operator enters a rate in %/s and saves it
- **THEN** a `set_speed_limit_slew` WebSocket command carrying that value SHALL be sent
- **AND** on success the system SHALL persist the value and respond with an acknowledgement naming
  the stored value in %/s, shown in the card's status line
- **AND** the command SHALL be accepted regardless of the active input source, like
  `set_speed_limit_floor`

#### Scenario: Reject an out-of-range rate
- **WHEN** a `set_speed_limit_slew` command carries a value that is not-a-number, below
  `SPEED_LIMIT_SLEW_MIN_PCT_S` or above `SPEED_LIMIT_SLEW_MAX_PCT_S`
- **THEN** the system SHALL respond with an error naming the accepted range (10–200 %/s)
- **AND** the stored rate SHALL be left unchanged
- **AND** the portal SHALL also refuse the value locally, before sending, with a translated message

#### Scenario: The input follows the stored value
- **WHEN** the portal renders a telemetry frame and the rate input is not being edited
- **THEN** the input SHALL show `speed_limit_slew`

#### Scenario: Hint and help explain the rate
- **WHEN** the card is shown
- **THEN** a one-line hint under the input SHALL say that a lower value closes and returns the
  throttle more gently and that 80 is the previous behaviour
- **AND** the card help (ⓘ) SHALL describe the setting and its range
- **AND** every new label, hint, message and help text SHALL be present in both the English and
  the Ukrainian dictionary

### Requirement: Speed Governor Configuration via Web Interface
The Calibration section SHALL contain a card "🎯 Регулятор швидкості" / "🎯 Speed governor",
placed right after the "Обмеження швидкості та кермо" / "Speed limit and steering" card, holding the
governor switch and its settings (see "Speed Governor Settings"). The settings SHALL NOT be placed
in any Tests-section card. Every command SHALL be accepted regardless of the active input source,
like `set_speed_limit_slew`.

#### Scenario: Toggle the governor
- **WHEN** the operator presses the "Регулятор швидкості" / "Speed governor" button
- **THEN** a `set_gov_enabled` command carrying the opposite of the reported `gov_en` SHALL be sent
- **AND** on success the system SHALL persist the value and reply "Speed governor ON" or "Speed
  governor OFF"; the button SHALL show the state from telemetry only (no optimistic update), and
  `--` while unknown

#### Scenario: Set a tuning value with a slider
- **WHEN** the operator releases the Kp, Ki, acceleration, deceleration or start throttle limit
  slider, or taps its "−" / "+" step button
- **THEN** the page SHALL send ONE `set_gov_kp`, `set_gov_ki`, `set_gov_acc`, `set_gov_dec` or
  `set_gov_launch` with the value in firmware units (% per m/s, %/s per m/s, m/s², m/s², %); nothing
  SHALL be sent while the slider is being dragged
- **AND** each row SHALL show its label, the current value (with its unit for acceleration,
  deceleration and the start throttle limit; decimal comma in Ukrainian), a slider with the range
  ends written under its two ends, and a "−" and a "+" button that move the value one step
- **AND** the sliders SHALL span Kp 0.2–10 step 0.1, Ki 0–5 step 0.1, acceleration 0.3–3.0 m/s²
  step 0.1, deceleration 0.5–5.0 m/s² step 0.1 and the start throttle limit 1–40 % step 0.5, so the
  page cannot produce a value outside the range
- **AND** on success the reply SHALL name the stored value ("Governor Kp set to 1.50", …), Kp and Ki
  with two decimals, the others with one
- **AND** a NaN or out-of-range value SHALL be answered with an error naming the range and SHALL
  leave the stored value unchanged

#### Scenario: Sliders follow the stored values
- **WHEN** a telemetry frame is rendered
- **THEN** each slider and its value SHALL show its `gov_*` value, except a slider that is being
  dragged or whose sent value telemetry has not yet confirmed (at most 3 s); a stored value off the
  slider's step grid SHALL be shown as stored in the value text
- **AND** before telemetry carries the `gov_*` values the sliders and step buttons SHALL be disabled
  and show `--`

#### Scenario: Refused or unsent value
- **WHEN** the firmware refuses a governor value, or the page has no connection when a slider is
  released or a step button tapped, or the connection drops before the value is confirmed
- **THEN** the slider and its value SHALL return at once to the value in use from telemetry, and
  the card's status line SHALL show the error (or "not sent: no connection")

#### Scenario: Hints and help
- **WHEN** the card is shown
- **THEN** the acceleration and deceleration rows SHALL show their km/h-per-second equivalent,
  updated live while the slider is dragged, the
  card SHALL say that the throttle input becomes a speed from 0 to the speed limit, that the
  governor never brakes, and that without a speed signal the throttle is direct (full stick = full
  throttle)
- **AND** the card SHALL recommend, as advice and not as an interlock, tuning at the 10 km/h limit
  first and driving the low limits (10 and 20 km/h) in L on the buggy
- **AND** the help (ⓘ) SHALL describe each setting, its range, the field tuning order (what to
  lower when the speed hunts, what to raise when it is sluggish), the throttle-resolution limit
  and the autopilot-mode limitation
- **AND** the switch and each of the five setting rows SHALL carry its own small help (ⓘ) icon beside
  its label, with a finger-sized tap area, opening a help for that one setting in the same shape:
  what it is in one plain sentence, what the vehicle does when the value goes up ("Більше →" /
  "More →") and down ("Менше →" / "Less →"), the symptom that calls for changing it with the
  direction and step, and for Kp and Ki the rule Ki = Kp / 3
- **AND** the card and the help SHALL NOT state a default value as a number, because the defaults
  differ per vehicle while the page is shared; the sliders show the values in use
- **AND** every new label, hint, message and help text SHALL exist in the English and the Ukrainian
  dictionary (the buggy is "багі" in Ukrainian)

#### Scenario: Throttle rate label covers both
- **WHEN** the "Speed limit and steering" card is shown
- **THEN** the `thr_slew` row SHALL be labelled "Плавність газу (обмежувач і регулятор)" /
  "Throttle rate (limiter and governor)", with the command `set_speed_limit_slew` and key `thr_slew`
  unchanged

#### Scenario: Web throttle shows the commanded speed
- **WHEN** the governor is ACTIVE and the web throttle slider is shown
- **THEN** the slider value SHALL be followed by the setpoint in km/h from `gov_sp`

### Requirement: Pre-Crank Delay Configuration via Web Interface
The web portal SHALL allow the operator to set the pre-crank dwell without a reflash, from a slider
"Затримка стартера" / "Pre-crank delay" (1–8 s, step 0.5 s) in its own card "🚀 Запуск двигуна" / "🚀 Engine
start" in the Calibration section ("Калібрування"), next to the other persisted settings, and not
in the Tests section. The command SHALL be
routed through `WebPortal::WebCommand` → `VehicleController::processWebCommand`, SHALL be accepted
regardless of the active input source, and SHALL persist before applying.

#### Scenario: The setting lives in the Calibration section
- **WHEN** the operator opens the Calibration section
- **THEN** the "Engine start" card SHALL show the delay row (label, slider with its value on the right,
  hint and its own reply line; no Save button) with its own help button (ⓘ)
- **AND** the "Vehicle Ignition & Lighting" card in the Tests section SHALL hold only the ignition,
  light, wheel-lock and boost-rail controls, without the delay row

#### Scenario: Set the delay from the portal
- **WHEN** the operator moves the slider (seconds, min 1, max 8, step 0.5) and releases it
- **THEN** exactly one `set_crank_dwell_ms` WebSocket command carrying the value × 1000, rounded to
  a whole ms, SHALL be sent on release, and none while dragging (each command is an NVS write)
- **AND** while dragging, the value label SHALL follow the thumb
- **AND** the firmware SHALL round it to a whole ms, validate 1000–8000, persist it, apply it, and
  respond "Pre-crank delay set to N ms", shown in the row's status line

#### Scenario: Reject an out-of-range delay
- **WHEN** a `set_crank_dwell_ms` command carries a value that is not-a-number, below 1000 or above
  8000
- **THEN** the system SHALL respond "Pre-crank delay out of range (1000-8000 ms)"
- **AND** the stored delay SHALL be left unchanged
- **AND** the portal cannot produce such a value: the slider is bounded to 1–8 s

#### Scenario: Save failure
- **WHEN** the NVS write fails
- **THEN** the system SHALL respond "Failed to save the pre-crank delay" and keep the delay in use
  unchanged

#### Scenario: The slider follows the stored value
- **WHEN** the portal renders a telemetry frame and the operator is not holding the slider
- **THEN** the slider SHALL move to `crank_dwell_ms` / 1000 (the nearest 0.5 s step for a value off
  the grid) and the value label SHALL show the stored value itself in seconds with one decimal
  ("3,0 с" / "3.0 s" on a unit without a stored value; "1,3 с" for 1300 ms)
- **AND** while the operator holds the slider, telemetry SHALL NOT move the thumb

#### Scenario: Hint, help and translations
- **WHEN** the row is shown
- **THEN** a one-line hint SHALL say that the ignition is on for the set time before the starter
  turns on an RC or GCS auto-start, and that the START button in the Tests section has no delay
- **AND** the "Engine start" card help (ⓘ) SHALL explain that the delay lets the ECU and the fuel pump get ready
  and that a longer value is the first thing to try when the engine does not start from the
  switch
- **AND** every new label, hint, message and help text SHALL be present in both the English and the
  Ukrainian dictionary

### Requirement: Starter Time Limit Configuration via Web Interface
The web portal SHALL allow the operator to set the starter time limit without a reflash, from a
slider "Макс. час роботи стартера" / "Max starter time" (2–10 s, step 0.5 s) in the "🚀 Запуск
двигуна" / "🚀 Engine start" card of the Calibration section, under the pre-crank delay, and not in
the Tests section. The command SHALL be routed through `WebPortal::WebCommand` →
`VehicleController::processWebCommand`, SHALL be accepted regardless of the active input source,
and SHALL persist before applying.

#### Scenario: The setting lives in the Engine start card
- **WHEN** the operator opens the Calibration section
- **THEN** the "Engine start" card SHALL show, under the pre-crank delay row, the starter time row
  (label, slider with its value on the right, hint and its own reply line; no Save button and no
  caution line — owner decision 2026-11-17)
- **AND** the card's help button (ⓘ) SHALL show the pre-crank delay help and the starter time help

#### Scenario: Set the limit from the portal
- **WHEN** the operator moves the slider (seconds, min 2, max 10, step 0.5) and releases it
- **THEN** exactly one `set_crank_max_ms` WebSocket command carrying the value × 1000, rounded to a
  whole ms, SHALL be sent on release, and none while dragging (each command is an NVS write)
- **AND** while dragging, the value label SHALL follow the thumb
- **AND** the firmware SHALL round it to a whole ms, validate 2000–10000, persist it, apply it from
  the next start attempt, and respond "Starter time limit set to N ms", shown in the row's status
  line

#### Scenario: Reject an out-of-range limit
- **WHEN** a `set_crank_max_ms` command carries a value that is not-a-number, below 2000 or above
  10000
- **THEN** the system SHALL respond "Starter time limit out of range (2000-10000 ms)"
- **AND** the stored limit SHALL be left unchanged
- **AND** the portal cannot produce such a value: the slider is bounded to 2–10 s

#### Scenario: Save failure
- **WHEN** the NVS write fails
- **THEN** the system SHALL respond "Failed to save the starter time limit" and keep the limit in
  use unchanged

#### Scenario: The slider follows the stored value
- **WHEN** the portal renders a telemetry frame and the operator is not holding the slider
- **THEN** the slider SHALL move to `crank_max_ms` / 1000 (the nearest 0.5 s step for a value off
  the grid) and the value label SHALL show the stored value in seconds with one decimal ("5,0 с" /
  "5.0 s" on a unit without a stored value)
- **AND** while the operator holds the slider, telemetry SHALL NOT move the thumb

#### Scenario: No caution line at any value
- **WHEN** the value shown by the slider is above 5 s
- **THEN** no caution or warning line SHALL be shown in the row (owner decision 2026-11-17); the
  risk of long cranking is explained in the help only

#### Scenario: Hint, help and translations
- **WHEN** the row is shown
- **THEN** a one-line hint SHALL say that the starter runs at most the set time per attempt, stops
  earlier once the engine runs, and that a change applies from the next attempt
- **AND** the help SHALL explain that the limit applies to the RC switch, the ground station and
  the START button, that the engine-running RPM releases the starter earlier, and that a too-long
  value risks starter heat, battery drain and cranking a running engine for the whole limit when
  the RPM reads low; 2–10 s, default 5 s
- **AND** every new label, hint, message and help text SHALL be present in both the English and the
  Ukrainian dictionary

### Requirement: Two-Press Confirmation for Destructive Web Actions
The web interface SHALL NOT use native browser dialogs (`alert()`, `confirm()`, `prompt()`): they
are suppressed in the phone's captive-portal sign-in webview and in Chrome after "prevent this
page from creating additional dialogs", where `confirm()` returns false and the action silently
does nothing. The actions "Set sensor zero" (steering calibration card), "Reset to defaults" (gear
codes card), "Clear" (event journal card) and "Upload Firmware" (firmware update card) SHALL
instead be confirmed by a second press of the same button, through one shared helper.

| Action | Armed button label (uk / en) | Status-line warning (uk / en) |
|---|---|---|
| Set sensor zero | Підтвердити нуль / Confirm zero | Це положення стане центром. Межі буде стерто. / This position becomes the center. The limits will be erased. |
| Gear codes reset | Підтвердити скидання / Confirm reset | Відновити типові коди передач? / Restore the default gear codes? |
| Journal clear | Підтвердити видалення / Confirm delete | Журнал буде видалено, лічильник запусків лишиться. / The journal will be deleted; the boot counter is kept. |
| Firmware upload | Підтвердити завантаження / Confirm upload | Авто перейде в безпечний стан і перезавантажиться. / The vehicle will enter safe state and reboot. |

#### Scenario: First press arms the button
- **WHEN** the operator presses one of these buttons and its existing pre-checks pass (WebSocket
  open for "Set sensor zero", a file selected for "Upload Firmware")
- **THEN** nothing SHALL be sent to the firmware
- **AND** the button label SHALL change to the armed label and the button SHALL be highlighted with
  the theme's warning colour
- **AND** the card's status line SHALL show the warning in the warning colour

#### Scenario: Second press within 5 s runs the action
- **WHEN** the operator presses the same armed button again within 5 s
- **THEN** the original label SHALL be restored, the warning cleared, and the action SHALL run
  exactly as before (the same command or request is sent)

#### Scenario: Arming expires after 5 s
- **WHEN** 5 s pass without a second press
- **THEN** the original label SHALL be restored and the highlight removed
- **AND** the warning SHALL be cleared only if the status line still shows it; a newer message SHALL
  be left in place

#### Scenario: Buttons arm independently
- **WHEN** one button is armed and the operator presses another of these buttons
- **THEN** the second press SHALL arm that other button and SHALL NOT run either action

#### Scenario: Language switch while armed
- **WHEN** the UI language is switched while a button is armed
- **THEN** the armed label and a warning still on screen SHALL be shown in the new language
- **AND** on the second press or on expiry the original label SHALL be restored in the new language

#### Scenario: No native dialogs remain
- **WHEN** the served page is searched for `alert(`, `confirm(` and `prompt(` calls
- **THEN** none SHALL be found

### Requirement: Tacho Calibration via Web Interface
The web console SHALL offer a "Оберти (TACHO)" / "Tacho (RPM) calibration" card in the Calibration
section, for calibration only: it SHALL show the live tacho frequency, the ppr in effect, the
tacho-computed RPM and the effective `rpm_source`, and SHALL let the operator set the
pulses-per-revolution from a reference RPM, select it manually or reset it. Command plumbing SHALL
follow the `cal_bat_v` / `reset_bat_v_cal` path (`WebPortal::WebCommand` →
`VehicleController::processWebCommand`), and every command SHALL be accepted regardless of the
active input source.

#### Scenario: Live readout
- **WHEN** telemetry arrives
- **THEN** the card SHALL show `tacho_hz` (one decimal), `tacho_ppr`, `tacho_rpm` and `rpm_source`
- **AND** when `tacho_hz` is 0 it SHALL show "немає імпульсів" / "no pulses"
- **AND** a one-line hint SHALL say the reference comes from the dash, or from the crank sensor:
  "RPM = crank Hz × 60 / 23"

#### Scenario: Calibrate from a reference RPM
- **WHEN** the operator enters "Еталонні оберти" / "Reference RPM" and presses "Калібрувати" /
  "Calibrate"
- **THEN** a `cal_tacho_ppr` command SHALL be sent with `value` = the reference RPM
- **AND** the firmware SHALL compute `raw = Hz × 60 / reference` from the CURRENT averaged frequency
  and SNAP it to the nearest allowed value in {0.5, 1, 2, 3, 4}
- **AND** on acceptance SHALL persist and apply the snapped ppr and reply in the form
  "Tacho: 26.1 Hz × 60 / 1550 = 1.01 → ppr 1"

#### Scenario: Refuse an unusable calibration
- **WHEN** `cal_tacho_ppr` is received and no pulses are present (tacho timed out), or the reference
  is outside 300–8000 RPM, or `raw` differs from the nearest allowed value by more than ±25 % of
  that value, or the NVS write fails
- **THEN** the firmware SHALL keep the previous ppr and reply with a message starting "Tacho:" that
  states the reason (and the raw ratio, where computed)

#### Scenario: Set ppr manually
- **WHEN** the operator picks a ppr from the select and confirms
- **THEN** a `set_tacho_ppr` command SHALL be sent with `value` = the chosen ppr
- **AND** the firmware SHALL accept only a value in {0.5, 1, 2, 3, 4}, persist and apply it, and
  reply "Tacho: ppr set to N"; any other value SHALL be refused with a "Tacho:" message

#### Scenario: Reset ppr
- **WHEN** the operator presses "Скинути" / "Reset"
- **THEN** a `reset_tacho_ppr` command SHALL be sent, and the firmware SHALL remove the stored `ppr`
  key, apply 1.0 and reply "Tacho: ppr reset to 1"
- **AND** the tacho SHALL stay fitted until the next reboot if pulses were seen this boot

#### Scenario: Reply shown in the card
- **WHEN** a command reply whose message starts with "Tacho" arrives
- **THEN** it SHALL be shown in the tacho card's status line, green on success and red on refusal

### Requirement: Headlight Washer Control via Web Interface
The Tests section card "Vehicle Ignition & Lighting" SHALL hold a "Омити фари" / "Wash headlights"
button under the front-wheel lock button, sending the WebSocket command `{"cmd":"wash_headlights"}`
(no value). The command SHALL be handled in `VehicleController::processWebCommand()` through the
queued web-command path into the `RelayController` wash request, and SHALL NOT be gated by the input
source (like `set_light` and `set_wheel_lock`). Replies:
- success: "Headlight washer ON for N.N s" (a restart: "Headlight washer restarted for N.N s");
- refusals: "Headlight washer refused - washer not fitted - enable it in Calibration", "Headlight
  washer refused - ignition is OFF", "Headlight washer refused - engine start in
  progress", "Headlight washer refused - relay board unavailable".

There SHALL be no web stop button: the pulse ends by itself (at most 20 s) and every ignition OFF
ends it.

#### Scenario: Wash from the web
- **WHEN** the operator presses the button with the ignition `ACC` and the pulse length 3000 ms
- **THEN** `wash_headlights` SHALL be sent, the reply "Headlight washer ON for 3.0 s" SHALL be shown
  under the button and Relay_8 SHALL be energized for 3 s

#### Scenario: Refusal text with the ignition OFF
- **WHEN** the operator presses the button with the ignition `OFF`
- **THEN** the reply "Headlight washer refused - ignition is OFF" SHALL be shown under the button in
  the error colour and nothing SHALL switch

#### Scenario: Button shows the running pulse
- **WHEN** telemetry reports `washer_on` true
- **THEN** the button SHALL be highlighted and show the remaining time from `washer_left_ms`
  ("2,1 с" / "2.1 s"); it SHALL return to normal when `washer_on` is false
- **AND** pressing it again while it runs SHALL restart the pulse

#### Scenario: Button while the washer is not fitted
- **WHEN** telemetry reports `washer_fitted` false (or the key is absent)
- **THEN** the button SHALL be disabled and greyed with the hint "Омивач не ввімкнено — Калібрування →
  «Омивач фар»" / "Washer not enabled — Calibration → Headlight washer"
- **AND** a `wash_headlights` command sent anyway (e.g. from a script) SHALL get the reply "Headlight
  washer refused - washer not fitted - enable it in Calibration" and no journal line

#### Scenario: Hint while the ignition is OFF
- **WHEN** the ignition state in telemetry is `OFF`
- **THEN** a muted hint "Працює лише з увімкненим запалюванням" / "Works only with the ignition on"
  SHALL be shown under the button, and the button SHALL stay clickable while the WebSocket is
  connected so the firmware's refusal text is shown

### Requirement: Headlight Washer Pulse Length Configuration via Web Interface
The Calibration section SHALL contain a card "💦 Омивач фар" / "💦 Headlight washer" (directly after
the "Engine start" card). At the top of the card a toggle "Омивач встановлено" / "Washer fitted"
SHALL send `{"cmd":"set_washer_fitted","value":<true|false>}` (any input source, persisted first and
applied at once, no reboot; replies "Headlight washer fitted: ON" / "Headlight washer fitted: OFF" /
"Failed to save the washer fitted setting"); like the gear-boost and speed-governor switches its
displayed state SHALL be taken from the telemetry `washer_fitted`, not from the click. Below it, a
slider "Тривалість омивання" / "Wash duration": seconds 2–20, step
0.5, value shown on the right ("3,0 с" / "3.0 s"). Releasing the slider SHALL send exactly one
`{"cmd":"set_washer_pulse_ms","value":<round(seconds × 1000)>}`; nothing SHALL be sent while it is
dragged, and telemetry SHALL NOT move the thumb while it is held. The firmware SHALL round the value
to a whole ms, refuse `NaN` and values outside 2000–20000 ms, persist first and then apply, and
SHALL accept the command from any input source. The slider SHALL stay editable while the washer is
not fitted (the length is kept for later); the card SHALL then show a muted note "Омивач вимкнено —
тривалість не діє" / "Washer off — duration not in use". Replies: "Washer pulse set to N ms", "Washer pulse
out of range (2000-20000 ms)", "Failed to save the washer pulse". The card SHALL have its own reply
line, a hint line and an ⓘ help entry `washer_help` (uk + en) explaining: the fitted switch (off by default after the update; turn it on only on a vehicle with
the pump; off hides the function from the ground station; the relay test works either way), what
Relay_8 drives, that
one press gives one pulse of this length and a new press restarts it, that it works only with the
ignition on (ACC or engine running) and never during an engine start, that ignition OFF stops it,
the range 2–20 s and the default 3 s, and that a long pulse empties the washer reservoir and loads
the battery. The setting SHALL NOT be placed in a Tests-section card.

#### Scenario: Set the pulse length
- **WHEN** the operator releases the slider at 7.5
- **THEN** `set_washer_pulse_ms` with value 7500 SHALL be sent once and the reply "Washer pulse set to
  7500 ms" SHALL be shown in the card
- **AND** after a reboot the slider SHALL read 7.5 s

#### Scenario: Enable the washer from the card
- **WHEN** the operator turns "Washer fitted" on
- **THEN** `set_washer_fitted` true SHALL be sent, the toggle SHALL show on once telemetry reports
  `washer_fitted` true, and the Tests button SHALL become active

#### Scenario: Out-of-range value from a script
- **WHEN** `set_washer_pulse_ms` arrives with 1999, 20001 or `NaN`
- **THEN** the reply SHALL be "Washer pulse out of range (2000-20000 ms)" and nothing SHALL be stored

#### Scenario: Older firmware
- **WHEN** telemetry carries no `washer_pulse_ms` key
- **THEN** the slider SHALL keep 3 s and the card SHALL stay usable without errors

