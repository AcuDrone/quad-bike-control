## RENAMED Requirements
- FROM: `### Requirement: Quad Bike Steering VESC on UART2`
- TO: `### Requirement: Steering VESC on UART2`

## MODIFIED Requirements

### Requirement: Steering VESC on UART2
On both vehicles — the quad bike (`master`) and the buggy (`aztec`, since this change) — the steering
VESC SHALL be driven over UART2 on connector X6 (GPIO4 TX → VESC RX on X6 pin 2, GPIO5 RX ← VESC TX
on X6 pin 3, via the BSS138 level shifters, 115200 baud). UART0 (GPIO43/44, Prog header X1) SHALL
carry no firmware function, no console and no runtime log output on either vehicle; on the quad bike
it stays connected to the CH9121T (R63/R64 fitted); on the buggy R63/R64 are removed and it reaches
only X1 (refitting them needs no firmware change).

#### Scenario: VESC link on X6
- **WHEN** the firmware starts on either build
- **THEN** the VESC driver SHALL open `UART_NUM_2` on GPIO5 (RX) / GPIO4 (TX)
- **AND** a valid `COMM_GET_VALUES` reply SHALL set the steering driver healthy

#### Scenario: No log output on UART0
- **WHEN** an ESP-IDF component or the Arduino core logs at runtime
- **THEN** the output SHALL go to the USB-CDC console only, never to UART0

#### Scenario: Buggy harness not yet moved
- **WHEN** this firmware runs on a buggy whose VESC is still wired to X1
- **THEN** no `COMM_GET_VALUES` reply SHALL arrive, the steering driver SHALL stay link-down and every
  steering command SHALL be rejected (see `vehicle-actuators` "VESC Fault Monitoring and
  Communication Failsafe")
- **AND** the firmware SHALL NOT fall back to UART0

### Requirement: GCS Handbrake Command
On builds with the parking brake (`aztec`, parking-brake driver on X7 initialised at boot,
capability bit5 set), a GCS handbrake command (`param1` 5) SHALL call `commandParkBrake(APPLY` for
`param2` 1 or `RELEASE` for `param2` 0`, ParkBrakeSource::GCS)` and SHALL add no interlock of its
own: it SHALL be accepted
in every input source, ignition state and fail-safe (never reason 3). The result SHALL be mapped:
`STARTED`, `STARTED_SPEED_UNKNOWN`, `REVERSING`, `ALREADY_RUNNING` → `MAV_RESULT_ACCEPTED`;
`REFUSED_MOVING` → `MAV_RESULT_TEMPORARILY_REJECTED` reason 4; `REFUSED_DRIVER`, `REFUSED_NVS` →
`MAV_RESULT_FAILED` (owner decision D-C). The existing parking-brake behaviour — apply speed limit,
drive-away release, throttle hold, `EFI_STATUS.pt_compensation` bits 2 and 3 — SHALL apply to a
GCS command exactly as to a web command and SHALL NOT change. The command SHALL be logged by the
existing `[PBRAKE] … accepted (gcs)` line.

On builds without the parking brake (`master`, which has no parking-brake driver) and on the buggy
when the parking-brake driver did not initialise at boot, capability bit5 SHALL be clear and a
handbrake command SHALL be answered `MAV_RESULT_UNSUPPORTED`.

#### Scenario: Apply at standstill
- **WHEN** the buggy is stopped and a GCS handbrake ON command arrives in fail-safe
- **THEN** the apply run SHALL start, the ACK SHALL be `ACCEPTED` and the log SHALL read
  `[PBRAKE] Apply accepted (gcs)`

#### Scenario: Apply while moving
- **WHEN** a GCS handbrake ON command arrives at 5 km/h
- **THEN** the ACK SHALL be `TEMPORARILY_REJECTED` with reason 4 and the actuator SHALL not move

#### Scenario: Save failure
- **WHEN** the moving state cannot be written to NVS for an apply
- **THEN** the ACK SHALL be `MAV_RESULT_FAILED`

#### Scenario: Quad bike
- **WHEN** the quad bike receives a handbrake command
- **THEN** the ACK SHALL be `MAV_RESULT_UNSUPPORTED` and no actuator SHALL be driven by it

### Requirement: Aztec Parking Brake Actuator
The aztec buggy SHALL drive its parking-brake actuator through its only `BTS7960Controller` on
connector X7: `PIN_PARK_BRAKE_LPWM` = GPIO6 (X7 pin 2) and `PIN_PARK_BRAKE_RPWM` = GPIO7 (X7 pin 3).
The actuator is self-locking and has built-in limit switches. The firmware has no position
feedback and SHALL end each movement by time.

A movement ("run") SHALL drive `PARK_BRAKE_DRIVE_DUTY` (255) in the commanded direction for the
configured travel time plus `PARK_BRAKE_TRAVEL_MARGIN_MS` (500 ms). It SHALL then stop the bridge
(both PWM 0) with no hold drive.

The park-brake state SHALL be one of `UNKNOWN`, `RELEASED`, `APPLIED`, `APPLYING` and `RELEASING`.
Commands SHALL enter through one source-agnostic function,
`VehicleController::commandParkBrake(request, source)`, which returns a result code. The web is
its only caller in this change, and a later GCS path SHALL be able to call it unchanged.

The park brake SHALL be applied only by an explicit operator command. It SHALL NOT be applied
automatically on RC or link loss, on fail-safe, on ignition off, at boot, or for any other reason.
The actuator's motor supply is on the permanent battery feed, so commands SHALL NOT be gated by
input source, ignition state or web control. They SHALL be refused
with "Park brake driver not available" only when the X7 driver failed to initialise.

The park brake SHALL be independent of the iBooster service brake: separate driver, state and
commands.

#### Scenario: Apply run
- **WHEN** an APPLY command is accepted while the state is `RELEASED`, `UNKNOWN` or `APPLIED`
- **THEN** the state SHALL become `APPLYING` and the bridge SHALL drive the apply direction at duty
  255
- **AND** after the travel time plus 500 ms the bridge SHALL be stopped and the state SHALL become
  `APPLIED`
- **AND** no PWM SHALL be applied to X7 while the state is `APPLIED`

#### Scenario: Release run
- **WHEN** a RELEASE command is accepted while the state is `APPLIED`, `UNKNOWN` or `RELEASED`
- **THEN** the state SHALL become `RELEASING`, the bridge SHALL drive the release direction at duty
  255 for the travel time plus 500 ms, then stop
- **AND** the state SHALL become `RELEASED`

#### Scenario: Release is always allowed
- **WHEN** a RELEASE command arrives at any vehicle speed, from any input source, with any ignition
  state, or during fail-safe
- **THEN** it SHALL be accepted, unless the X7 driver failed to initialise

#### Scenario: Repeated command during a run
- **WHEN** an APPLY arrives while `APPLYING`, or a RELEASE arrives while `RELEASING`
- **THEN** the run SHALL continue unchanged and its timer SHALL NOT be restarted
- **AND** the web reply SHALL be "Park brake already applying" or "Park brake already releasing"

#### Scenario: Opposite command during a run
- **WHEN** a RELEASE arrives while `APPLYING`, or an accepted APPLY arrives while `RELEASING`
- **THEN** the bridge SHALL be stopped and held at zero duty for `PARK_BRAKE_REVERSE_DWELL_MS`
  (200 ms)
- **AND** a full run (travel time plus 500 ms) SHALL then be driven in the new direction
- **AND** the state SHALL become the new moving state as soon as the command is accepted

#### Scenario: No automatic apply
- **WHEN** the MAVLink link is lost, the input source becomes FAILSAFE, the ignition is switched
  OFF, or the firmware boots
- **THEN** the park brake SHALL NOT be applied and the X7 bridge SHALL NOT be driven by that event

#### Scenario: Fail-safe does not interrupt a run
- **WHEN** the input source becomes FAILSAFE while a run is in progress
- **THEN** the run SHALL continue to its end and the state SHALL settle as for any run

#### Scenario: Service brake independent
- **WHEN** the park brake is commanded, running or settled
- **THEN** the iBooster service brake target, rod control, unit state and telemetry SHALL be unaffected
- **AND** a service brake command SHALL NOT change the park-brake state, except through the
  requirement Parking Brake Release by Service-Brake Press

#### Scenario: Driver unavailable
- **WHEN** the X7 `BTS7960Controller::begin()` failed at boot and any park-brake command arrives
- **THEN** it SHALL be refused with "Park brake driver not available" and the state SHALL NOT change

### Requirement: Parking Brake State Persistence
The park-brake state SHALL be persisted in the NVS namespace `"pbrake"`, key `state` (uint8:
0 unknown, 1 released, 2 applied, 3 applying, 4 releasing). It SHALL be written as the moving value
before a run drives the bridge, and as the settled value after the bridge stops.

At boot a stored 1 or 2 SHALL restore `RELEASED` or `APPLIED`. Any other stored value, including a
missing key, SHALL give `UNKNOWN`; it SHALL be logged and not rewritten. The firmware SHALL NOT
drive the actuator at boot.

#### Scenario: State survives a reboot
- **WHEN** the park brake was `APPLIED` and the board reboots
- **THEN** the state SHALL be `APPLIED` after boot and the X7 bridge SHALL stay at zero duty

#### Scenario: Power loss mid-run
- **WHEN** power is lost, the board resets or an OTA reboot happens during a run
- **THEN** the state after boot SHALL be `UNKNOWN`, not `APPLIED` or `RELEASED`

#### Scenario: First boot
- **WHEN** the namespace `"pbrake"` has no `state` key
- **THEN** the state SHALL be `UNKNOWN` until a run completes

#### Scenario: Save failure at run start
- **WHEN** writing the moving state fails as an APPLY starts
- **THEN** the APPLY SHALL be refused with "Failed to save the park brake state — apply refused" and
  the bridge SHALL NOT be driven
- **WHEN** writing the moving state fails as a RELEASE starts
- **THEN** the release SHALL run and the reply SHALL end with "(state not saved)"

### Requirement: Configurable Parking Brake Travel Time, Throttle Release Point and Direction
The parking-brake travel time, throttle release point and drive direction SHALL be persisted in the
NVS namespace `"pbrake"`:
- `travel_ms`: uint16, 1000–5000 ms, default 2000 ms;
- `thr_pass`: uint8, the throttle release point in % of `travel_ms`, 20–100, default 50;
- `invert`: uint8 0/1, default 0.

With `invert` = 0, APPLY SHALL drive RPWM (GPIO7, X7 pin 3) and RELEASE SHALL drive LPWM (GPIO6, X7
pin 2); `invert` =
1 SHALL swap them. A missing key SHALL read as the default. A stored out-of-range travel time
or release point SHALL be logged and ignored, and not rewritten. Changes SHALL be persisted first,
then applied. A new travel time SHALL take effect from the next run. A new release point SHALL take
effect from the next release run.

#### Scenario: Set the travel time
- **WHEN** a travel time of 3200 ms is set
- **THEN** it SHALL be persisted and the next run SHALL last 3700 ms
- **AND** a run already in progress SHALL keep its duration

#### Scenario: Travel time out of range
- **WHEN** a travel time below 1000 ms or above 5000 ms is set
- **THEN** it SHALL be refused and the value in use SHALL NOT change

#### Scenario: Set the throttle release point
- **WHEN** a release point of 70 % is set with a travel time of 2000 ms
- **THEN** it SHALL be persisted, and in the next release run the throttle SHALL be held for 1400 ms
  of the release drive

#### Scenario: Throttle release point out of range
- **WHEN** a release point below 20 % or above 100 % is set
- **THEN** it SHALL be refused and the value in use SHALL NOT change

#### Scenario: Invert the direction
- **WHEN** the direction setting is changed while no run is in progress
- **THEN** `invert` SHALL be persisted
- **AND** the state SHALL be set to and persisted as `UNKNOWN`

#### Scenario: Invert refused during a run
- **WHEN** the direction setting is changed while `APPLYING` or `RELEASING`
- **THEN** it SHALL be refused with "Park brake direction change refused: actuator moving"

