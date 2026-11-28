## ADDED Requirements

### Requirement: RC Channels Stream Reception
The system SHALL receive the autopilot's `RC_CHANNELS` (#65) message as a second inbound stream,
separate from the `SERVO_OUTPUT_RAW` command stream, and SHALL use it only for the remote buttons
and switches (gear, ignition, arm, headlight). Steering and throttle/brake SHALL continue to come
from `SERVO_OUTPUT_RAW` only.

- `RC_CHANNELS` SHALL be accepted only from the learned autopilot's system and component id; before
  the autopilot is learned, and from any other sender, it SHALL be dropped.
- The system SHALL request it at `MAVLINK_RC_CHANNELS_RATE_HZ` (25 Hz) with `SET_MESSAGE_INTERVAL`
  for message id 65, sent together with the existing `REQUEST_DATA_STREAM`
  (`MAV_DATA_STREAM_RC_CHANNELS`) and `SERVO_OUTPUT_RAW` interval requests, and SHALL repeat the
  requests at most every `MAVLINK_STREAM_REREQUEST_MS` while the link is up and either the servo
  command rate is below `MAVLINK_STREAM_MIN_RATE_HZ` or the measured `RC_CHANNELS` rate is below
  `RC_CHANNELS_MIN_RATE_HZ`.
- `chan1_raw`..`chan18_raw` and `chancount` SHALL be stored **raw**, without clamping. A channel value
  outside `RC_CHANNEL_VALID_MIN_US`..`RC_CHANNEL_VALID_MAX_US` (880–2160 µs; including 0 and
  `UINT16_MAX`) SHALL be treated as **absent** by every consumer and SHALL never be decoded as a
  position.
- The stream SHALL have its own receipt time, sample counter (incremented once per accepted
  message) and measured rate. It SHALL be **fresh** while a sample was accepted within
  `RC_CHANNELS_TIMEOUT_MS` (500 ms). Its freshness SHALL NOT affect `isSignalValid()`, the input
  source or the fail-safe.

#### Scenario: RC_CHANNELS requested with the command stream
- **WHEN** the autopilot is learned and the link is up, and no `RC_CHANNELS` has arrived
- **THEN** the ESP32 SHALL send `SET_MESSAGE_INTERVAL` for message 65 with a 40 000 µs interval to
  the learned autopilot, together with the existing stream requests
- **AND** SHALL repeat them every `MAVLINK_STREAM_REREQUEST_MS` until both streams reach their
  minimum rates

#### Scenario: Raw values, absent outside the window
- **WHEN** an accepted `RC_CHANNELS` carries `chan3_raw` = 0, `chan9_raw` = 65535 and
  `chan4_raw` = 1000
- **THEN** CH3 and CH9 SHALL be reported as absent and CH4 as 1000 µs
- **AND** no consumer SHALL see 1100 µs for CH3

#### Scenario: Stale RC_CHANNELS leaves steering and throttle working
- **WHEN** `SERVO_OUTPUT_RAW` keeps arriving at 25 Hz and no `RC_CHANNELS` is accepted for 500 ms
- **THEN** the RC_CHANNELS stream SHALL be reported as not fresh
- **AND** `isSignalValid()` SHALL stay true and steering and throttle SHALL keep following
  `SERVO_OUTPUT_RAW`

#### Scenario: Foreign sender ignored
- **WHEN** an `RC_CHANNELS` message arrives from a system or component that is not the learned
  autopilot
- **THEN** the stored values, the counter and the freshness SHALL be unchanged

### Requirement: Active Remote Detection
The system SHALL classify the active remote from `RC_CHANNELS.chancount` with the single named
constant `RC_REMOTE_LEVEL_MIN_CHANCOUNT` (9): `chancount` 0 → **none**; 1 up to
`RC_REMOTE_LEVEL_MIN_CHANCOUNT − 1` → **pulse remote** (DS-650 through the PPM encoder, 6 channels);
`RC_REMOTE_LEVEL_MIN_CHANCOUNT` or more → **level remote** (TX12 over CRSF, 16 channels). The
classification SHALL be made per accepted sample. While `RC_CHANNELS` is not fresh the active remote
SHALL be reported as none.

#### Scenario: DS-650 classified as pulse remote
- **WHEN** an accepted `RC_CHANNELS` carries `chancount` = 6
- **THEN** the active remote SHALL be the pulse remote

#### Scenario: TX12 classified as level remote
- **WHEN** an accepted `RC_CHANNELS` carries `chancount` = 16
- **THEN** the active remote SHALL be the level remote

#### Scenario: No receiver
- **WHEN** an accepted `RC_CHANNELS` carries `chancount` = 0, or the stream is not fresh
- **THEN** the active remote SHALL be none and no button or switch SHALL act

### Requirement: Autopilot Armed State
The system SHALL derive the autopilot's armed state from the `base_mode` of the learned autopilot's
`HEARTBEAT` (`MAV_MODE_FLAG_SAFETY_ARMED`, 128), which it already stores. The state SHALL be known
only while the stored mode is trustworthy (received since initialisation and the link up); otherwise
consumers SHALL see it as unknown. The flight mode itself SHALL still be observed only.

#### Scenario: Armed flag set
- **WHEN** the learned autopilot's latest heartbeat has `base_mode` with bit 7 set and the link is up
- **THEN** the armed state SHALL be known and armed

#### Scenario: Link down
- **WHEN** no autopilot heartbeat has arrived for `MAVLINK_HEARTBEAT_TIMEOUT_MS`
- **THEN** the armed state SHALL be unknown

### Requirement: Outbound Autopilot Command with Acknowledgement Tracking
The system SHALL send `MAV_CMD_COMPONENT_ARM_DISARM` (400) to the learned autopilot when the vehicle
layer requests it, from `MAVLINK_SYSTEM_ID` / `MAVLINK_COMPONENT_ID` (1 / 25), as a `COMMAND_LONG`
with `param1` 1 (arm) or 0 (disarm), `param2` 0 and the other parameters 0. The force-arm magic
SHALL never be sent. The outcome SHALL be tracked through `COMMAND_ACK`:

- One command at a time: a request while one is outstanding SHALL be refused (reported to the caller,
  nothing sent).
- A `COMMAND_ACK` SHALL match only when its sender is the learned autopilot, `command` equals the
  outstanding command, and `target_system` / `target_component` are either 0 or exactly 1 / 25.
- `MAV_RESULT_ACCEPTED` SHALL end the command as accepted. `DENIED`, `TEMPORARILY_REJECTED`,
  `FAILED`, `UNSUPPORTED` and `CANCELLED` SHALL end it as rejected with that result and SHALL NOT be
  retried. `IN_PROGRESS` SHALL keep it outstanding, restarting the per-attempt timer, for at most
  `MAVLINK_AP_CMD_IN_PROGRESS_MAX_MS` (3000 ms) in total.
- No matching ACK within `MAVLINK_AP_CMD_ACK_TIMEOUT_MS` (500 ms) SHALL resend the command with
  `confirmation` incremented, up to `MAVLINK_AP_CMD_MAX_ATTEMPTS` (3) sends in total; after the last
  one, or when the link goes down while outstanding, it SHALL end as timed out.
- Every end SHALL be logged once on the `MAVLINK` debug feature with the request, the result and the
  number of sends, and SHALL be made available to the vehicle layer for the journal.
- The existing logging of the `SET_MESSAGE_INTERVAL` ACK SHALL be unchanged; the inbound command
  handling (strict addressing, `MAV_CMD_USER_1` / `MAV_CMD_USER_2`) SHALL be unchanged.

#### Scenario: Accepted on the first send
- **WHEN** an arm request is sent and the autopilot answers `COMMAND_ACK` 400 `ACCEPTED` within
  500 ms
- **THEN** the command SHALL end as accepted after one send
- **AND** one `[MAV] ARM_DISARM arm -> ACCEPTED tries=1` line SHALL be logged

#### Scenario: Rejected without retry
- **WHEN** the autopilot answers `DENIED` (e.g. a pre-arm check failed)
- **THEN** the command SHALL end as rejected and SHALL NOT be sent again

#### Scenario: Lost ACK retried
- **WHEN** no matching ACK arrives for 500 ms after the first and the second send, and the third
  send is answered `ACCEPTED`
- **THEN** the command SHALL end as accepted with three sends, the second and third carrying
  `confirmation` 1 and 2

#### Scenario: No answer at all
- **WHEN** none of the three sends is answered
- **THEN** the command SHALL end as timed out 1500 ms after the first send and SHALL NOT be resent

#### Scenario: Second request while outstanding
- **WHEN** a disarm request is made while an arm request is still outstanding
- **THEN** the second request SHALL be refused and nothing SHALL be sent for it

#### Scenario: ACK from another component ignored
- **WHEN** a `COMMAND_ACK` for command 400 arrives from a component that is not the learned
  autopilot
- **THEN** the outstanding command SHALL be unaffected

## MODIFIED Requirements

### Requirement: Servo Channel to Vehicle Command Mapping
The system SHALL map decoded servo-output channels to typed vehicle commands using a
compile-time `ServoChannelConfig` and the transport-neutral range constants in `Constants.h`.
Only steering and the combined throttle/brake SHALL be taken from `SERVO_OUTPUT_RAW`. Gear,
ignition, arm and headlight SHALL NOT be derived from any servo output: they come from the remote
buttons and switches in `RC_CHANNELS` (see "RC Channels Stream Reception", and `vehicle-systems`
"Pulse Remote Buttons" / "Level Remote Switches") and from the GCS commands. `ServoChannelConfig`
SHALL have no entry for servo 3, 4, 6 or 7, and there SHALL be no servo-based gear, ignition, light
or wheel-lock decoder (`getGear()`, `getIgnitionState()`, `getFrontLight()`, `getWheelLock()`).
The remote channel numbers SHALL be defined in a separate compile-time `RcChannelConfig`.

#### Scenario: Define servo channel assignments
- **WHEN** `ServoChannelConfig` is defined
- **THEN** the following function→servo-output indices are available:
  - STEERING = 1
  - THROTTLE = 2 (combined throttle/brake)
- **AND** servo channels 3–8 SHALL be unused; their raw values SHALL still be decoded and reported
  (web telemetry `mav_channels`) but SHALL drive nothing

#### Scenario: Define remote channel assignments
- **WHEN** `RcChannelConfig` is defined
- **THEN** the pulse-remote channels SHALL be gear 3, ignition 4, arm 5, headlight 6
- **AND** the level-remote channels SHALL be gear 9, ignition 10, headlight 12
- **AND** channel 11 SHALL have no entry (arm on the level remote is handled by the autopilot)

#### Scenario: Channel 7 drives nothing
- **WHEN** servo channel 7 carries any value, in band or out of band
- **THEN** no vehicle command SHALL be derived from it and no relay or actuator SHALL change because
  of it

#### Scenario: Map transmission, ignition, and light channels
- **WHEN** the vehicle layer needs the gear, ignition or headlight request of a remote
- **THEN** it SHALL read the raw `RC_CHANNELS` channel named in `RcChannelConfig` and decode it with
  the configured microsecond bands / threshold (`vehicle-systems` "Level Remote Switches") or as a
  button ("Pulse Remote Buttons")
- **AND** `MavlinkInterface` SHALL provide no servo-based `getGear()`, `getIgnitionState()` or
  `getFrontLight()`

#### Scenario: Servo outputs 3, 4 and 6 drive nothing
- **WHEN** `SERVO_OUTPUT_RAW` servo 3, 4, 6 or 7 changes, in band or out of band
- **THEN** no gear, ignition, headlight, lock or arm action SHALL follow from it

#### Scenario: Map steering channel to percentage
- **WHEN** `getSteering()` is called
- **THEN** the steering servo-output value is read and converted using bidirectional mapping
  (center = 0%, min = -100%, max = +100%)
- **AND** the steering deadband is applied around center

#### Scenario: Map throttle and brake from the combined channel
- **WHEN** `getThrottle()` is called
- **THEN** only the upper half (above center µs) of the throttle channel maps to 0–100%
- **AND** values at or below center return 0%
- **WHEN** `getBrake()` is called
- **THEN** only the lower half (below center µs) of the same channel maps to 0–100%
- **AND** values at or above center return 0%

### Requirement: MavlinkInterface Class API
The system SHALL provide a `MavlinkInterface` class exposing the typed steering / throttle / brake
command API previously provided by `SBusInput`, the signal-monitoring API, the raw `RC_CHANNELS`
accessors and the autopilot armed state, so the vehicle/actuator layer needs no mavlink types.

#### Scenario: Provide typed command accessors
- **WHEN** the application needs command data
- **THEN** `getSteering()` returns -100..+100 and `getThrottle()`/`getBrake()` return 0..100

#### Scenario: Provide remote channel accessors
- **WHEN** the application needs remote button or switch data
- **THEN** the interface SHALL provide the raw value of each `RC_CHANNELS` channel, the `chancount`,
  the sample counter, the freshness, the measured rate and the age of the last sample
- **AND** the autopilot armed state with its availability, and a request to arm or disarm with the
  outcome of the last request

#### Scenario: Provide link monitoring
- **WHEN** the application queries link status
- **THEN** `isSignalValid()`, `getSignalAge()`, and `getLinkQuality()` report command
  freshness, age in milliseconds, and link metrics (command rate, frames received, time
  since last heartbeat)

#### Scenario: Update in the main loop
- **WHEN** `update()` is called each loop iteration
- **THEN** inbound bytes are parsed, command / RC_CHANNELS / heartbeat timestamps are refreshed, the
  streams are requested if not yet active, the outstanding autopilot command is retried or timed
  out, and scheduled outbound telemetry is sent
