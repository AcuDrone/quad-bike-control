## ADDED Requirements

### Requirement: Remote Control Status Telemetry
The web telemetry SHALL report the remote-control input state, read-only, with no new setting:
- `rc_remote` — active remote: 0 none, 1 pulse remote (DS-650), 2 level remote (TX12);
- `rc_chancount` — the last accepted `RC_CHANNELS.chancount` (0 when never received);
- `rc_fresh` — `true` while `RC_CHANNELS` is fresh;
- `rc_rate` — measured `RC_CHANNELS` rate in Hz;
- `rc_age` — ms since the last accepted `RC_CHANNELS` sample;
- `ap_armed` — autopilot armed state: 1 armed, 0 disarmed, -1 unknown.

The web page SHALL show them as one status line in the existing "MAVLink Command Channels" card
("Remote: DS-650 / TX12 / none · n=<chancount> · <rate> Hz · <age> ms · armed: yes / no / ?"), in
English and Ukrainian, greyed while `rc_fresh` is false.

#### Scenario: DS-650 active
- **WHEN** the pulse remote is active and `RC_CHANNELS` arrives at 25 Hz
- **THEN** telemetry SHALL carry `rc_remote` 1, `rc_chancount` 6, `rc_fresh` true and `rc_rate` ≈ 25
- **AND** the card SHALL show "DS-650"

#### Scenario: Stream stale
- **WHEN** no `RC_CHANNELS` has been accepted for more than 500 ms
- **THEN** telemetry SHALL carry `rc_remote` 0 and `rc_fresh` false, and the line SHALL be greyed

## MODIFIED Requirements

### Requirement: Unassigned Servo Channel Labels
The web page's raw MAVLink channel rows (Ch1–Ch8, values from telemetry `mav_channels`, i.e.
`SERVO_OUTPUT_RAW`) SHALL name a function only for a channel the firmware maps to one. Only servo
channels 1 (steering) and 2 (throttle/brake) drive anything (see `mavlink-interface` "Servo Channel
to Vehicle Command Mapping"), so the rows of channels 3–8 SHALL show the raw value under the plain
labels "Ch3" … "Ch8" / "Кан3" … "Кан8" and SHALL NOT mention the gear, the ignition, the brake, the
light or the lock.

#### Scenario: Channel 7 row without a function
- **WHEN** the web page shows the MAVLink channel rows in English or in Ukrainian
- **THEN** the channel 7 row SHALL be labelled "Ch7" / "Кан7" and SHALL show `mav_channels[6]`
- **AND** no channel row SHALL be labelled with the lock

#### Scenario: Servo channels 3–8 without a function
- **WHEN** the web page shows the MAVLink channel rows in English or in Ukrainian
- **THEN** the rows for channels 3–8 SHALL be labelled "ChN" / "КанN" and SHALL show
  `mav_channels[N-1]`
- **AND** only the rows for channels 1 and 2 SHALL carry a function label (steering, throttle)
