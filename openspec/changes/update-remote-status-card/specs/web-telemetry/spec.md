## MODIFIED Requirements

### Requirement: Remote Control Status Telemetry
The web telemetry SHALL report the remote-control input state, read-only, with no new setting:
- `rc_remote` — active remote: 0 none, 1 pulse remote (DS-650), 2 level remote (TX12);
- `rc_chancount` — the last accepted `RC_CHANNELS.chancount` (0 when never received);
- `rc_fresh` — `true` while `RC_CHANNELS` is fresh;
- `rc_rate` — measured `RC_CHANNELS` rate in Hz;
- `rc_age` — ms since the last accepted `RC_CHANNELS` sample;
- `ap_armed` — autopilot armed state: 1 armed, 0 disarmed, -1 unknown;
- `rc_ch` — an array of exactly 8 raw `RC_CHANNELS` values in µs, in the order CH3, CH4, CH5, CH6,
  CH9, CH10, CH11, CH12; a value outside `RC_CHANNEL_VALID_MIN_US`..`RC_CHANNEL_VALID_MAX_US`
  (880–2160 µs, including never received) SHALL be sent as 0 (absent). CH11 is display-only: the
  firmware SHALL NOT act on it.

The web page SHALL show them in the existing "MAVLink Command Channels" card, in English and
Ukrainian:
- a summary row "<DS-650 / TX12 / none> · <rate> Hz · armed: yes / no / ?" with
  "n=<chancount> · <age> ms" as visually secondary text, greyed while `rc_fresh` is false;
- the active remote's controls, named by function, each with its channel and raw µs as a small
  muted caption ("—" when absent):
  - pulse remote: four indicator lamps Gear (CH3), Ignition (CH4), Arm (CH5), Headlight (CH6), lit
    while the raw value is above `RC_BUTTON_THRESHOLD_US` (1520 µs);
  - level remote: four rows with the current position highlighted — Gear L / N / R (CH9, the
    firmware's gear bands), Ignition OFF / ACC / ON (CH10, the firmware's ignition bands), Arm off /
    on (CH11, ArduPilot aux-switch convention: above 1800 µs on, below 1200 µs off, in between
    shown as middle with neither position highlighted), Headlight off / on (CH12, above
    `RC_FRONT_LIGHT_THRESHOLD` 1520 µs = on); no position is highlighted for an absent channel;
- only the active remote's group; while `rc_fresh` is false or no remote is active, a muted
  "no remote" placeholder instead. Switching between the groups and the placeholder SHALL NOT
  change the card's height.

The page's decoding thresholds SHALL equal the firmware constants named above.

#### Scenario: DS-650 active
- **WHEN** the pulse remote is active and `RC_CHANNELS` arrives at 25 Hz
- **THEN** telemetry SHALL carry `rc_remote` 1, `rc_chancount` 6, `rc_fresh` true and `rc_rate` ≈ 25
- **AND** the card SHALL show "DS-650" and the four button lamps, not the switch rows
- **AND** while CH4 reads 2000 µs the Ignition lamp SHALL be lit with the caption "CH4 2000", and
  the lamps SHALL be dark again once CH4 is back at 1000 µs

#### Scenario: TX12 active
- **WHEN** the level remote is active with CH9 at 1100 µs, CH10 at 1900 µs, CH11 at 1500 µs and
  CH12 absent
- **THEN** the card SHALL show the four switch rows, not the lamps
- **AND** Gear SHALL highlight L, Ignition SHALL highlight ON, Arm SHALL highlight neither position
  (middle), and Headlight SHALL highlight neither position with the caption "CH12 —"

#### Scenario: Stream stale
- **WHEN** no `RC_CHANNELS` has been accepted for more than 500 ms
- **THEN** telemetry SHALL carry `rc_remote` 0 and `rc_fresh` false, and the summary SHALL be greyed
- **AND** the card SHALL show the muted "no remote" placeholder in place of the controls, with the
  card height unchanged

### Requirement: Unassigned Servo Channel Labels
The "MAVLink Command Channels" card SHALL show from telemetry `mav_channels` (`SERVO_OUTPUT_RAW`)
only the two servo channels the firmware maps to a function (see `mavlink-interface` "Servo Channel
to Vehicle Command Mapping"), as centre-origin horizontal bars:
- Steering from `mav_channels[0]`, ends labelled left (below 1500 µs) and right (above);
- Throttle from `mav_channels[1]`, ends labelled brake (below 1500 µs) and throttle (above);
- scale `RC_US_MIN`..`RC_US_CENTER`..`RC_US_MAX` (1100..1500..1900 µs), a centre tick, the fill
  growing from the centre toward the value, the raw µs at the right; dimmed while `mav_active` is
  false.

Servo channels 3–8 drive nothing and SHALL NOT be shown; no element of the card SHALL label a servo
channel with the gear, the ignition, the brake (other than the throttle bar's brake end), the
light or the lock.

#### Scenario: Channel 7 row without a function
- **WHEN** the web page shows the "MAVLink Command Channels" card in English or in Ukrainian
- **THEN** no value of `mav_channels[6]` SHALL be shown
- **AND** nothing in the card SHALL be labelled with the lock

#### Scenario: Servo channels 3–8 without a function
- **WHEN** the web page shows the "MAVLink Command Channels" card in English or in Ukrainian
- **THEN** no tile, row or label for servo channels 3–8 SHALL be present
- **AND** only the Steering and Throttle bars SHALL be built from `mav_channels`

#### Scenario: Steering and throttle bars
- **WHEN** `mav_channels[0]` is 1300 µs and `mav_channels[1]` is 1700 µs
- **THEN** the Steering bar SHALL fill from the centre halfway toward the left end and show "1300"
- **AND** the Throttle bar SHALL fill from the centre halfway toward the throttle end and show "1700"
