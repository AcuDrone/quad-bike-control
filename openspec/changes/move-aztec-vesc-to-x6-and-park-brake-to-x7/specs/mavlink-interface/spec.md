## MODIFIED Requirements

### Requirement: GCS Vehicle Commands via MAV_CMD_USER_2
The system SHALL accept vehicle commands from the ground station as `COMMAND_LONG`
`MAV_CMD_USER_2` (31011) addressed exactly to this component (control-protocol version 1).
`param1` SHALL be the function and `param2` the value; `param3`..`param7` SHALL be ignored. Both
SHALL be compared with `MAVLINK_CMD_PARAM_EPSILON`, never with `==`, and `NaN` SHALL never match.

| param1 | Function | param2 | Capability bit |
|---|---|---|---|
| 0 | Query | 0 caps, 1 firmware version, 2 hardware version | — |
| 1 | Gear | R −1, N 0, H 1, L 2 | bit0 R/N/L, bit1 H |
| 2 | Ignition | OFF 0, ACC 1, ON 2 | bit2 |
| 3 | Headlight | OFF 0, ON 1 | bit3 |
| 4 | Diff lock | OFF 0, ON 1 | bit4 |
| 5 | Handbrake | OFF 0 (release), ON 1 (apply) | bit5 |
| 6 | Headlight washer | 0 stop, 1 wash (timed pulse; restarts a running one) | bit6 |

Every such command SHALL be answered with exactly one `COMMAND_ACK` to the requester:
- `MAV_RESULT_ACCEPTED` — accepted for execution, also when the vehicle is already in the
  requested state;
- `MAV_RESULT_TEMPORARILY_REJECTED` — an interlock refused it, with the reason in `result_param2`:
  1 engine not running, 2 speed above `TRANS_SPEED_INTERLOCK_THRESHOLD_MS` (1.4 m/s), 3 fail-safe /
  not under MAVLink control, 4 speed above 3 km/h (handbrake apply), 5 ignition not on or engine
  start in progress (headlight washer);
- `MAV_RESULT_DENIED` — `param2` not finite, not an integer within the tolerance, or not in the
  function's table;
- `MAV_RESULT_UNSUPPORTED` — `param1` not finite or not an integer 0…6, or a function (or gear H)
  whose capability bit is clear on this build;
- `MAV_RESULT_FAILED` — the vehicle could not execute it (see "GCS Vehicle Command Interlocks" and
  "GCS Handbrake Command").

`progress` SHALL be 0 except for the capability query. `result_param2` SHALL be the reason code for
`TEMPORARILY_REJECTED`, the answer for a query, and 0 otherwise. The ACK SHALL be sent in the same
call that handled the command. Each command SHALL be logged once on the serial console with the
function, the value, the result, the reason and the requester. Without a registered vehicle-command
sink, every `MAV_CMD_USER_2` SHALL be answered `UNSUPPORTED`.

#### Scenario: Accepted command
- **WHEN** `MAV_CMD_USER_2` with `param1` 3 and `param2` 1 arrives addressed to 1/25
- **THEN** the headlight SHALL be switched on
- **AND** a `COMMAND_ACK` with `MAV_RESULT_ACCEPTED`, `progress` 0 and `result_param2` 0 SHALL be
  sent to the requester

#### Scenario: Unknown function
- **WHEN** `param1` is 7, −1, 2.5 or `NaN`
- **THEN** the ACK SHALL be `MAV_RESULT_UNSUPPORTED` and no vehicle state SHALL change

#### Scenario: Function not on this vehicle
- **WHEN** `param1` is 5 on a build whose capability bit5 is clear (the quad bike, or the buggy
  whose parking-brake driver did not initialise at boot)
- **THEN** the ACK SHALL be `MAV_RESULT_UNSUPPORTED`

#### Scenario: Invalid value
- **WHEN** `param1` is 2 (ignition) and `param2` is 3, 1.5 or `NaN`
- **THEN** the ACK SHALL be `MAV_RESULT_DENIED` and the ignition SHALL not change

#### Scenario: Tolerance
- **WHEN** `param2` is 1.005 for the headlight
- **THEN** it SHALL be taken as 1 (ON)

#### Scenario: Headlight washer values
- **WHEN** `param1` is 6 and `param2` is 2, 0.5 or `NaN`
- **THEN** the ACK SHALL be `MAV_RESULT_DENIED` and Relay_8 SHALL not change
- **AND WHEN** `param1` is 6 and `param2` is 1 on a firmware before this change
- **THEN** the ACK SHALL be `MAV_RESULT_UNSUPPORTED` (capability bit6 clear), so a ground station can
  tell the function is missing

#### Scenario: Broadcast is not answered
- **WHEN** `MAV_CMD_USER_2` arrives with `target_component` 0
- **THEN** no `COMMAND_ACK` SHALL be sent and no vehicle state SHALL change

### Requirement: Vehicle Command Queries
`MAV_CMD_USER_2` with `param1` 0 SHALL be answered `MAV_RESULT_ACCEPTED` with the answer in
`result_param2`, without changing any vehicle state:
- `param2` 0 — capability bitmask: bit0 gears R/N/L, bit1 gear H, bit2 ignition, bit3 headlight,
  bit4 diff lock, bit5 handbrake, bit6 headlight washer, bits 7–15 reserved = 0, and `progress` =
  the control-protocol version (1). A bit SHALL be set only when the function works on this build:
  on the quad bike (`master`) the mask SHALL be `0x5F` and bit5 SHALL never be set; on the buggy
  (`aztec`) it SHALL be `0x7F` when the parking-brake driver (X7) initialised at boot and `0x5F`
  otherwise, when the washer fitted switch is on. Bit6 SHALL follow the persisted washer fitted
  switch (see `vehicle-systems` "Headlight Washer Fitted Switch"): with it off — the default — the
  masks SHALL be quad `0x1F`, buggy `0x3F` / `0x1F`, exactly as before this change. Bits 0–5 SHALL be
  fixed at boot; bit6 SHALL change at runtime when the switch changes, and the query SHALL always
  answer the current mask. Relay availability is runtime and gives `FAILED`, it does not clear bit6.
- `param2` 1 — firmware version `major*10000 + minor*100 + patch` parsed from `FIRMWARE_VERSION`
  (1.5.30 → 10530).
- `param2` 2 — hardware version: bits 0–7 board revision (0 = `Control_v0`), bits 8–15 vehicle type
  (1 quad bike, 2 buggy), bits 16–23 the relay board detected at boot (0 none, 1 PCA9557, 2 XL9535),
  bits 24–31 zero.

Any other `param2` SHALL be answered `MAV_RESULT_DENIED`. The firmware and hardware versions are for
display only.

#### Scenario: Caps query on the quad bike
- **WHEN** the quad bike receives `param1` 0, `param2` 0
- **THEN** the ACK SHALL be `ACCEPTED` with `result_param2` 95 (`0x5F`) and `progress` 1 when the
  washer is fitted, and 31 (`0x1F`) when it is not

#### Scenario: Caps query on the buggy
- **WHEN** the buggy with an initialised parking-brake driver receives the caps query
- **THEN** `result_param2` SHALL be 127 (`0x7F`) with the washer fitted and 63 (`0x3F`) without

#### Scenario: Firmware version
- **WHEN** firmware 1.5.30 receives `param1` 0, `param2` 1
- **THEN** `result_param2` SHALL be 10530 and `progress` 0

#### Scenario: Hardware version
- **WHEN** the buggy with an XL9535 relay board receives `param1` 0, `param2` 2
- **THEN** `result_param2` SHALL be `0x00020200`

#### Scenario: Unknown query
- **WHEN** `param1` is 0 and `param2` is 3
- **THEN** the ACK SHALL be `MAV_RESULT_DENIED`

### Requirement: Vehicle Capability Broadcast
The system SHALL send a `NAMED_VALUE_INT` named `QB_CAPS` from this component every 10 s
(`VCMD_CAPS_TX_MS`), the first one on the first report after boot, with value = capability bitmask
(bits 0–15) | control-protocol version << 24, bits 16–23 zero. It SHALL use the 10-byte zero-padded
name handling of `sendNamedInt()` and SHALL be sent whatever the link or vehicle state. It is a
safety net for a lost query answer. When the capability mask changes at runtime (bit6, washer fitted
switch) the vehicle layer SHALL hand the new mask to `MavlinkInterface`, which SHALL send `QB_CAPS`
with it on the next report (within one report period) and then continue the 10 s period from there;
caps queries SHALL answer the new mask at once.

#### Scenario: Quad bike
- **WHEN** 10 s have elapsed since the last `QB_CAPS` on the quad bike
- **THEN** a `QB_CAPS` with value 16777311 (`0x5F | 1 << 24`) SHALL be sent with the washer fitted,
  and 16777247 (`0x1F | 1 << 24`) with it not fitted

#### Scenario: Buggy with the parking brake
- **WHEN** `QB_CAPS` is sent on the buggy with an initialised parking-brake driver
- **THEN** its value SHALL be 16777343 (`0x7F | 1 << 24`) with the washer fitted, and 16777279
  (`0x3F | 1 << 24`) with it not fitted

#### Scenario: Washer switch toggled with a GCS connected
- **WHEN** the washer fitted switch is turned on on the quad bike while a ground station is connected
- **THEN** a `QB_CAPS` with value 16777311 SHALL be sent on the next report, without waiting for the
  10 s period
- **AND WHEN** it is turned off again
- **THEN** the next report SHALL carry `QB_CAPS` 16777247 and `param1` 6 SHALL be answered
  `MAV_RESULT_UNSUPPORTED`
