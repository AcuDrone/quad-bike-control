## MODIFIED Requirements

### Requirement: Vehicle Command Queries
`MAV_CMD_USER_2` with `param1` 0 SHALL be answered `MAV_RESULT_ACCEPTED` with the answer in
`result_param2`, without changing any vehicle state:
- `param2` 0 — capability bitmask: bit0 gears R/N/L, bit1 gear H, bit2 ignition, bit3 headlight,
  bit4 diff lock, bit5 handbrake, bit6 headlight washer, bits 7–15 reserved = 0, and `progress` =
  the control-protocol version (1). A bit SHALL be set only when the function works on this build:
  on the quad bike (`master`) the mask SHALL be `0x5F` and bit5 SHALL never be set; on the buggy
  (`aztec`) it SHALL be `0x7F` when the X6 parking-brake driver initialised at boot and `0x5F`
  otherwise, when the washer fitted switch is on. Bit6 SHALL follow the persisted washer fitted
  switch (see `vehicle-systems` "Headlight Washer Fitted Switch"): with it off — the default — the
  masks SHALL be quad `0x1F`, buggy `0x3F` / `0x1F`, exactly as before this change. Bits 0–5 SHALL be
  fixed at boot; bit6 SHALL change at runtime when the switch changes, and the query SHALL always
  answer the current mask. Relay availability is runtime and gives `FAILED`, it does not clear bit6.
- `param2` 1 — firmware version `major*10000 + minor*100 + patch` parsed from `FIRMWARE_VERSION`
  (1.5.30 → 10530).
- `param2` 2 — hardware version: bits 0–7 board revision (0 = `Control_v0`), bits 8–15 vehicle type
  (1 quad bike, 2 buggy), bits 16–23 the relay board detected at boot (0 none, 1 PCA9557, 2 XL9535,
  3 TCA9554 / Relay_v2 — since firmware 1.6.9), bits 24–31 zero. The relay board codes SHALL be the
  `RelayBoardKind` values, which SHALL never be renumbered.

Any other `param2` SHALL be answered `MAV_RESULT_DENIED`. The firmware and hardware versions are for
display only.

#### Scenario: Caps query on the quad bike
- **WHEN** the quad bike receives `param1` 0, `param2` 0
- **THEN** the ACK SHALL be `ACCEPTED` with `result_param2` 95 (`0x5F`) and `progress` 1 when the
  washer is fitted, and 31 (`0x1F`) when it is not

#### Scenario: Caps query on the buggy
- **WHEN** the buggy with an initialised X6 driver receives the caps query
- **THEN** `result_param2` SHALL be 127 (`0x7F`) with the washer fitted and 63 (`0x3F`) without

#### Scenario: Firmware version
- **WHEN** firmware 1.5.30 receives `param1` 0, `param2` 1
- **THEN** `result_param2` SHALL be 10530 and `progress` 0

#### Scenario: Hardware version
- **WHEN** the buggy with an XL9535 relay board receives `param1` 0, `param2` 2
- **THEN** `result_param2` SHALL be `0x00020200`

#### Scenario: Hardware version with the Relay_v2 board
- **WHEN** the buggy with the TCA9554 relay board detected at boot receives `param1` 0, `param2` 2
- **THEN** `result_param2` SHALL be `0x00030200`
- **WHEN** the quad bike with the TCA9554 relay board detected at boot receives the same query
- **THEN** `result_param2` SHALL be `0x00030100`

#### Scenario: Unknown query
- **WHEN** `param1` is 0 and `param2` is 3
- **THEN** the ACK SHALL be `MAV_RESULT_DENIED`
