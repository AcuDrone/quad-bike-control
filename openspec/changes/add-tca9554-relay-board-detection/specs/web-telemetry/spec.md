## MODIFIED Requirements

### Requirement: Relay Board Telemetry
Web telemetry SHALL report the relay board selection and detection result on every broadcast:
- `relay_board`: the active board, `"pca9557"`, `"xl9535"`, `"tca9554"` or `"none"` (detection
  failed);
- `relay_board_addr`: the active board's 7-bit address as an integer, or `null` when `"none"`;
- `relay_board_cfg`: the stored setting, `"auto"`, `"pca9557"`, `"xl9535"` or `"tca9554"`;
- `relay_board_reboot`: `true` while the stored setting differs from the setting used at boot;
- `relay_board_error`: `null`, or one of `both_found`, `none_found`, `multiple_xl9535` (two or more
  devices answer in `0x20`..`0x27`; the token is kept for compatibility), `cfg_mismatch`,
  `kind_unknown` (the kind probe could not tell XL9535 from TCA9554 under `auto`), `init_failed`.
`io_relay_fault` SHALL keep its meaning and SHALL be `true` whenever `relay_board_error` is not
`null`.

#### Scenario: XL9535 detected automatically
- **WHEN** the setting is `auto` and the XL9535 board at `0x20` was detected at boot
- **THEN** telemetry SHALL report `relay_board` = `"xl9535"`, `relay_board_addr` = 32,
  `relay_board_cfg` = `"auto"`, `relay_board_reboot` = `false`, `relay_board_error` = `null`

#### Scenario: TCA9554 detected automatically
- **WHEN** the setting is `auto` and the Relay_v2 TCA9554 board at `0x27` was detected at boot
- **THEN** telemetry SHALL report `relay_board` = `"tca9554"`, `relay_board_addr` = 39,
  `relay_board_cfg` = `"auto"`, `relay_board_reboot` = `false`, `relay_board_error` = `null`

#### Scenario: Ambiguous bus
- **WHEN** both relay boards answered at boot with the setting `auto`
- **THEN** telemetry SHALL report `relay_board` = `"none"`, `relay_board_addr` = `null`,
  `relay_board_error` = `"both_found"` and `io_relay_fault` = `true`

#### Scenario: Kind probe inconclusive
- **WHEN** the setting is `auto`, one device answered in `0x20`..`0x27` and the kind probe was
  inconclusive
- **THEN** telemetry SHALL report `relay_board` = `"none"`, `relay_board_addr` = `null`,
  `relay_board_error` = `"kind_unknown"` and `io_relay_fault` = `true`

#### Scenario: Setting changed, not yet rebooted
- **WHEN** the operator stored `pca9557` while the XL9535 board is active from an `auto` boot
- **THEN** `relay_board_cfg` SHALL be `"pca9557"`, `relay_board_reboot` SHALL be `true`, and
  `relay_board` SHALL still be `"xl9535"`
