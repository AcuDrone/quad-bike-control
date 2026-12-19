## REMOVED Requirements
### Requirement: Reserved On-Board Mux Expander
**Reason**: U2 @ `0x1C` is now driven to select the brake actuator's current-sense channel (stage 1
of change add-brake-current-contact-control, firmware 1.6.10 on `master`).
**Migration**: Replaced by "Current-Sense Mux Expander". `PCA9557_ADDR_MUX_RESERVED` becomes
`PCA9557_ADDR_IS_MUX` (same address). The relay board must still never be strapped to `0x1A` or
`0x1C`. The `aztec` branch keeps the removed requirement (it does not start the driver).

## ADDED Requirements
### Requirement: Current-Sense Mux Expander
The system SHALL drive the on-board PCA9557 U2 at `0x1C` on `Wire1` (I2C2) as the control port of
the CD4051 current-sense multiplexer. It SHALL use the existing `PCA9557Expander` register driver
and the bit map of `Control_v0` sheet 2:
- INH = IO2, A = IO5, B = IO6, C = IO7;
- IO0, IO1, IO3 and IO4 are not connected;
- INH / A / B / C have 10 kΩ pull-ups to 3V3, so the mux is disabled until U2 is configured.

The brake actuator on X7 SHALL use mux channel 1 (L_IS, retract direction) and channel 2 (R_IS,
extend direction). The CD4051 runs from 3V3 with VEE at GND, and its common output is read on
`PIN_ADC_IS_MUX` (GPIO3, ADC1). U2 SHALL never be treated as a relay board, and the relay board
SHALL still never be strapped to `0x1A` or `0x1C`.

#### Scenario: Configuration at boot
- **WHEN** the current sense starts
- **THEN** U2's output register SHALL be written first with INH high, select lines low and unused
  bits low (`0x04`)
- **AND** its configuration register SHALL then be written `0x00` (all eight pins outputs, so no
  unconnected pin floats)
- **AND** both registers SHALL be read back and compared, and a mismatch SHALL count as a failure

#### Scenario: Channel follows the drive direction
- **WHEN** the brake drive changes from stopped or retracting to extending
- **THEN** U2 SHALL be written `0x40` (INH low, channel 2 = X7 R_IS) and read back
- **AND** when it changes to retracting U2 SHALL be written `0x20` (channel 1 = X7 L_IS)
- **AND** when the drive stops the last channel SHALL stay selected
- **AND** no U2 transaction SHALL be issued while the direction does not change

#### Scenario: Settling after a switch
- **WHEN** the channel was switched
- **THEN** the first ADC sample after the switch SHALL be discarded (`BRAKE_IS_SETTLE_SAMPLES`, 1)

#### Scenario: Write failure
- **WHEN** a U2 write or read-back fails or mismatches
- **THEN** the current sense SHALL be marked invalid and its samples SHALL NOT be used
- **AND** `I2C W ismux_fail addr=0x1C err=<code>` SHALL be journaled
- **AND** a re-configuration SHALL be retried every `BRAKE_IS_RECOVER_MS` (1000 ms), each retry
  first calling the main-owned `I2cBusRecovery::recover("ismux", err)` (which acts only on bus
  evidence and is the only code that restarts `Wire1`)
- **AND** on success the sense SHALL become valid again and `I2C I ismux_ok` SHALL be journaled

#### Scenario: Shared bus stays bounded
- **WHEN** U2 does not respond
- **THEN** no U2 transaction SHALL block longer than `I2C_TIMEOUT_MS` (20 ms)
- **AND** the opto-input polling and the relay writes SHALL continue unaffected
- **AND** the brake SHALL continue to work (current sensing is lost, the brake is not)

#### Scenario: Boot scan unchanged
- **WHEN** I2C2 is scanned at boot
- **THEN** the expected addresses SHALL still be `0x1A`, `0x1C` and the relay board address
