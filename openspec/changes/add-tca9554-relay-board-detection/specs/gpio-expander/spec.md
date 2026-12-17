## MODIFIED Requirements

### Requirement: Dual I2C Bus Topology and Address Map
The system SHALL operate two independent I2C buses with a fixed device-to-bus assignment, and each
expander driver instance SHALL be bound to exactly one bus and one 7-bit address at construction.

Bus assignment:

| Bus | Arduino instance | SDA | SCL | Speed | Devices |
|-----|------------------|-----|-----|-------|---------|
| I2C1 | `Wire` | GPIO1 | GPIO2 | 100 kHz | External header X14 only: **no device fitted** (the steering angle sensor is on CAN); `Wire` is not started |
| I2C2 | `Wire1` | GPIO48 | GPIO47 | 100 kHz | Both on-board expanders — opto-input PCA9557 U10 `0x1A`, mux PCA9557 U2 `0x1C` — plus ONE relay board on header X15: the PCA9557 relay board `0x1F`, the XL9535-K8V5 relay board `0x20`..`0x27` (default `0x20`), or the Relay_v2 TCA9554 relay board `0x20`..`0x27` (as built `0x27`) |

This assignment is **empirical** — established by live bus scans on the assembled board, which
override the schematic's port names: both on-board PCA9557s (U10 and U2) answer on I2C2, and nothing
on-board answers on I2C1.

The PCA9557 relay board keeps its as-shipped `A2A1A0 = 111` → `0x1F` strap, which collides with
neither `0x1A` nor `0x1C`. The XL9535 board's and the TCA9554 board's `0x20`..`0x27` range collides
with nothing on I2C2; the two chips share that range and are told apart by the kind probe (see
"Relay Board Kind Probe"). All run on header X15 / `Wire1`. (On the first assembled board X15 passed
no signals until rework in the `FB3`/`FB4` ferrite area; because the straps are bus-agnostic, moving
the board to X14 / `Wire` is a change of the bus passed to `RelayController`, plus starting `Wire` on
`PIN_I2C1_SDA`/`PIN_I2C1_SCL` — a contingency.)

A boot scan of I2C2 SHALL show `0x1A`, `0x1C` and either `0x1F` or one address in `0x20`..`0x27`,
and the boot-scan hint line SHALL name the three relay boards.
`Wire1` SHALL run at 100 kHz (`I2C_BUS_FREQ_HZ`) with an explicit transaction timeout of
`I2C_TIMEOUT_MS` (20 ms), set after every `begin()`.

#### Scenario: Initialize both buses before any I2C consumer
- **WHEN** `setup()` runs
- **THEN** `Wire1` SHALL be started on `PIN_RELAY_SDA` (GPIO48) / `PIN_RELAY_SCL` (GPIO47) at
  `I2C_BUS_FREQ_HZ`
- **AND** `Wire1.setTimeOut(I2C_TIMEOUT_MS)` SHALL be applied right after it
- **AND** it SHALL be up before the opto-input reader or the relay controller are initialized
- **AND** `Wire` SHALL NOT be started while no device is fitted on X14

#### Scenario: Drivers never re-open a bus they do not own
- **WHEN** an expander driver on `Wire1` initializes
- **THEN** it SHALL use the bus `main.cpp` already opened without calling `begin()` itself
- **AND** a failure of one device SHALL NOT prevent any other device from being read
- **AND** no driver SHALL call `end()` or `begin()` on `Wire1`; after `setup()` only the main-owned
  `I2cBusRecovery` routine (see "I2C2 Bus Unlock and Recovery") SHALL restart `Wire1`

#### Scenario: Driver bound to a single address
- **WHEN** a PCA9557, XL9535 or TCA9554 driver instance is constructed
- **THEN** it SHALL take a `TwoWire` reference and a 7-bit address as construction parameters
- **AND** it SHALL only ever address that device
- **AND** no "take the first expander found" behavior SHALL exist; relay-board detection SHALL follow
  the "Relay Board Selection and Detection" requirement, which faults on any ambiguity

#### Scenario: Boot scan with the Relay_v2 board
- **WHEN** the Relay_v2 board strapped to `0x27` is on X15 and debug output is enabled
- **THEN** the boot scan of I2C2 SHALL list `0x1A 0x1C 0x27`
- **AND** the hint line SHALL state that `0x20`..`0x27` is the XL9535-K8V5 or the TCA9554 relay board

### Requirement: Relay Port Interface
The system SHALL drive the relay board through an abstract `IRelayPort` interface
(`include/IRelayPort.h`, same pattern as `IMotorDriver`) exposing `isPresent()`, `initAllOff()` (and
its shadow-seeded form `initPort(seed)`, used only by the fault recovery),
`writeOutputs(uint8_t)`, `readOutputRegister(uint8_t&)`, `readPins(uint8_t&)`, `address()`, a
name string for logs, and the address range the failure scan probes. `PCA9557Expander`,
`XL9535Expander` and `TCA9554Expander` (a subclass of `PCA9557Expander`) SHALL implement it, and
`RelayController` SHALL hold no chip-specific register logic. Every method SHALL perform at most one
I2C transaction (except `initAllOff()`, which performs a fixed bounded sequence), report the result
to its caller, and never retry, sleep or spin. The relay-board kind probe (see "Relay Board Kind
Probe") is not part of this interface.

#### Scenario: Pin read returns the actual pin level
- **WHEN** `readPins(value)` is called on any implementation
- **THEN** the chip's input-port register SHALL be read (PCA9557 `0x00`, XL9535 `0x00` = P0,
  TCA9554 `0x00`)
- **AND** the value SHALL reflect the pin levels of pins configured as outputs, not the output latch

#### Scenario: Hardware-safe initialization order
- **WHEN** `initAllOff()` is called on any implementation
- **THEN** the output register SHALL be written `0x00` first
- **AND** the polarity-inversion register SHALL then be written `0x00`
- **AND** only then SHALL the configuration register be written `0x00` (all outputs)
- **AND** `readPins()` SHALL then be required to return `0x00`
- **AND** `false` SHALL be returned, naming the failed step in the log, if any step fails
- **AND** the configuration register SHALL never be written before the output register, because the
  XL9535 and the TCA9554 output latches power up `0xFF` and would energize all eight relays

#### Scenario: Controller logic is chip-agnostic
- **WHEN** `RelayController` writes, verifies or recovers the relay port
- **THEN** it SHALL do so only through `IRelayPort`
- **AND** no driver instance SHALL be heap-allocated

### Requirement: Relay Board Selection and Detection
The system SHALL select the relay board at runtime from the persisted setting `relay_board` ∈
{`auto`, `pca9557`, `xl9535`, `tca9554`} (NVS namespace `relay`, key `board`, uint8 `0` = auto,
`1` = pca9557, `2` = xl9535, `3` = tca9554, default `auto`; an absent or out-of-range value SHALL be
treated as `auto`, logged, and not rewritten). The existing numeric values of the setting, of
`RelayBoardKind` (`0` none, `1` PCA9557, `2` XL9535, new `3` TCA9554) and of `RelayBoardError`
(new `KIND_UNKNOWN` appended) SHALL NOT change. Detection SHALL run once in
`RelayController::begin()`, before any relay write, by zero-length probes of `0x1F` and
`0x20`..`0x27` only, followed — when exactly one address in `0x20`..`0x27` ACKs and the setting
needs it — by the read-only kind probe (see "Relay Board Kind Probe"), and SHALL be decided by the
pure function `relayBoardDecide(ackMask, setting, kindProbe)` in `include/RelayBoardLaw.h`. The
result SHALL be latched until reboot; the fault recovery SHALL NOT re-probe or change the kind.
`0x1A` and `0x1C` SHALL never be treated as a relay board.

#### Scenario: Auto picks the PCA9557 board
- **WHEN** the setting is `auto` and only `0x1F` ACKs among the probed addresses
- **THEN** the PCA9557 relay board at `0x1F` SHALL be used

#### Scenario: Auto picks the XL9535 board
- **WHEN** the setting is `auto`, `0x1F` does not ACK, exactly one of `0x20`..`0x27` ACKs and the
  kind probe reports XL9535
- **THEN** the XL9535 relay board at that address SHALL be used

#### Scenario: Auto picks the TCA9554 board
- **WHEN** the setting is `auto`, `0x1F` does not ACK, exactly one of `0x20`..`0x27` ACKs and the
  kind probe reports TCA9554
- **THEN** the TCA9554 relay board at that address SHALL be used with the Relay_v2 routing table

#### Scenario: Auto with an inconclusive kind probe
- **WHEN** the setting is `auto`, `0x1F` does not ACK, exactly one of `0x20`..`0x27` ACKs and the
  kind probe is inconclusive
- **THEN** no board SHALL be used and the error SHALL be `kind_unknown`
- **AND** no register write SHALL be addressed to any device by the relay controller

#### Scenario: Manual selection resolves two boards
- **WHEN** the setting is `pca9557` and `0x1F` ACKs, or the setting is `xl9535` or `tca9554`,
  exactly one of `0x20`..`0x27` ACKs and the kind probe does not contradict the setting
- **THEN** the selected board SHALL be used whatever else answers

#### Scenario: Manual selection with an inconclusive kind probe
- **WHEN** the setting is `xl9535` or `tca9554`, exactly one of `0x20`..`0x27` ACKs and the kind
  probe is inconclusive
- **THEN** the selected kind SHALL be used at that address
- **AND** a warning SHALL be logged and journaled that the kind was taken from the setting, not
  confirmed by the probe

#### Scenario: Ambiguity is a fault, never a guess
- **WHEN** the setting is `auto` and both `0x1F` and an address in `0x20`..`0x27` ACK (`both_found`)
- **OR** none of `0x1F`, `0x20`..`0x27` ACKs (`none_found`)
- **OR** the setting is `auto`, `xl9535` or `tca9554` and two or more of `0x20`..`0x27` ACK
  (`multiple_xl9535`)
- **OR** the setting is `pca9557` without `0x1F`, or `xl9535` / `tca9554` without any
  `0x20`..`0x27` (`cfg_mismatch`)
- **OR** the setting is `xl9535` and the kind probe reports TCA9554, or the setting is `tca9554` and
  the kind probe reports XL9535 (`cfg_mismatch`)
- **OR** the setting is `auto` and the kind probe is inconclusive (`kind_unknown`)
- **THEN** no register write SHALL be addressed to any device by the relay controller
- **AND** `begin()` SHALL return `false`, `isFaulted()` SHALL be `true` and every relay setter SHALL
  be a logging no-op
- **AND** the reason (and the kind probe verdict, when the probe ran) SHALL be logged once and
  published in telemetry
- **AND** the fault SHALL NOT be retried before reboot

#### Scenario: Setting changes need a reboot
- **WHEN** the stored setting changes while running
- **THEN** the active board, address and masks SHALL stay as detected at boot

#### Scenario: Older firmware reads the new setting value
- **WHEN** firmware that knows only values `0`..`2` boots with value `3` stored
- **THEN** it SHALL treat the setting as `auto` and SHALL NOT rewrite the key

## ADDED Requirements

### Requirement: TCA9554 Relay Port Driver
The system SHALL provide `TCA9554Expander` for the owner's Relay_v2 relay board (TI TCA9554 8-bit
expander, 7-bit address `0x20`..`0x27` by A2A1A0 straps, as built `0x27`), implemented as a
subclass of `PCA9557Expander` that reuses its register primitives — input `0x00`, output `0x01`,
polarity `0x02`, configuration `0x03` (1 = input) — and overrides only the log name ("TCA9554") and
the failure-scan address range (`0x20`..`0x27`). One instance per address `0x20`..`0x27` SHALL be a
member of `RelayController` (no heap). Initialization SHALL use the shared `IRelayPort::initPort()`
order; the polarity register SHALL be written `0x00` explicitly. The TCA9554's all-push-pull
outputs (unlike the PCA9557's open-drain IO0) SHALL NOT be relied upon by any behaviour.

#### Scenario: Power-on state is safe
- **WHEN** the Relay_v2 board powers up (output latch `0xFF`, polarity `0x00`, configuration `0xFF`)
- **THEN** every relay SHALL be off because the pins are inputs held low by the gate pull-downs
- **AND** `begin()` SHALL write output `0x00` before configuration `0x00`, so the `0xFF` latch is
  never driven onto the pins

#### Scenario: Same register code as the PCA9557 board
- **WHEN** the TCA9554 board is active and the port is written, verified or recovered
- **THEN** the register addresses `0x00`..`0x03` SHALL be used exactly as for the PCA9557 board
- **AND** no register at `0x04` or above SHALL ever be addressed with a data byte

### Requirement: Relay_v2 (TCA9554) Routing and Masks
The system SHALL map relay numbers to TCA9554 port bits through `RELAY_TABLE_TCA9554` in
`include/RelayBoardLaw.h`, bench-verified on 2026-12-17: `Relay_1=IO4, Relay_2=IO5, Relay_3=IO6,
Relay_4=IO7, Relay_5=IO0, Relay_6=IO1, Relay_7=IO2, Relay_8=IO3` (masks `0x10, 0x20, 0x40, 0x80,
0x01, 0x02, 0x04, 0x08`), active-high. The table SHALL be proven a permutation at compile time, the
per-vehicle function masks SHALL be built through it exactly as for the other boards, and the
resulting masks SHALL be pinned by static assertions on each branch. Relay_7 SHALL stay in the
reserved set and the headlight washer SHALL stay on Relay_8; this requirement re-assigns no relay.

#### Scenario: Aztec masks on the TCA9554 board
- **WHEN** the aztec relay-number sets are mapped through the TCA9554 table
- **THEN** ignition SHALL be `0x10`, starter `0x20`, front light `0x40`, lock `0x83`
  (Relay_4 + Relay_5 + Relay_6 = IO7|IO0|IO1), headlight washer `0x08`, reserved `0x04`

#### Scenario: Quad bike masks on the TCA9554 board
- **WHEN** the quad bike relay-number sets are mapped through the TCA9554 table
- **THEN** ignition SHALL be `0x30`, starter `0x40`, front light `0x80`, front-wheel lock `0x03`,
  headlight washer `0x08`, reserved `0x04`

#### Scenario: The routing is not the PCA9557 routing
- **WHEN** the TCA9554 board is active
- **THEN** relays 5..8 SHALL use IO0..IO3 in order, not the PCA9557 `Relay.PrjPcb` routing
  (`Relay_5=IO3, Relay_6=IO2, Relay_7=IO0, Relay_8=IO1`)
- **AND** the table SHALL be documented in `GPIO_PINOUT_CUSTOM_BOARD_S3.md` §6 with a warning
  against reusing the PCA9557 table

### Requirement: Relay Board Kind Probe
The system SHALL tell an XL9535 from a TCA9554 at the single ACKing address in `0x20`..`0x27`
without writing any register, by a read-only sequence run in `RelayController::begin()` after the
address probes and before any register write to any device: (1) an address-only probe, (2) a
pointer-only write of register `0x03`, (3) a pointer-only write of register `0x06`, (4) an
address-only probe. A pointer-only write SHALL consist of the address, one command byte and STOP —
never a data byte. The pure function `relayKindProbeClassify()` SHALL return XL9535 when all four
steps ACK, TCA9554 when steps 1, 2 and 4 ACK and step 3 NACKs, and inconclusive otherwise. The
sequence SHALL run twice and the verdict SHALL be inconclusive unless both runs agree. The probe
SHALL run only when `relayKindProbeNeeded(ackMask, setting)` is true: the setting is `auto`,
`xl9535` or `tca9554`, exactly one of `0x20`..`0x27` ACKs, and not (`auto` with `0x1F` also
ACKing). It SHALL run only at boot, never on the fault-recovery path.

#### Scenario: TCA9554 identified
- **WHEN** the device at the ACKing address ACKs the address, pointer `0x03` and the address again
  but NACKs pointer `0x06`, in both runs
- **THEN** the verdict SHALL be TCA9554

#### Scenario: XL9535 identified
- **WHEN** the device ACKs the address, pointers `0x03` and `0x06` and the address again, in both
  runs
- **THEN** the verdict SHALL be XL9535

#### Scenario: Pointer NACK without a confirming address ACK
- **WHEN** pointer `0x06` NACKs but the address-only probe before or after it also NACKs, or
  pointer `0x03` NACKs, or the two runs disagree
- **THEN** the verdict SHALL be inconclusive, because on this core a pointer NACK and an address
  NACK return the same Wire error code

#### Scenario: The probe writes no register
- **WHEN** the kind probe runs on either chip
- **THEN** no data byte SHALL be sent to any register
- **AND** the output, polarity and configuration registers SHALL keep their power-on values until
  the board's `initAllOff()` runs

#### Scenario: A wrong-kind decision cannot energize a relay
- **WHEN** the XL9535 driver's `initPort()` runs on a TCA9554
- **THEN** it SHALL stop at the polarity step (register `0x04` NACKs) after writing only register
  `0x02` (the TCA9554 polarity register), and the TCA9554 configuration SHALL stay all-inputs
- **WHEN** the TCA9554 driver's `initPort()` runs on an XL9535
- **THEN** it SHALL write only registers `0x01` (input P1, ignored), `0x02` (P0 output latch,
  `0x00`) and `0x03` (P1 output latch, `0x00`), never the P0 configuration register `0x06`, so P0
  SHALL stay all-inputs
- **AND** in both cases no relay SHALL be energized and the mismatch SHALL surface as
  `init_failed` or as a relay write-verification fault at the first relay command

#### Scenario: Probe not needed
- **WHEN** the setting is `pca9557`, or no or several addresses in `0x20`..`0x27` ACK, or the
  setting is `auto` and `0x1F` also ACKs
- **THEN** the kind probe SHALL NOT run and the decision SHALL be made from the address probes alone
