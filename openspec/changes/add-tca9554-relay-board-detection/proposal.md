# Change: Support and auto-detect the TCA9554 relay board (Relay_v2)

## Why
The owner's new custom relay board **Relay_v2** uses a TI **TCA9554** 8-bit I2C expander. It is
built for the new Control_v1 control board and also works with Control_v0. Its address range,
`0x20`..`0x27`, is the range the firmware treats as an XL9535-K8V5 today. The Relay_v2 board is
strapped to `0x27`. Under `auto`, current firmware would latch it as an XL9535. That init would fail
at the polarity step (register `0x04` NACKs on a TCA9554), so the board is unusable today. It cannot
energize a relay (see design.md). Bench measurements on 2026-12-17 show that a read-only
register-pointer probe tells the two chips apart: the TCA9554 NACKs every pointer from `0x04` up,
while an XL9535 has registers up to `0x07`.

## What Changes
- New relay board kind **TCA9554** (Relay_v2) with its own Relay_N → bit table, bench-verified:
  `Relay_1=IO4, Relay_2=IO5, Relay_3=IO6, Relay_4=IO7, Relay_5=IO0, Relay_6=IO1, Relay_7=IO2,
  Relay_8=IO3`. Note that relays 5..8 differ from the PCA9557 `Relay.PrjPcb` table. The per-vehicle
  masks are built through this table in the same way as for the other boards, and both vehicles
  get static assertions.
- The new kind reuses the PCA9557-style register driver (`0` input, `1` output, `2` polarity,
  `3` config) at the detected address. A thin `TCA9554Expander` subclass of `PCA9557Expander` only
  overrides the log name and the address range. No new register code is added.
- **Kind probe** at the single ACKing `0x20`..`0x27` address. It runs read-only before any
  register write: address-only probe, pointer-only write of the control register `0x03`,
  pointer-only write of the discriminator register `0x06`, then another address-only probe. The
  sequence runs twice and both runs must agree. The result is XL9535 (pointer `0x06` ACKs),
  TCA9554 (pointer `0x06` NACKs while everything else ACKs), or inconclusive.
- `relayBoardDecide()` stays a pure function in `RelayBoardLaw.h` and takes the probe result as a
  third input. Under `auto`, an inconclusive probe is a new fault, `kind_unknown`: no board is
  latched and no relay is driven. A manual `xl9535` / `tca9554` setting that the probe contradicts
  is the existing `cfg_mismatch`. A manual setting with an inconclusive probe is used (the owner's
  "manual fallback").
- Persisted setting `relay`/`board` gains value 3 = `tca9554`. `RelayBoardKind::TCA9554` = 3 and
  `RelayBoardError::KIND_UNKNOWN` = 6 are appended. Existing numeric values do not change.
- Exposure:
  - web selector option "TCA9554 (Relay_v2)"
  - telemetry `relay_board` / `relay_board_cfg` value `"tca9554"` and `relay_board_error` value
    `"kind_unknown"`
  - MAVLink hardware version (`MAV_CMD_USER_2` query 2) bits 16–23 value 3
  - log, journal and boot-scan hint strings
- The multiple-devices error keeps its token `multiple_xl9535` (persisted in no NVS key, but
  published in telemetry and parsed by the web UI). Only its human-readable texts are generalised
  to "several devices in 0x20–0x27".
- **Not changed:** Relay_7 stays reserved, new relay functions stay on Relay_8, and no relay is
  re-assigned. The hot re-init path (recovery while faulted) does not re-detect, as today.
- **Behaviour change for existing XL9535 users:** `auto` now requires the kind probe to answer
  "XL9535". The XL9535 side rests on its register map, and on the fact that firmware already
  writes register `0x06` on a bench-confirmed XL9535. It is **not yet measured** with the probe
  itself (bench task 9.1 gates release).

## Out of Scope
- Control_v1 board identity (`BOARD_NAME`, `BOARD_REVISION_CODE`), GPIO43 handling for the X12
  buffer, and opto-input polarity on Control_v1.
- TCA9554A (`0x38`..`0x3F`) support.
- Moving or re-assigning any relay function.

## Impact
- Affected specs: `gpio-expander` (bus map, relay port interface, board selection and detection;
  new TCA9554 driver, Relay_v2 routing and masks, kind probe), `web-control` (relay board
  selector), `web-telemetry` (relay board telemetry), `mavlink-interface` (hardware-version relay
  board code)
- Affected code:
  - `include/RelayBoardLaw.h` (new enum values, table, probe classification, decision)
  - `test/test_relay_board/test_main.cpp`
  - `include/PCA9557Expander.h` and new `include/TCA9554Expander.h` (header-only subclass)
  - `include/IRelayPort.h` (comments)
  - `include/RelayController.h`, `src/RelayController.cpp` (probe, eight TCA9554 instances,
    masks, static_asserts, logs)
  - `include/Constants.h` (address constants, NVS comment, bus-map comment, version 1.6.9)
  - `src/main.cpp` (boot scan hint)
  - `src/VehicleController.cpp` (`set_relay_board` error text)
  - `include/VehicleController.h`, `include/WebPortal.h` (comments)
  - `data/index.html` (selector, error texts, help, active-board line)
  - `include/Changelog.h`
- Docs: `GPIO_PINOUT_CUSTOM_BOARD_S3.md` §6, `WEB_PORTAL_SETUP.md`, `MAVLINK_SETUP.md` and
  `UGV/API/README.md` (the hardware-version relay board code is MAVLink-visible)
- NVS: same key `relay`/`board`. Value 3 is new. Older firmware reads 3 as out of range, uses
  `auto` and does not rewrite the key (existing behaviour), so a downgrade is safe.
- Branches: both vehicles. Implement on `master`, then merge `master` into `aztec`; firmware 1.6.9
  on both (owner decision 2026-12-18, design.md D8).
- Archive order: archive `add-headlight-washer-relay` before this change. Both modify
  `mavlink-interface` "Vehicle Command Queries", and this change's delta builds on the washer text.
