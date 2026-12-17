## 0. Owner decisions (recorded 2026-12-18) and branch plan
- [x] 0.1 Manual `xl9535` / `tca9554` setting contradicted by a positive probe verdict →
  `cfg_mismatch`, relays not driven (design D4)
- [x] 0.2 Branch: implement on `master` first (sections 1–7), then merge `master` into `aztec`
  (section 8), keeping each branch's per-vehicle mask assertions. Firmware 1.6.9 on both
  (design D8). Project rule: master → aztec is a merge, aztec → master is cherry-pick only
- [x] 0.3 Manual setting with an inconclusive probe → the manual kind is used, with a log and
  journal warning (design D4)
- [x] 0.4 The probe runs twice and both runs must agree, otherwise inconclusive (design D3)
- [x] 0.5 Web label "TCA9554 (Relay_v2)"
- [x] 0.6 Bring this change directory onto `master` before implementing there. It was written in
  the `aztec` working tree. Commit it on `master` so the merge carries it into `aztec`, and do not
  also commit it on `aztec`, to avoid an add/add conflict. Done 2026-12-18: moved out of the main
  tree and committed with sections 1–7 on branch `tca9554-relay-board` (cut from `master` cff87c7,
  lands on `master` by fast-forward)

Sections 1–7 run **on `master`** (quad bike config).

## 1. Pure law (`include/RelayBoardLaw.h`, host-testable)
- [x] 1.1 Add `RELAY_TABLE_TCA9554 = {0x10, 0x20, 0x40, 0x80, 0x01, 0x02, 0x04, 0x08}`, with a
  comment that gives the routing, the bench date (2026-12-17) and a warning that relays 5..8
  differ from the PCA9557 table. Add `static_assert(relayTableIsPermutation(RELAY_TABLE_TCA9554))`
- [x] 1.2 Append `RelayBoardSetting::TCA9554 = 3`, `RelayBoardKind::TCA9554 = 3` and
  `RelayBoardError::KIND_UNKNOWN = 6`. `relayBoardSettingFromRaw()` accepts 0..3. Existing values
  are unchanged
- [x] 1.3 Add `RelayKindProbe { NOT_RUN, XL9535, TCA9554, INCONCLUSIVE }`,
  `relayKindProbeNeeded(ackMask, setting)`, `relayKindProbeClassify(a1, p3, p6, a2)` and
  `relayKindProbeCombine(r1, r2)` (design D3)
- [x] 1.4 Extend `relayBoardDecide(ackMask, setting, probe)` per the design D4 table.
  `NOT_RUN` counts as inconclusive where the probe was needed
- [x] 1.5 Tokens and names:
  - setting/kind token `"tca9554"`, name "TCA9554"
  - error token `"kind_unknown"`
  - `relayBoardSettingParse("tca9554")`
  - the `RelayBoardLaw.h` header comment lists three boards
- [x] 1.6 Address constants: `RELAY_LAW_TCA9554_ADDR_MIN/MAX` (`0x20`/`0x27`), asserted equal to
  the XL9535 range. The scan range stays `0x18`..`0x27`

## 2. Native tests (`test/test_relay_board/test_main.cpp`)
- [x] 2.1 TCA9554 table: permutation, the per-relay masks, out-of-range relay numbers → 0
- [x] 2.2 Aztec and quad masks through the TCA9554 table (aztec ign `0x10`, start `0x20`, light
  `0x40`, lock `0x83`, washer `0x08`, reserved `0x04`; quad `0x30`/`0x40`/`0x80`/`0x03`/`0x08`/`0x04`),
  plus `relayMasksValid`
- [x] 2.3 `relayKindProbeClassify`: all 16 ACK/NACK combinations. `relayKindProbeCombine`: equal
  and differing pairs
- [x] 2.4 `relayKindProbeNeeded`: every setting × {none, `0x1F`, one, `0x1F`+one, two}
- [x] 2.5 `relayBoardDecide`: every row of design D4, with each probe value where relevant. Update
  the existing auto→XL9535 rows to pass `RelayKindProbe::XL9535`
- [x] 2.6 Raw setting 3 is valid and 4 is out of range. Token round-trip for `tca9554`, plus
  `kind_unknown`

## 3. Driver
- [x] 3.1 New header-only `include/TCA9554Expander.h`: `class TCA9554Expander : public
  PCA9557Expander`. It overrides `name()` → "TCA9554" and `probeRangeMin/Max()` → `0x20`/`0x27`.
  The header comment covers:
  - power-on latch `0xFF` (output-before-config order mandatory)
  - all outputs push-pull
  - no RESET pin; INT not used
- [x] 3.2 `include/IRelayPort.h` and `include/PCA9557Expander.h` comments:
  - three implementations; the all-on hazard applies to the XL9535 and the TCA9554
  - Wire error-code note: on this core a pointer NACK and an address NACK both return 4
    (bench 2026-12-17)

## 4. RelayController
- [x] 4.1 Add a `tca_[8]` member array bound to `0x20`..`0x27` (no heap) and the matching
  static_asserts against `Constants.h` / the law
- [x] 4.2 `begin()`, after the nine address probes and before any register write:
  - if `relayKindProbeNeeded()`, run the D3 probe sequence twice at the single ACKing address
    (raw `Wire1` transactions: address-only, pointer `0x03`, pointer `0x06`, address-only; no data
    byte)
  - classify and combine the two runs, then call `relayBoardDecide(ack, setting, probe)`
  - log the probe verdict
  - journal `RELAY W board_probe` when the manual fallback is used, and `board_error ...
    why=kind_unknown` / `cfg_mismatch` on a fault (the line includes the probe verdict)
- [x] 4.3 Latch `tca_[addr-0x20]` with `RELAY_TABLE_TCA9554` for kind TCA9554. Masks, runtime
  check and `initAllOff()` stay unchanged
- [x] 4.4 Compile-time checks: `relayMasksValid` through the TCA9554 table, and the quad masks
  pinned on `master` (ignition `0x30`, starter `0x40`, light `0x80`, lock `0x03`, washer `0x08`,
  reserved `0x04`). The aztec values are pinned in task 8.2
- [x] 4.5 `logDetectionFault()` reason texts:
  - add `kind_unknown`
  - generalise `multiple_xl9535` to "more than one device answers in 0x20..0x27 — fix the
    address straps/pads"
  - the cfg_mismatch text mentions the probe verdict
- [x] 4.6 Recovery path unchanged: no re-probe, latched port only (design D5). Say so in the
  `RelayController.h` doc block, and update that block for three boards

## 5. Constants, main, web, telemetry, MAVLink
- [x] 5.1 `include/Constants.h`:
  - `TCA9554_ADDR_MIN/MAX`
  - the bus-map comment and "Expected boot scan" lines (`0x1F` or one of `0x20..0x27` = XL9535-K8V5
    or Relay_v2 TCA9554)
  - NVS comment `3 = tca9554`
  - the relay-table comment with the TCA9554 masks per vehicle
  - `FIRMWARE_VERSION "1.6.9"` (master goes 1.6.6 → 1.6.9)
- [x] 5.2 `src/main.cpp`: boot I2C scan hint and the bus comments name the TCA9554 relay board
- [x] 5.3 `src/VehicleController.cpp` / `.h`: `set_relay_board` accepts `tca9554`. Error text
  "Relay board must be auto, pca9557, xl9535 or tca9554". Update the getter comments
- [x] 5.4 `include/WebPortal.h` comments: the new `relay_board` / `relay_board_cfg` value and the
  `kind_unknown` error. Check the JSON capacity comment: no new field, only longer strings
- [x] 5.5 `data/index.html`:
  - four-way selector Auto / PCA9557 / XL9535 / TCA9554 (Relay_v2) (`repeat(4, 1fr)` or two rows)
  - `relayBoardLine()` and `updateRelayBoardCard()` handle `tca9554`
  - error texts en/uk: `kind_unknown`, plus the generalised `multiple_xl9535` text
  - ⓘ help en/uk explains the three boards, the probe and the manual fallback
- [x] 5.6 MAVLink: `hardwareVersionCode()` is unchanged (it already carries
  `(uint8_t)RelayBoardKind`). Check that bits 16–23 = 3 for the TCA9554
- [x] 5.7 `include/Changelog.h`: 1.6.9 entry (uk + en), worded for both vehicles

## 6. Docs
- [x] 6.1 `GPIO_PINOUT_CUSTOM_BOARD_S3.md` §6: new subsection "6b. Relay_v2 (TCA9554)" with:
  - the address strap (`0x27`) and register map
  - the power-on state and the push-pull / active-high outputs
  - the routing table and the per-vehicle masks
  - the detection probe
  - the bench evidence of 2026-12-17

  Also add a note that **Control_v1's X15 connector has the opposite pin order to Control_v0**
  (a v0 PCB bug fixed on v1), so Control_v0 relay cables must not be reused on Control_v1.
  Update the expected boot scan
- [x] 6.2 `WEB_PORTAL_SETUP.md`: the selector value `tca9554`, telemetry values `"tca9554"` and
  `kind_unknown`
- [x] 6.3 `MAVLINK_SETUP.md`: hardware version bits 16–23 gain `3 TCA9554 (Relay_v2)`, marked
  "since firmware 1.6.9"
- [x] 6.4 `UGV/API/README.md` (project rule: update it with every `MAVLINK_SETUP.md` change):
  - the hardware-version query row gets relay-board code 3 (1.6.9, both vehicles)
  - the MP / QGC columns are filled from the client code only (search for where the clients
    decode `result_param2` of query 2)
  - add a "Версії" entry for 1.6.9

## 7. Verification on `master` (build and host)
- [x] 7.1 `pio test -e native`: all suites pass, `test_relay_board` included
- [x] 7.2 `pio run -e esp32-s3-devkitc-1` builds (quad config); the pinned quad mask
  static_asserts hold
- [x] 7.3 `openspec validate add-tca9554-relay-board-detection --strict`
- [x] 7.4 Commit on `master` (on branch `tca9554-relay-board` cut from `master`; `master` takes it
  by fast-forward)

## 8. Merge `master` into `aztec`
- [ ] 8.1 `git merge master` on `aztec`. When resolving conflicts, keep:
  - aztec's relay-number sets and its existing PCA9557 / XL9535 mask static_asserts in
    `src/RelayController.cpp` and `include/Constants.h`
  - the governor-defaults check (`GOV_DEFAULTS_VEHICLE` / `VEHICLE_TYPE_CODE`)
  - every other aztec-only setting
- [ ] 8.2 On `aztec`, pin the buggy TCA9554 masks: ignition `0x10`, starter `0x20`, light `0x40`,
  lock `0x83`, washer `0x08`, reserved `0x04`. Replace the quad values that came in with the merge
- [ ] 8.3 `FIRMWARE_VERSION "1.6.9"` on `aztec` (1.6.8 → 1.6.9). The `Changelog.h` 1.6.9 entry
  sits above aztec's 1.6.7 / 1.6.8 entries
- [ ] 8.4 Aztec docs: `GPIO_PINOUT_CUSTOM_BOARD_S3.md` §6b shows the buggy assignment and masks
  (the §6 tables are per branch)
- [ ] 8.5 On `aztec`: `pio test -e native` passes (`test_relay_board` included) and
  `pio run -e esp32-s3-devkitc-1` builds (buggy config) with the aztec mask static_asserts
- [ ] 8.6 `openspec validate add-tca9554-relay-board-detection --strict` on `aztec`

## 9. Bench (before release on either vehicle; starter load disconnected)
- [ ] 9.1 **RELEASE GATE: probe on a real XL9535-K8V5** (not yet measured; gate for relying on
  `auto`). Run the D3 sequence and
  confirm that:
  - pointers `0x03` and `0x06` ACK and the address ACKs before and after;
  - `auto` latches "XL9535 @0x20";
  - no relay clicks during detection.

  If pointer `0x06` NACKs, stop: the `cfg_mismatch` decision (0.1, design D4) goes back to the
  owner before release
- [ ] 9.2 Relay_v2 on **Control_v1**, `auto`:
  - telemetry "TCA9554 @0x27 (auto)", MAVLink hardware-version bits 16–23 = 3
  - the web relay test walks Relay_1..Relay_8 and each physical relay matches
  - ignition, crank, light, lock and washer per vehicle
  - no relay clicks from power-on to the end of `begin()`
- [ ] 9.3 Relay_v2 on Control_v0 (X15 pin order per 6.1), `auto`: same as 9.2 for at least
  Relay_1..Relay_3
- [ ] 9.4 Wrong-setting behaviour:
  - manual `xl9535` with Relay_v2 → `cfg_mismatch`, no relay energized
  - manual `tca9554` with the XL9535-K8V5 → `cfg_mismatch`, no relay energized
  - manual `pca9557` with Relay_v2 → `cfg_mismatch`
  - Relay_v2 and the PCA9557 board together under `auto` → `both_found`
  - Relay_v2 and the XL9535 together → `multiple_xl9535`
- [ ] 9.5 Hot re-init on Relay_v2: with a function relay on, interrupt Relay_v2 VCC briefly.
  `io_relay_fault` rises, then recovery restores the shadow within ~1 s and does not re-probe.
  Repeat with the starter test relay on → starter escalation, ignition latched OFF
- [ ] 9.6 Setting `tca9554` persists across reboot and OTA. Flash 1.6.8 with value 3 stored → it
  reads `auto`, the key is not rewritten, and the board stays unusable but no relay energizes
