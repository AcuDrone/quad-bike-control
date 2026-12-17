## Context

### Current behaviour (aztec 1.6.8, verified in code)
- Two board kinds. `RelayBoardSetting { AUTO = 0, PCA9557 = 1, XL9535 = 2 }` and
  `RelayBoardKind { NONE = 0, PCA9557 = 1, XL9535 = 2 }` (`include/RelayBoardLaw.h:150`, `:153`).
  `RelayBoardError { NONE, BOTH_FOUND, NONE_FOUND, MULTIPLE_XL9535, CFG_MISMATCH, INIT_FAILED }`
  (`:156-163`).
- The setting is persisted as a uint8 in NVS namespace `relay`, key `board`
  (`include/Constants.h:282-284`). An out-of-range value reads as `auto`, is logged and is not
  rewritten (`RelayBoardLaw.h:180-183`, `src/RelayController.cpp:123-140`).
- Detection (`src/RelayController.cpp:226-244`) makes nine zero-length probes and builds an ACK
  bitmask (bit i = `0x20+i`, bit 8 = `0x1F`, `RelayBoardLaw.h:165-170`). It then calls
  `relayBoardDecide(ackMask, setting)` (`RelayBoardLaw.h:196-224`). **Any ACK in `0x20`..`0x27`
  counts as an XL9535** (`:200-205`, `:216`, `:222`). A detection fault writes nothing, logs the
  reason plus a `0x18`..`0x27` scan (`RelayController.cpp:162-194`), journals `RELAY E board_error`
  and is never retried before reboot.
- Driver latch: `0x1F` → `pca_` with `RELAY_TABLE_PCA9557`; otherwise `xl_[addr-0x20]` with
  `RELAY_TABLE_XL9535` (`RelayController.cpp:247-254`). The constructor builds one
  `XL9535Expander` per address `0x20`..`0x27` (`:73-76`).
- Init: `IRelayPort::initPort(seed)` writes output → polarity `0x00` → config `0x00`, then reads
  the pins and compares them with the seed (`include/IRelayPort.h:84-94`). `initAllOff()` uses seed
  `0x00`. A boot init failure latches the board and enters the timed recovery
  (`RelayController.cpp:284-300`). Recovery (`:792-832`) re-runs `initPort(shadow)` on the
  **latched** port every `RELAY_RECOVER_MS`. It never re-detects: "detection faults are never
  retried" (`:793-795`).
- Registers:
  - `PCA9557Expander`: input `0x00`, output `0x01`, polarity `0x02`, config `0x03`
    (`include/PCA9557Expander.h:31-34`). The constructor takes any 7-bit address (`:41`). It writes
    polarity explicitly through `initPort`. `name()` is "PCA9557" and the scan range is
    `0x18`..`0x1F` (`:90-92`).
  - `XL9535Expander`: P0 only, input `0x00`, output `0x02`, polarity `0x04`, config `0x06`
    (`include/XL9535Expander.h:37-40`).
- Masks are built from relay-number sets through the board table, with compile-time checks for
  both tables and pinned aztec masks (`RelayController.cpp:40-71`). Aztec: ignition {1}, starter
  {2}, light {3}, lock {4,5,6}, washer {8}, reserved {7} (`Constants.h:238-252`). Master (quad):
  ignition {1,2}, starter {3}, light {4}, lock {5,6}, washer {8}, reserved {7}.
- Exposure:
  - telemetry tokens `relay_board` / `_addr` / `_cfg` / `_reboot` / `_error`
    (`src/TelemetryManager.cpp:322-326`, `src/WebPortal.cpp:1068-1074`), plus token helpers in
    `RelayBoardLaw.h:230-278`
  - web command `set_relay_board` (`src/VehicleController.cpp:3223-3236`)
  - web card with a three-way selector (`data/index.html:1834-1845`), error texts (`:2087-2091`,
    uk `:2792-2796`) and active-board line (`:6481-6502`)
  - MAVLink hardware version: bits 16–23 = `(uint8_t)RelayBoardKind`
    (`include/VehicleCommandLaw.h:217-220`, `src/main.cpp:315-318`, `Constants.h:1382-1386`)
  - boot-scan hint "expect 0x1A 0x1C + 0x1F or 0x20..0x27" (`src/main.cpp:223-227`,
    `Constants.h:135-136`)
- Wire error codes: the core reports a transmit NACK as 4 ("other"), and 4 is not treated as bus
  evidence (`include/I2cBusRecovery.h:14`, `src/I2cBusRecovery.cpp:24-26`).

### Bench evidence (Relay_v2 on I2C2, 2026-12-17)
| Item | Measured |
|------|----------|
| Address | TCA9554 at `0x27` (A2A1A0 = 111 by 0 Ω straps). The chip's range is `0x20`..`0x27`, the range the firmware treats as XL9535 |
| Register map as used | `0` input, `1` output, `2` polarity, `3` config (1 = input): the same layout `PCA9557Expander` uses |
| Power-on read-back | reg1 = `0xFF`, reg2 = `0x00`, reg3 = `0xFF`, inputs `0x00` (10K gate pull-downs) → relays off at power-up |
| Outputs | active-high, all push-pull (IO → 100 Ω → AO3400 gate) |
| Routing (Relay_v1 schematic, exercised on the bench) | Relay_1=IO4, Relay_2=IO5, Relay_3=IO6, Relay_4=IO7, Relay_5=IO0, Relay_6=IO1, Relay_7=IO2, Relay_8=IO3 (`0x10,0x20,0x40,0x80,0x01,0x02,0x04,0x08`) |
| Relay walk | A diagnostic firmware walked Relay_1..8 one at a time, two passes. Every write read back correctly on reg1 and on reg0, with zero I2C errors and no resets. The owner watched and replied that all was OK |
| Bus | I2C2 (SDA GPIO48 / SCL GPIO47): 2000 reads at 100 kHz and 2000 at 400 kHz with internal pull-ups disabled, zero errors, on `0x1A`, `0x1C` and `0x27` |
| Discrimination probe (read-only: pointer byte, then read) | ACKs pointers `0x00`..`0x03`. NACKs every pointer from `0x04` up (`0x04`..`0x0F`, `0x80`, `0xFF`), consistently in two different register states. Multi-byte reads repeat the same register (no auto-increment) |
| Error code | Arduino-ESP32 3.x `Wire.endTransmission()` returned the catch-all 4 for the NACKed pointer, so a pointer NACK cannot be told from an address NACK by the error code |
| **Not measured** | The same probe on a physical XL9535. The attempt failed for an unrelated wiring reason |

The XL9535 side of the discriminator rests on two things:
- **Datasheet register map:** registers `0x00`..`0x07`, config P0 = `0x06`.
- **Firmware behaviour:** current firmware writes register `0x06` on a bench-confirmed XL9535
  (`initPort` step "config", fw 1.5.24, 2026-11-07), and that write returns success. An I2C slave
  ACKs the pointer byte before it can know whether a data byte or a STOP follows. So that success
  already shows this XL9535 ACKs pointer `0x06`. The probe differs only in sending STOP right after
  the pointer.

This is a strong argument, not a measurement. Task 9.1 measures it before auto-detect is relied on.

## Goals / Non-Goals
- Goals:
  - One image drives the PCA9557, XL9535 or TCA9554 board.
  - `auto` tells the XL9535 and the TCA9554 apart at the same address range, without writing any
    register.
  - A wrong or uncertain decision never energizes a relay.
  - Persisted, telemetry and MAVLink values of existing kinds do not change.
- Non-Goals:
  - Control_v1 identity, GPIO43 / X12 buffer, Control_v1 opto polarity.
  - TCA9554A (`0x38`..`0x3F`).
  - Re-detection at runtime, hot-swapping boards, re-assigning relays.

## Decisions

### D1. Enum values: append only
`RelayBoardSetting::TCA9554 = 3` and `RelayBoardKind::TCA9554 = 3` (MAVLink hardware version
bits 16–23 = 3). `RelayBoardError::KIND_UNKNOWN = 6`, token `kind_unknown`.
`relayBoardSettingFromRaw()` accepts 0..3. Existing values and tokens stay byte-identical.
`MULTIPLE_XL9535` / `multiple_xl9535` keeps its name and value. Its meaning becomes "two or more
devices in `0x20`..`0x27`", and only the log, web and help texts change. Renaming the token would
break the web UI's error lookup and any client parsing telemetry.

### D2. Driver reuse: thin subclass
`TCA9554Expander : public PCA9557Expander` (header-only) overrides only:
- `name()` → "TCA9554"
- `probeRangeMin()` / `probeRangeMax()` → `0x20` / `0x27`

It inherits the register primitives and `initPort`. The register layout is identical (bench),
`initPort` already writes polarity `0x00` explicitly, and `readPins()` = register `0x00`.

`RelayController` gains `tca_[8]`, bound to `0x20`..`0x27` like `xl_[8]`. This keeps the spec
rule that one instance is bound to one address. It adds no heap use and about 8 × 12 bytes of RAM.

Chip differences with no behavioural dependency:
- PCA9557 IO0 is open-drain, while the TCA9554 is all push-pull. The firmware never relies on
  open-drain, and Relay_7 stays reserved anyway.
- PCA9557 polarity powers up `0xF0`, the TCA9554 `0x00`. Both are written `0x00`.
- The TCA9554 has an INT output instead of RESET. Neither pin is used.

The TCA9554 output latch powers up `0xFF` (bench reg1 = `0xFF`), like the XL9535. The existing
mandatory output-before-config order is therefore just as necessary for this chip. The
`IRelayPort` comment is updated to name both chips.

### D3. Kind probe (discriminator)
The probe runs only when the decision needs it. Pure helper:
`relayKindProbeNeeded(ackMask, setting)` is true iff the setting is `auto`, `xl9535` or `tca9554`,
exactly one of `0x20`..`0x27` ACKs, and the setting is not `auto` with `0x1F` also ACKing (that is
`both_found` without probing). It runs in `begin()` after the nine address probes and **before any
register write to any device**. At that one address it runs this sequence:

1. Address-only probe (zero-length write) → must ACK.
2. Pointer-only write of `0x03` (control: the TCA9554 and the XL9535 both have it) → must ACK.
3. Pointer-only write of `0x06` (discriminator) → ACK or NACK.
4. Address-only probe → must ACK.

Pure classification `relayKindProbeClassify(a1, p3, p6, a2)`:
- all four ACK → `XL9535`
- `a1`, `p3`, `a2` ACK and `p6` NACKs → `TCA9554`
- anything else → `INCONCLUSIVE`

The sequence runs **twice** (owner decision, 2026-12-18). `relayKindProbeCombine(r1, r2)` returns `r1` when `r1 == r2`, and
`INCONCLUSIVE` otherwise.

Why each step:
- Steps 1 and 4 are needed because a pointer NACK and an address NACK both return error 4 on this
  core (bench). Only an ACK of the bare address just before and just after shows that the device
  itself was there and only the pointer was refused.
- Step 2 is a positive check on the TCA9554 verdict. A device or bus that refuses every pointer
  write gives `INCONCLUSIVE`, not "TCA9554".
- The second run guards against a single glitch flipping step 3.

A "pointer-only write" sends the address, one command byte and STOP. It changes nothing but the
chip's internal command pointer, which every later driver transaction sets again explicitly. No
data byte is ever sent, so no register can change. The cost is eight short transactions at boot,
under 2 ms at 100 kHz. The probe is implemented as a raw `Wire1` transaction in `RelayController`
(or a static helper), not through an `IRelayPort` method. The interface stays one-register-per-call
and the probe needs no chip object.

### D4. Decision law
`relayBoardDecide(ackMask, setting, probe)`. `probe` ∈ {`NOT_RUN`, `XL9535`, `TCA9554`,
`INCONCLUSIVE`}, and `NOT_RUN` is treated as `INCONCLUSIVE` wherever the probe was needed.
"one" / "≥2" below count the ACKs in `0x20`..`0x27`.

| Setting | Bus | Probe | Result |
|---------|-----|-------|--------|
| any | nothing ACKs | — | `none_found` |
| auto | `0x1F` only | — | PCA9557 @`0x1F` |
| auto | `0x1F` + any | — | `both_found` (probe not run) |
| auto | ≥2 | — | `multiple_xl9535` |
| auto | one | XL9535 | XL9535 @addr |
| auto | one | TCA9554 | TCA9554 @addr |
| auto | one | inconclusive | **`kind_unknown`**: never a guess, nothing written |
| pca9557 | `0x1F` | — | PCA9557 (others ignored, no probe) |
| pca9557 | no `0x1F` | — | `cfg_mismatch` |
| xl9535 | none | — | `cfg_mismatch` |
| xl9535 | ≥2 | — | `multiple_xl9535` |
| xl9535 | one | XL9535 | XL9535 @addr |
| xl9535 | one | TCA9554 | **`cfg_mismatch`** |
| xl9535 | one | inconclusive | XL9535 @addr (manual fallback, warning logged + journaled) |
| tca9554 | none | — | `cfg_mismatch` |
| tca9554 | ≥2 | — | `multiple_xl9535` |
| tca9554 | one | TCA9554 | TCA9554 @addr |
| tca9554 | one | XL9535 | **`cfg_mismatch`** |
| tca9554 | one | inconclusive | TCA9554 @addr (manual fallback, warning logged + journaled) |

As today, `0x1F` is ignored under `xl9535` / `tca9554`.

**Manual contradicting the probe → `cfg_mismatch`** (owner decision, 2026-12-18). Today `cfg_mismatch` means "the manual
selection contradicts the bus", and a positive probe verdict is bus evidence of the same kind as an
ACK. A fault with a clear reason is safer and more legible than driving a chip with the wrong
driver and the wrong routing table. The cost is that the manual setting cannot override a probe
that misreads a real chip. That is acceptable only after task 9.1 proves the probe on an XL9535.
If 9.1 fails, this row must go back to the owner before release.

**Manual with an inconclusive probe → the manual kind is used, with a log and journal warning**
(owner decision, 2026-12-18). This is the manual fallback for when auto-detect cannot decide. The wrong-kind analysis (D6) shows that a wrong manual
choice still cannot energize a relay.

### D5. Re-detection only at boot
The probe and the decision run only in `begin()`. Recovery while faulted keeps re-initializing the
**latched** port and never re-probes or switches kind. This is consistent with today's "detection
faults are never retried" and with "a changed setting applies after reboot". A board swapped while
powered is a reboot matter, as it already is for PCA9557 ↔ XL9535.

### D6. Wrong-kind safety analysis
The question is what each init sequence does on the other chip if the decision were ever wrong.
This covers a manual choice with an inconclusive probe, or a probe misread.

**XL9535 driver on a TCA9554.** `initPort(0x00)` writes:
1. reg `0x02` = `0x00`. On the TCA9554 this is the **polarity** register, so it is harmless.
2. reg `0x04`. The TCA9554 NACKs this pointer, so the init stops at step "polarity".

Config (reg `0x06`, NACKed anyway) is never reached. The TCA9554 config stays `0xFF` (all
inputs) and the 10K gate pull-downs hold every relay off. The result is `init_failed`, and the
recovery repeats the same two writes every second with the shadow as seed. The shadow stays `0x00`
because every setter is a no-op while faulted. **No relay can energize.**

**TCA9554/PCA9557-style driver on an XL9535.** `initPort(0x00)` writes:
1. reg `0x01` = `0x00`. This is input port P1, read-only, and the write is ignored.
2. reg `0x02` = `0x00`. This is the **P0 output latch**, which goes all-off.
3. reg `0x03` = `0x00`. This is the P1 output latch. P1 is unused and still all inputs.
4. It reads reg `0x00`, the P0 pins.

P0 config (reg `0x06`) is **never written**, so P0 stays all inputs and no relay can be driven.
The pin read may or may not equal `0x00`, depending on the K8V5 input levels with P0 floating
behind its opto drivers. If it does, the init "verifies" falsely. The first relay command then
writes reg `0x01` (ignored), reads P0 pins ≠ value, and raises the relay fault, so the error
surfaces at first use. If the read does not equal `0x00`, the result is `init_failed`. Either way
**no relay can energize**. The output latch even ends up `0x00`. The fault is detected, never
silent energization. A wrong routing table would only matter if config were ever written, and it
is not.

**PCA9557 driver at `0x1F`.** Unchanged. `0x1F` is never a TCA9554 or an XL9535 (different
address block).

**The probe itself** sends no data byte, so it cannot change any register on either chip.

The existing pin write-verify, starter escalation and re-init-while-faulted apply unchanged to the
new kind, because they live in `RelayController` / `IRelayPort` and are chip-agnostic.

### D7. Masks for the TCA9554 table
`RELAY_TABLE_TCA9554 = {0x10, 0x20, 0x40, 0x80, 0x01, 0x02, 0x04, 0x08}`, with
`static_assert(relayTableIsPermutation(...))`. The function masks are pinned per branch:

| Function | aztec set → mask | master (quad) set → mask |
|----------|------------------|--------------------------|
| Ignition | {1} → `0x10` | {1,2} → `0x30` |
| Starter | {2} → `0x20` | {3} → `0x40` |
| Front light | {3} → `0x40` | {4} → `0x80` |
| Lock | {4,5,6} → `0x83` | {5,6} → `0x03` |
| Washer | {8} → `0x08` | {8} → `0x08` |
| Reserved | {7} → `0x04` | {7} → `0x04` |

Relay_7 (IO2 here) stays reserved and the washer stays Relay_8. Unlike the PCA9557 board, Relay_7
on this board is a push-pull output, but the reservation is kept (project rule).

### D8. Branch plan (owner decision, 2026-12-18)
Implement on `master`, then merge `master` into `aztec`, keeping each branch's per-vehicle mask
assertions. Firmware 1.6.9 on both branches. The code check behind this decision:
`git diff aztec master -- include/RelayBoardLaw.h src/RelayController.cpp include/RelayController.h`
shows the **detection and driver code is identical**. The differences are:
- per-vehicle masks and their static_asserts (aztec lock Relay_4+5+6, quad Relay_5+6);
- the aztec-only `RelayController::isStarterEnergized()`;
- comment wording.

So a plain `master` → `aztec` merge carries the change. The merge must keep each branch's pinned
mask assertions, the same care the governor defaults need. This also follows the project rule:
master → aztec is a merge, aztec → master is cherry-pick only.

## Alternatives considered
- **Manual setting only (no auto-detect).**
  - Simplest, and it was considered as the fallback.
  - Rejected as the only path. A Relay_v2 board under the default `auto` would be latched as an
    XL9535 and fail. A swapped board would need a web visit before relays work.
  - The manual setting is kept as the fallback (D4).
- **Distinguish by address strap (e.g. "`0x27` = TCA9554").**
  - Rejected. Both chips can sit on any of `0x20`..`0x27`, and an XL9535-K8V5 strapped to `0x27`
    would be mis-driven.
  - It would also turn a solder strap into a silent type selector.
- **Write-based probing (write a register and read it back).**
  - Rejected. It writes to an unknown chip before its kind is known. For example, writing
    register `0x02` on an XL9535 sets its output latch, and writing `0x03` on a TCA9554 changes
    its config.
  - That breaks the "no data write before the decision" invariant, which is the point of the design.
- **Read-based probing (pointer + read of register `0x06`, as the bench diagnostic did).**
  - It gives the same information: the bench verdict was the ACK/NACK of the pointer byte. That
    byte is sent identically in a pointer-only write, before the master issues STOP or a repeated
    start.
  - The read phase adds traffic and a second place to fail, so the firmware uses the minimal
    pointer-only form.
- **Probing pointers `0x04` / `0x05` / `0x07` as well.**
  - Not needed. `0x06` is the register the XL9535 driver already writes successfully (bench), so
    its ACK is the best-founded.
- **Defaulting an inconclusive `auto` probe to XL9535 (legacy behaviour).**
  - Rejected as a guess. D6 shows it would be safe but not working on a TCA9554, and the project
    rule is "never a guess".

## Risks / Trade-offs
- **An XL9535 (or clone) NACKs a pointer-only `0x06` write.** `auto` would then report TCA9554 →
  mis-driven but safe (D6), and a manual `xl9535` would hit `cfg_mismatch`. Mitigation: bench task
  9.1 gates release. If it fails, the `cfg_mismatch` rule in D4 goes back to the owner.
- **The ESP32 I2C driver logs or resets after a NACKed pointer.** On the bench the following
  address probes ACKed, and 4000 later reads had zero errors. Error 4 is not bus evidence for
  `I2cBusRecovery` (`src/I2cBusRecovery.cpp:24-26`), so no bus restart is triggered.
- **A clean `auto` boot on XL9535 hardware now depends on eight more transactions.** A flaky bus
  that previously gave XL9535 now gives `kind_unknown`, so the relays stay off. That is the
  intended fail-safe. The operator can pick `xl9535` manually.
- **Archive conflict.** `add-headlight-washer-relay` (active) also modifies `mavlink-interface`
  "Vehicle Command Queries", and its gpio-expander deltas modify "Relay Output Expander" and "Relay
  Port Mask Construction". This change therefore adds the Relay_v2 table and masks as a new
  requirement instead of editing those two. Its "Vehicle Command Queries" delta is built on the
  washer text. Archive the washer change first.

## Migration Plan
- No migration. Existing NVS values 0..2 keep their meaning, and value 3 is new.
- A downgrade with value 3 stored reads `auto`. That is the existing out-of-range rule, and the key
  is not rewritten.
- Rollback = flash 1.6.8. A Relay_v2 board is then unusable again but safe (D6).

## Owner Decisions (2026-12-18)
The owner answered all five questions. None are open.
1. **Manual `xl9535` / `tca9554` setting contradicted by a positive probe verdict:** `cfg_mismatch`
   fault, relays not driven (D4).
2. **Branch:** implement on `master`, then merge `master` into `aztec`, keeping each branch's
   per-vehicle mask assertions. Firmware 1.6.9 on both (D8).
3. **Manual setting with an inconclusive probe:** the manual kind is used, with a log and journal
   warning (D4).
4. **Probe repetitions:** the probe runs twice and both runs must agree, otherwise inconclusive
   (D3).
5. **Web selector label:** "TCA9554 (Relay_v2)".

Still gating release: bench task 9.1 (the probe on a real XL9535, not yet measured). If pointer
`0x06` NACKs there, decision 1 goes back to the owner before release.
