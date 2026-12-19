# ESP32-S3 GPIO Pinout — Custom Control Board "Control_v0"

**Hardware:** custom control PCB `Control_v0` — ESP32-S3-WROOM-1U (external antenna), `qio_qspi` mode
**Vehicle (branch `master`):** the quad bike — the ODES JUNGLECROSS 800 EFI/EPS buggy on the same board is documented on `aztec`
**Schematic:** `Control_v0.PrjPcb` (7 sheets, Altium) — Alexandr Tulusha, 14.06.2026
**Companion boards:** `Buck Boost.PrjPcb` (→ X10), `Relay.PrjPcb` (→ **X15 / I2C2**, bench-verified)
**Pin Definitions:** `include/Constants.h`
**Supersedes:** [`GPIO_PINOUT_S3.md`](GPIO_PINOUT_S3.md) (ESP32-S3-DevKitC-1 + hand wiring)

---

## Contents

1. [Board Overview](#1-board-overview)
2. [Complete Pin Assignment — All GPIO](#2-complete-pin-assignment--all-gpio)
3. [Connector Reference](#3-connector-reference)
4. [Peripheral / Bus Summary](#4-peripheral--bus-summary)
5. [Opto-Isolated Input Assignment](#5-opto-isolated-input-assignment)
6. [Relay Board Assignment](#6-relay-board-assignment)
7. [24V Boost Subsystem](#7-24v-boost-subsystem)
8. [⚠ Warnings & Bring-Up Checklist](#8--warnings--bring-up-checklist)
9. [Firmware Migration Summary](#9-firmware-migration-summary)

---

## 1. Board Overview

`Control_v0` replaces the ESP32-S3-DevKitC-1 plus hand wiring with a single control PCB.

| Item | Detail |
|------|--------|
| Module | ESP32-S3-WROOM-1U (u.FL / external antenna) |
| Programming & console | USB-C, native USB (GPIO19/20), USB-CDC console |
| Analog current sense | 8× BTS7960 IS channels → CD4051 8:1 mux → GPIO3 (ADC1) |
| Digital inputs | 8× 5V opto-isolated (PC817) → PCA9557 U10 on **I2C2** (scan-verified, §4) |
| Relays | off-board `Relay` PCB — 8× SRD-12VDC + PCA9557 @ 0x1F on **X15 / I2C2** (scan-verified, all relay functions bench-tested) |
| 24V rail | off-board `Buck Boost` PCB — TL494 two-phase 12V→24V, 0-26V / 0-15A, INA180 current sense (X10) |
| CAN | MCP2515 + TJA1051T/3, **8 MHz** crystal |
| Wired LAN (future) | CH9121T + RJ45 (X18) on UART0 (R63/R64 fitted on the quad board; on the aztec board they are removed and UART0 drives the steering VESC) |

**Firmware strategy — HARD SWITCH.** `include/Constants.h` will be rewritten to this map; DevKit wiring
is no longer supported on this branch. The implementation lands as a separate OpenSpec change — this
document is the wiring / pin reference only.

---

## 2. Complete Pin Assignment — All GPIO

| GPIO | Board net / connector | New firmware function | Old (DevKit) function | Status |
|------|-----------------------|-----------------------|-----------------------|--------|
| **0** | BOOT button, Prog X1 pin 6; LED3 via BSS138 VT3 (active high) | Boot strap + system LED (optional) | FREE | NEW ⚠ strapping |
| **1** | I2C1 SDA — X14 header, **no device fitted** (`Wire` not started) | `PIN_I2C1_SDA` — defined, unused | FREE | MOVED (was 41) |
| **2** | I2C1 SCL — same bus | `PIN_I2C1_SCL` — defined, unused | FREE | MOVED (was 42) |
| **3** | CD4051 8:1 mux common out (Analog_1..8 = BTS7960 IS) | `PIN_ADC_IS_MUX` — ADC1 | `PIN_THROTTLE_PWM` | NEW (input only) |
| **4** | PWM_1 → X6 pin 2 (L_PWM) | `PIN_VESC_TX` — UART2 TX | same | UNCHANGED |
| **5** | PWM_2 → X6 pin 3 (R_PWM) | `PIN_VESC_RX` — UART2 RX | same | UNCHANGED |
| **6** | PWM_3 → X7 pin 2 (L_PWM) | `PIN_BRAKE_LPWM` — LEDC ch5 | same | UNCHANGED |
| **7** | PWM_4 → X7 pin 3 (R_PWM) | `PIN_BRAKE_RPWM` — LEDC ch4 | same | UNCHANGED |
| **8** | Opto-isolated input via 6N137 (X2, ex-"S-BUS") | `PIN_SPEED_SENSOR` — driveline speed (PCNT) ⚠ inverted, see §3/§8.9 | `PIN_MAVLINK_RX` | RE-PINNED |
| **9** | 24V rail via 200K/24K divider | `PIN_ADC_24V` — ADC1 | `PIN_TRANS_SERVO` | NEW feature |
| **10** | Hall_3 channel A (X5) | spare | `PIN_CAN_CS` | SPARE |
| **11** | Hall_3 channel B (X5) | spare | `PIN_CAN_MOSI` | SPARE |
| **12** | Hall_2 channel A (X4) | spare | `PIN_CAN_SCK` | SPARE |
| **13** | Hall_2 channel B (X4) | spare | `PIN_CAN_MISO` | SPARE |
| **14** | Hall_1 channel A (X3) | spare — 5V hall channel (×0.65 divider) | `PIN_BRAKE_SENSOR` | SPARE |
| **15** | PWM_5 → X8 pin 2 (L_PWM) | `PIN_THROTTLE_PWM` — LEDC ch1, 50 Hz | `PIN_MAVLINK_TX` | MOVED (was 3) |
| **16** | PWM_6 → X8 pin 3 (R_PWM) | `PIN_TRANS_SERVO` — LEDC ch2, 50 Hz | FREE | MOVED (was 9) |
| **17** | PWM_7 → X9 pin 2 (L_PWM) | `PIN_MAVLINK_TX` — UART1 TX → Pixhawk RX | `PIN_STEER_RPWM` (freed) | MOVED (was 15) |
| **18** | PWM_8 → X9 pin 3 (R_PWM) | `PIN_MAVLINK_RX` — UART1 RX ← Pixhawk TX | `PIN_STEER_LPWM` (freed) | MOVED (was 8) |
| **19** | USB D− → USB-C | Native USB / USB-CDC console | `PIN_GEAR_REVERSE` | NEW (USB) |
| **20** | USB D+ → USB-C | Native USB / USB-CDC console | `PIN_GEAR_NEUTRAL` | NEW (USB) |
| **21** | Hall_1 channel B (X3) | spare — 5V hall channel (×0.65 divider) | `PIN_GEAR_LOW` | SPARE |
| **35** | not connected | — | FREE | N/C |
| **36** | not connected | — | `PIN_RELAY1` | N/C (→ relay board) |
| **37** | not connected | — | `PIN_RELAY2` | N/C (→ relay board) |
| **38** | MCP2515 INT | `PIN_CAN_INT` — wakes the CAN task (FALLING edge, input pull-up), 2 ms polling fallback (fw 1.5.38) | `PIN_RELAY3` | NEW |
| **39** | MCP2515 SPI CS | `PIN_CAN_CS` (engine ECU + Bosch LWS steering-angle sensor on one bus) | `PIN_WHEEL_LOCK` | MOVED (was 10) |
| **40** | MCP2515 SPI CLK | `PIN_CAN_SCK` | FREE | MOVED (was 12) |
| **41** | MCP2515 SPI MISO | `PIN_CAN_MISO` | `PIN_STEER_SDA` | MOVED (was 13) |
| **42** | MCP2515 SPI MOSI | `PIN_CAN_MOSI` | `PIN_STEER_SCL` | MOVED (was 11) |
| **43** | UART0 TX → Prog X1 (510Ω R13) **and** CH9121T RXD1 (100Ω R63) | RESERVED — future wired LAN (no console, no log output) | console TX | RESERVED ⚠ shared |
| **44** | UART0 RX ← Prog X1 (510Ω R14) **and** CH9121T TXD1 (100Ω R64) | RESERVED — future wired LAN | console RX | RESERVED ⚠ shared |
| **45** | `CFG_CH9121T` via BSS138 | LAN config-mode toggle — unused until LAN enabled | FREE | RESERVED ⚠ strapping |
| **46** | `Bust_On/OFF` → X10 pin 1 | `PIN_BOOST_EN` — boost enable output | FREE | NEW ⚠ strapping |
| **47** | I2C2 SCL (BSS138 level shift) | On-board U10/U2 + X15 bus SCL (relay board) | `PIN_GEAR_HIGH` | NEW |
| **48** | I2C2 SDA (BSS138 level shift) | On-board U10/U2 + X15 bus SDA (relay board) | FREE | NEW |

> GPIO2 was the pin proposed by the pending `add-hall-speed-sensor` change. On this board GPIO2 is
> I2C1 SCL, and Hall_1 (GPIO14) is scaled for **5V** sensors — the fitted driveline sensor outputs
> **12V**, so the speed sensor lands on **GPIO8**, the 6N137 opto-isolated input on X2. The opto path
> is current-driven and galvanically isolated, so 12V is handled with one external series resistor.
> See warning 9 and §3 (X2). S-BUS as an RC-receiver input is dropped for good.

---

## 3. Connector Reference

| Connector | Purpose | Pinout |
|-----------|---------|--------|
| **X1** | Prog / programming header | 3V3, RESET, GND, TxD (GPIO43), RxD (GPIO44), BOOT (on aztec this header carries the steering VESC on UART0) |
| **X2** | Driveline speed sensor (12V), opto-isolated | 1 = In+, 2 = In− → 470Ω `R22` → 6N137 LED → open-collector output + pull-up → **GPIO8**. ⚠ **Inverted** (LED on → GPIO8 low) and ⚠ **needs an extra series resistor** — see below |
| **X3** | Hall 1 — spare | 1=5V, 2=Hall A (GPIO14), 3=Hall B (GPIO21), 4=GND |
| **X4** | Hall 2 — spare | 1=5V, 2=Hall A (GPIO12), 3=Hall B (GPIO13), 4=GND |
| **X5** | Hall 3 — spare | 1=5V, 2=Hall A (GPIO10), 3=Hall B (GPIO11), 4=GND |
| **X6** | VESC steering (UART2) | 1=5V(fused), 2=L_PWM → **VESC RX** (GPIO4 TX), 3=R_PWM → **VESC TX** (GPIO5 RX), 4/5=IS n/c, 6=GND |
| **X7** | Brake BTS7960 | 1=5V(fused), 2=L_PWM (GPIO6), 3=R_PWM (GPIO7), 4=L_IS, 5=R_IS, 6=GND |
| **X8** | Servos | 1=5V(fused, servo supply), 2=throttle PWM (GPIO15), 3=transmission PWM (GPIO16 — HappyModel Super400 Plus on the quad), 4/5=IS, 6=GND |
| **X9** | MAVLink → Pixhawk TELEM | 2 → Pixhawk RX (GPIO17 TX), 3 ← Pixhawk TX (GPIO18 RX), 6=GND. ⚠ **Do NOT connect pin 1 (5V)**; leave 4/5 unconnected |
| **X10** | Buck Boost board | 1 = Boost On/Off (GPIO46), 2 = GND, 3 = +24V measure → divider → GPIO9 |
| **X11** | Power in | 3× +12V, 3× GND (main 12V input) |
| **X12** | LAN UART2 | CH9121T's second UART — LAN-side, **not** an ESP UART |
| **X13** | CAN | CANL, GND, CANH — TJA1051T/3, split termination 2×60Ω + 47n, common-mode choke. One 500 kbit/s bus shared by the **engine ECU** (OBD-II) and the **Bosch LWS steering-angle sensor** (0x305) — see §4 "SPI (CAN)" for termination |
| **X14** | I2C1 header — **empty** (no device fitted; `Wire` is not started). Kept as the relay-board contingency | VCC 3V3, SDA (GPIO1), SCL (GPIO2), GND |
| **X15** | I2C2 header — relay board @ 0x1F, **working / bench-verified** | VCC, SDA (GPIO48), SCL (GPIO47), GND. ⚠ *History:* on the first assembled board this connector passed no signals until rework in the `FB3`/`FB4` ferrite area — **check that area first on any board copy that shows a silent X15** |
| **X16** | Opto inputs | In1..In4 (In_Plus / In_Minus pairs) + GND |
| **X17** | Opto inputs | In5..In8 (In_Plus / In_Minus pairs) + GND |
| **X18** | Ethernet | RJ45 (CH9121T) |
| **USB-C** | Flashing + console | Native USB (GPIO19/20), USB-CDC |

(The aztec buggy's transmission servo, a GXservo HS-1005SGT, is limited to 16.8 V and must never be
fed from the 24V boost rail — documented on `aztec`.)

**Hall input conditioning (X3/X4/X5):** ferrite bead (1 kΩ @ 100 MHz) → 1.2K / 2.2K divider (×0.65)
→ PESD3V3L1UA TVS + 100n. Designed for **5V** sensors. All three channels are **spare** — the
driveline speed sensor is a 12V type and uses the X2 opto input instead.

**Speed-sensor input conditioning (X2, 6N137):** `X2.1 / X2.2` → 470Ω `R22` → 6N137 LED →
open-collector output with pull-up → **GPIO8**. Current-driven and galvanically isolated, so a 12V
sensor is safe with the series resistor below. The output is **inverted** (LED conducting pulls GPIO8
low) — irrelevant for pulse counting, but PCNT must be configured on one chosen edge with the
inversion noted.

> ⚠ **REQUIRED — extra series resistance for a 12V sensor.** At 12V the stock 470Ω `R22` alone gives
> ≈22 mA of LED current, slightly **over the 6N137's 20 mA absolute maximum**. Add **560Ω–1kΩ in
> series in the sensor cable** (preferred; ≈7–10 mA, inside the 6–15 mA sweet spot), or rework `R22`
> to 1kΩ on the board.
>
> Wiring by sensor type:
> - **Push-pull 12V sensor:** sensor signal → `X2.1` (series R in line), sensor GND → `X2.2`.
> - **Open-collector (NPN) sensor:** +12V through the series R → `X2.1`, sensor output → `X2.2`
>   (the sensor sinks the LED current).

> ✅ **Bench-verified 2026-08-14.** The fitted sensor is a **toothed-ring** type (not discrete
> magnets), configured as **70 pulses per wheel revolution** (measured 69.4 = 347 pulses over 5
> revs; the ring is a round 70 teeth), wired per the **open-collector NPN** diagram above. The series resistor is **required** and its value was tuned on
> the bench. **Failure signature:** with too little LED current the 6N137 output does not swing fully
> and sits at an invalid logic level around **~1.7 V** — GPIO8 never registers a clean edge and PCNT
> counts nothing. Drop the series resistance until the output is a solid rail-to-rail swing (staying
> inside the 6–15 mA LED window).

**BTS7960 IS conditioning (X7/X8 pins 4/5 and all Analog_1..8):** 4.7K series + 10K to GND +
BAV199 clamp + 100n, into the CD4051 mux.

**CD4051 current-sense mux (U1) and its control expander U2 — sampled since 1.6.10** (change
add-brake-current-contact-control, `BrakeCurrentSense`). U1 runs from 3V3 (VCC pin 16, C3 100n +
C4 4.7µ), VEE (pin 7) and GND (pin 8) at GND; its common output (net "Analog") goes to GPIO3
(`PIN_ADC_IS_MUX`, ADC1, `ADC_11db`). The select / enable lines come from PCA9557 **U2 @ 0x1C**
(`PCA9557_ADDR_IS_MUX`, A2A1A0 = 100) on I2C2 (Control_v0.PDF sheet 2):

| U2 pin | CD4051 | Constant | Pull-up |
|--------|--------|----------|---------|
| IO2 | INH (pin 6), high = all channels off | `IS_MUX_BIT_INH` 2 | R3 10K → 3V3 |
| IO5 | A (pin 11) | `IS_MUX_BIT_A` 5 | R4 10K → 3V3 |
| IO6 | B (pin 10) | `IS_MUX_BIT_B` 6 | R5 10K → 3V3 |
| IO7 | C (pin 9) | `IS_MUX_BIT_C` 7 | R6 10K → 3V3 |
| IO0 / IO1 / IO3 / IO4 | not connected (driven low as outputs) | — | — |

With the pull-ups the mux is disabled (INH high) from power-on until U2 is configured. The firmware
writes the output register `0x04` (mux off) **before** the configuration register `0x00` (all
outputs), reads both back, and afterwards writes U2 only when the brake drive direction asks for the
other channel (one write + read-back). Not yet measured on a board with a meter (task 0.2 of the
change).

| Mux channel | Input net | Source | Firmware use |
|-------------|-----------|--------|--------------|
| CH0 | Analog_2 | — | not used |
| **CH1** | Analog_3 | **X7 L_IS** (brake BTS7960, LPWM half-bridge) | brake **retract** current (`IS_MUX_CH_BRAKE_RETRACT`, output byte `0x20`) |
| **CH2** | Analog_4 | **X7 R_IS** (brake BTS7960, RPWM half-bridge) | brake **extend** current (`IS_MUX_CH_BRAKE_EXTEND`, output byte `0x40`) |
| CH3 | Analog_1 | — | not used |
| CH4 | Analog_8 | — | not used |
| CH5 | Analog_5 | — | not used |
| CH6 | Analog_7 | — | not used |
| CH7 | Analog_6 | — | not used |

Sampling: every 10 ms, 4 calibrated conversions averaged, the first sample after a channel switch
discarded; published as node mV (amps only as a display estimate, nominal 476 mV/A = 10 kΩ IS
resistor on the IBT-2 and kILIS 8500; the IBT-2's IS resistor marking is to be checked, "103"
expected). The other BTS7960 IS lines (X6 / X8 / X9) are not used.

---

## 4. Peripheral / Bus Summary

### UART Allocation

| UART | RX | TX | Baud | Purpose |
|------|----|----|------|---------|
| UART0 | 44 | 43 | — | **RESERVED** for CH9121T wired LAN (future). Console is USB-CDC; no log output on UART0 |
| UART1 | 18 | 17 | 115200 | MAVLink 2 ↔ Pixhawk TELEM (via X9) |
| UART2 | 5 | 4 | 115200 | VESC steering driver (Flipsky 75200) via X6 — unchanged |
| — | — | — | — | No UART is free for S-BUS; **S-BUS is dropped for good** and GPIO8 (X2 opto) is now the speed-sensor pulse input |

### I2C Allocation

| Bus | SDA | SCL | Speed | Devices |
|-----|-----|-----|-------|---------|
| I2C1 (`Wire`) | 1 | 2 | 100 kHz | **X14 header only — no device fitted**, so `Wire` is not started (`PIN_I2C1_SDA`/`PIN_I2C1_SCL` defined, unused). The steering angle sensor is on CAN |
| I2C2 (`Wire1`) | 48 | 47 | 100 kHz | **Both on-board PCA9557s plus the relay board.** Opto-input **U10 @ 0x1A** (A2A1A0 = 010); mux-control **U2 @ 0x1C** (A2A1A0 = 100; driven since 1.6.10 — current-sense channel select, §3); external relay board **@ 0x1F** on header X15. Opened once in `setup()` with a 20 ms transaction timeout; afterwards only the main-owned `I2cBusRecovery` routine restarts it (see "I2C2 timeout and bus unlock") |

> ⚠ **EMPIRICAL — established by live `i2cdetect`-style scans on the assembled board, and it
> overrides the schematic reading.** The schematic's port names suggested the opto-input expander
> **U10 was on I2C1**; the scans show **both** on-board expanders (U10 @ 0x1A *and* U2 @ 0x1C)
> answering on **I2C2 (GPIO47/48)**, and nothing on-board answering on I2C1. Trust the copper.
>
> The expected boot scan of I2C2 is **0x1A, 0x1C, 0x1F** — the two on-board expanders plus the
> relay board on X15 (I2C1 is not scanned: nothing is fitted on X14). With the XL9535-K8V5 board
> (§6a) the relay board answers at one of `0x20`..`0x27` instead (default `0x20`); with the Relay_v2
> TCA9554 board (§6b) at one of `0x20`..`0x27` too (as built **`0x27`**: `0x1A 0x1C 0x27`). The boot
> scan hint names all three boards. *History:* firmware 1.2.0 had
> two AS5600 steering sensors (0x36 on X14 and on X15); since 1.3.0 the steering angle comes from a
> Bosch LWS sensor on CAN and both are removed. `RelayController` is constructed with `Wire1` in `src/main.cpp`, and the relay
> board keeps its as-shipped **0x1F** strap (it collides with neither 0x1A nor 0x1C).
>
> ⚠ *History (relevant to any board copy):* on the first assembled board X15 passed no signals at
> all — a device on X15 never answered while the same device answered immediately on X14, twice.
> It was fixed by rework in the **`FB3`/`FB4` ferrite area**; check there first if X15 is silent on
> another board. If the connector is ever unusable, the relay board also runs on X14 → I2C1 (change
> the `RelayController` bus argument to `Wire` and start `Wire` on `PIN_I2C1_SDA`/`PIN_I2C1_SCL` in
> `setup()`; X14 is empty) — a contingency, not the current wiring.
>
> The expanders keep their own fail-safes — `BoardInputs` re-configures itself on its recovery cadence
> and `RelayController` verifies every write — and since firmware 1.5.26 one main-owned bus recovery
> (`I2cBusRecovery`) frees a stuck bus (below).

#### I2C2 timeout and bus unlock (firmware 1.5.26)

- **Timeout:** `Wire1.setTimeOut(I2C_TIMEOUT_MS)` (20 ms) right after every `Wire1.begin()`
  (`I2cBusRecovery::beginBus()`, used by `setup()` and by the recovery). The arduino-esp32 default
  is 50 ms; with the relay write retries a dead bus could hold the loop ≈ 300 ms, now ≈ 120 ms and
  only while faulted. A PCA9557 / XL9535 transaction at 100 kHz takes ≈ 0.3–0.5 ms.
- **Driver check (task 6.6):** the pinned core is arduino-esp32 **3.3.7** on ESP-IDF **5.5**, which
  compiles `esp32-hal-i2c-ng.c` — the IDF `driver/i2c_master.h` driver. `TwoWire::setTimeOut()` is
  passed unchanged as `xfer_timeout_ms` to `i2c_master_transmit` / `_receive` /
  `_transmit_receive` / `_probe`, so the 20 ms is honoured per transaction; a timeout surfaces as Wire
  error **5**. Note: on this driver a transmit NACK maps to Wire error **4** ("other"), and
  `requestFrom()` does not expose its error at all (the drivers record 6 = "read returned no data").
- **Single owner:** only `I2cBusRecovery::recover()` (`src/I2cBusRecovery.cpp`) may call
  `Wire1.end()` / `Wire1.begin()` after `setup()`; no expander driver does. It is called by the
  relay recovery path (before `initPort`, every `RELAY_RECOVER_MS` while faulted) and by
  `BoardInputs` after `BOARD_INPUT_UNLOCK_FAILS` (8, ≈ 200 ms) consecutive failed polls, rate-limited
  to one run per `I2C_RECOVER_MIN_MS` (1 s) across both.
- **Bus evidence only:** it acts when SDA or SCL reads low, or the last Wire error was a timeout (5).
  A plain NACK with both lines high (relay board unplugged) does **not** restart `Wire1` — only the
  device re-init runs — so the opto-input reader is not disturbed every second.
- **Unlock procedure:** `Wire1.end()`; if SDA is low and SCL high, SCL is driven open-drain for up to
  `I2C_UNLOCK_CLOCKS` (9) pulses (5 µs low / 5 µs high, ≈ 100 kHz), stopping as soon as SDA reads
  high, then a STOP (SDA low → SCL high → SDA high); then `Wire1.begin(48, 47, 100 kHz)` +
  `setTimeOut(20)`, then the caller's own device re-init. If SCL itself is held low no clocking is
  possible (`scl=0 released=0`). Bit-banging through the BSS138 shifter is valid: it is open-drain
  on both sides. Every run is journaled (`I2C W bus_stuck sda scl clocks released reinit by err runs`;
  identical unsuccessful runs at most once per minute) and counted (`i2c_unlock` in telemetry).

> I2C runs at **100 kHz** (`I2C_BUS_FREQ_HZ` in `include/Constants.h`). The relay board is at the end
> of a cable run on X15, so signal-integrity margin beats bus speed; 400 kHz was tried and rejected.
> Going faster is a hardware change first (stronger pull-up), verified on the bench.

### SPI (CAN)

| Signal | GPIO |
|--------|------|
| CS | 39 |
| CLK | 40 |
| MISO | 41 |
| MOSI | 42 |
| INT | 38 (used since fw 1.5.38: FALLING edge wakes the `can_io` task; the task also polls every 2 ms, so a dead INT line only costs latency — telemetry `can_int` = `dead`) |

The MCP2515 crystal on this board is **8 MHz**; firmware already uses `MCP_8MHZ`
(`src/CANController.cpp`) — no clock change needed.

**One shared CAN bus (X13, 500 kbit/s):**

| Node | IDs | Notes |
|------|-----|-------|
| Engine ECU | requests `0x7DF`, replies `0x7E8`–`0x7EF` | OBD-II polling (RPM, coolant, ...) |
| Bosch LWS steering-angle sensor 0 265 005 486 (PSA 9650236180) | sends `0x305` (DLC 6, every 10 ms); config `0x7C0` | Mounted **directly on the steering shaft**. 12 V from the **ignition key** (switched), ground common with the board. Angle int16, 0.1°/bit, sensor + = left (firmware negates: + = right) |

- **Receive filters** (`applyRxFilters()`): RXB0 = mask `0x7F8` / filters 0–1 `0x7E8` (OBD-II
  replies); RXB1 = mask `0x7FF` / filters 2–5 `0x305` (steering angle only). Extended frames are
  rejected; RXB0 → RXB1 rollover stays on.
- **`0x7C0` is transmitted only by the "Set sensor zero" sequence**, with exactly `05 00`, ~100 ms,
  `53 30` (zero here, keep output ID `0x305`). Never `03 00`: it moves the sensor's output to ID
  `0x000`.
- The sensor latches a fault (code 9) beyond about **±600°**; only a 12 V power cycle — restarting
  the vehicle — clears it. Closed-loop steering is kept within ±550°.
- ⚠ **Termination:** the bus must have **exactly two 120 Ω terminators**, one at each end. With the
  power off, measure **≈ 60 Ω between CAN-H and CAN-L**; ≈ 40 Ω means three terminators (remove the
  one in the middle of the bus), ≈ 120 Ω means one is missing. Keep the stub to the sensor short.

### LEDC PWM Channels

| Channel | GPIO | Function | Frequency | Resolution |
|---------|------|----------|-----------|------------|
| 1 | **15** | Throttle servo | 50 Hz | 14-bit |
| 2 | **16** | Transmission servo | 50 Hz | 14-bit |
| 3 | — | FREE | — | — |
| 4 | 7 | Brake RPWM | 10 kHz | 8-bit |
| 5 | 6 | Brake LPWM | 10 kHz | 8-bit |
| 6 / 7 | — | Freed (former steering PWM) — **released**, GPIO17/18 now MAVLink | — | — |

Channel numbers are unchanged; only the throttle/transmission pins move to 15/16.

### ADC

| GPIO | Source | Scaling |
|------|--------|---------|
| 3 | BTS7960 IS current sense, 8 channels via CD4051 (channel select A/B/C + enable on PCA9557 U2, I2C2); sampled since 1.6.10 (brake CH1 / CH2, see §3) | per-channel 4.7K/10K + clamp |
| 9 | 24V boost rail | 200K/24K → V24 = Vadc × 224/24 ≈ **Vadc × 9.33** (24V → ~2.57V) |

### PCNT

| GPIO | Source |
|------|--------|
| 8 | Driveline speed sensor via the 6N137 opto input (X2) — re-pinned from GPIO2, then from GPIO14. Signal is **inverted** by the optocoupler; count on one edge (falling or rising — either works) |

---

## 5. Opto-Isolated Input Assignment

All inputs are 5V, PC817-isolated, each an `In_Plus` / `In_Minus` pair. They are read through
**PCA9557 U10 @ 0x1A on I2C2 (`Wire1`, GPIO47/48)** — not directly by GPIO. (Scan-verified: the
schematic port names implied I2C1, the copper says I2C2 — see §4.)

⚠ The schematic's `In1..In8 = bits 0..7` numbering does **not** hold for the gear channels — the
routing is not 1:1, exactly like the relay board in §6. The X16 gear lines land on port bits 0, 1, 6
and 7 (**bench-verified 2026-08-21** on the quad bike by sweeping the lever against a live raw dump).

**This is the quad bike assignment** (branch `master`): one line per gear. (The aztec buggy drives a
3-bit gear code on bits 0, 1 and 6 instead; that assignment is documented on `aztec`.)

| Port bit | Connector | Function | Asserted level |
|----------|-----------|----------|----------------|
| 0 | X16 | Gear NEUTRAL | **HIGH** |
| 1 | X16 | Gear REVERSE | **HIGH** |
| 6 | X16 | Gear LOW | **HIGH** |
| 7 | X16 | Gear HIGH | **HIGH** |
| 4 | X17 | Brake limit sensor ("released" endstop — 1000 ms overrun logic, I2C latency acceptable) | LOW (`BOARD_INPUT_ACTIVE_LOW`, **not** bench-verified) |
| 2, 3, 5 | X17 | Spare — never moved during the sweep | — |

The gear channels are **engaged-HIGH**: every wired gear opto conducts at rest (pin LOW) and
selecting a position *opens* exactly that one channel, driving its pin HIGH. Observed port bytes:
between positions `0x1C`, R `0x1E`, N `0x1D`, L `0x5C`, H `0x9C`.

This fails safe in both directions: losing the opto feed floats all four gear bits HIGH →
multiple-active → `GEAR_UNKNOWN`; mid-shift all four read LOW → none-active → `GEAR_UNKNOWN`.

---

## 6. Relay Board Assignment

`Relay.PrjPcb` — 8× SRD-12VDC relays (NO / COM / NC per relay), board powered from 12V, driven by its
own PCA9557 **@ 0x1F** (as-shipped straps A2A1A0 = 111 — kept, see warning 8). It sits on its
intended home **X15 / I2C2** and answers at 0x1F; every relay function below has been exercised on
the bench. **X4..X11 below are the RELAY BOARD's own connectors** — not the main board's X4/X5 Hall
headers in §3.

**This is the quad bike assignment** (branch `master`). The same relay PCB is wired differently on
the aztec buggy (single ignition relay, no front-wheel lock); that assignment is documented on
`aztec`. The PCB's IO routing below is identical on both vehicles.

| Relay | PCA9557 IO | Port bit | Connector | Function |
|-------|-----------|----------|-----------|----------|
| Relay_1 | **IO4** | `0b00010000` | X4 | Ignition / ECU line — **pair with Relay_2** |
| Relay_2 | **IO5** | `0b00100000` | X5 | Ignition / ECU line — **pair with Relay_1** |
| Relay_3 | **IO6** | `0b01000000` | X6 | Starter solenoid |
| Relay_4 | **IO7** | `0b10000000` | X7 | Front light |
| Relay_5 | **IO3** | `0b00001000` | X8 | Front-wheel lock — **pair with Relay_6** |
| Relay_6 | **IO2** | `0b00000100` | X9 | Front-wheel lock — **pair with Relay_5** |
| Relay_7 | **IO0** | `0b00000001` | X10 | Spare — off except in the web relay test; stays unused (see note) |
| Relay_8 | **IO1** | `0b00000010` | X11 | Headlight washer pump — timed pulse (since 1.6.3, both vehicles) |

> **Relay_7 stays unused** (owner decision 2026-11-25): it was faulty on some boards — likely because
> PCA9557 IO0 is that chip's only open-drain output (datasheet property; not verified on these
> boards). The headlight washer therefore went to Relay_8.

> ⚠ **The PCA9557 IO routing is NOT 1:1 with the relay numbers.** Verified from the `Relay.PrjPcb`
> schematic netlist: `Relay_1=IO4, Relay_2=IO5, Relay_3=IO6, Relay_4=IO7, Relay_5=IO3, Relay_6=IO2,
> Relay_7=IO0, Relay_8=IO1`. Do **not** "fix" firmware back to `Relay_N = bit N` — that mapping is
> wrong and would fire the starter when the front light is commanded. The firmware encodes this in
> the `RELAY_TABLE_PCA9557` table in `include/RelayBoardLaw.h`; `include/Constants.h` holds only
> relay-NUMBER sets (`RELAY_SET_*`), never per-relay bit indices.

Each function is a relay-number set in `include/Constants.h`, turned into a whole-port mask at boot
through the detected board's table. **Duplicate (paralleled) relays are intentional.** Two functions
are split across two relay contacts that always energize together:

| Function | Set (`include/Constants.h`) | PCA9557 mask | XL9535 mask | Relays |
|----------|-----------------------------|--------------|-------------|--------|
| Ignition / ECU line | `RELAY_SET_IGNITION` | `0b00110000` | `0b00000011` | Relay_1 (IO4 / P0.0) + Relay_2 (IO5 / P0.1) |
| Starter | `RELAY_SET_STARTER` | `0b01000000` | `0b00000100` | Relay_3 (IO6 / P0.2) |
| Front light | `RELAY_SET_FRONT_LIGHT` | `0b10000000` | `0b00001000` | Relay_4 (IO7 / P0.3) |
| Front-wheel lock | `RELAY_SET_WHEEL_LOCK` | `0b00001100` | `0b00110000` | Relay_5 (IO3 / P0.4) + Relay_6 (IO2 / P0.5) |
| Headlight washer | `RELAY_SET_WASHER` | `0b00000010` | `0b10000000` | Relay_8 (IO1 / P0.7) — timed pulse, only while the washer fitted switch is on (web, default off) |
| Spare | `RELAY_SET_RESERVED` | `0b00000001` | `0b01000000` | Relay_7 (IO0 / P0.6) — 0 except in the web relay test |

The front-wheel lock is **fitted** (`RELAY_WHEEL_LOCK_FITTED = 1`): the web `set_wheel_lock` command
and the GCS lock command drive it (MAVLink servo channel 7 until 1.5.33), telemetry bit0 reports
it. The fail-safe all-off leaves the lock in its last state.

**Harness wiring note.** The ignition/ECU load is wired to **X4 + X5**, the front-wheel lock to
**X8 + X9**, the starter solenoid to **X6**, the front light to **X7** and, where fitted, the
headlight washer pump to **X11**. Nothing is landed on X10. The whole 8-bit port is written from a single shadow byte and read back for verification,
so a paired relay can never be left half-energized by firmware.

**Web relay test (wiring check).** The web UI's *Relay Test* card has an on/off toggle for each of
the eight relays (`set_relay_test`), so the harness can be checked with a multimeter. A relay can be
switched ON only while the ignition is **OFF**, the light is off and the wheel lock is released. Each
relay of a pair is tested on its own (one contact drives the load, at most 30 s). Each test relay
switches off by itself after 30 s (`RELAY_TEST_TIMEOUT_MS`); the starter relay (Relay_3) after 2 s
(`RELAY_TEST_STARTER_MAX_MS`). Any ignition / crank / light-on / wheel-lock command, the fail-safe
all-off and a relay-board fault switch every test relay off immediately. The test bits go through
the same shadow byte and read-back as the functions; telemetry `relay_test` reports them
(bit0 = Relay_1 … bit7 = Relay_8).

### 6a. Alternative relay board: XL9535-K8V5

Off-the-shelf 8-relay board (5 V coils, optocoupler + FET per channel) with an **XL9535** 16-bit
expander (PCA9535/TCA9535-compatible). Only **port P0** is used; P1 is never written. One image
drives either board: the board is selected **once at boot** (NVS `relay`/`board`: auto | pca9557 |
xl9535, default auto — web *System → Relay board*), and any ambiguity (both boards, none, two XL9535
addresses, a manual choice that contradicts the bus) is a relay fault with every relay off.
Since firmware 1.6.9 the XL9535 shares `0x20`..`0x27` with the Relay_v2 TCA9554 board (§6b); under
`auto` it is used only when the read-only kind probe answers "XL9535".

| Item | Value |
|------|-------|
| Bus | X15 / I2C2 (`Wire1`), 100 kHz — same header as the PCA9557 board, one board at a time |
| 7-bit address | `0x20`..`0x27` via solder pads A0..A2, **default `0x20`** (collides with nothing on I2C2) |
| Registers (P0) | input `0x00`, output `0x02`, polarity `0x04`, config `0x06` (1 = input) |
| Power-on | output latch `0xFF`, config `0xFF` (all inputs) — **never enable outputs before writing the latch** (all eight relays, starter included, would pulse on); the firmware writes output → polarity → config, then checks the pins |
| Reset | no RESET pin; a VIN brown-out resets it to all-inputs → caught by pin read-back, re-initialized every 1 s |
| Expected boot scan | I2C2 = `0x1A 0x1C 0x20` |

**Wiring (hardware task — to be confirmed and recorded on the bench, tasks.md 1.1):** remove jumper
**J1**; feed **VIN** (logic + the board's I2C pull-ups) from the X15 I2C high-side **3.3 V** rail;
feed the **5V relay terminal** from a separate 5 V supply (8 × ≈70 mA ≈ 0.6 A); shared GND; no I2C
isolation.

| Relay | XL9535 bit | Function (quad bike) |
|-------|-----------|----------------------|
| Relay_1, Relay_2 | P0.0, P0.1 | Ignition / ECU line — paralleled pair |
| Relay_3 | P0.2 | Starter solenoid |
| Relay_4 | P0.3 | Front light |
| Relay_5, Relay_6 | P0.4, P0.5 | Front-wheel lock — paralleled pair |
| Relay_7 | P0.6 | Spare — off except in the web relay test; stays unused (see §6) |
| Relay_8 | P0.7 | Headlight washer pump — timed pulse (since 1.6.3) |

> ✅ **Mapping and polarity (identity, active-high) were bench-confirmed on 2026-11-07** on an
> XL9535-K8V5 @0x20 (firmware 1.5.24): every relay Relay_1..Relay_8 switched correctly from the web
> relay test, with pin read-back verified. Re-check on a different board revision (starter load
> disconnected): Output P0 = `0x01`, then Config P0 = `0xFE` → Relay_1 must click; walk
> `0x02`..`0x80`. A different result changes only `RELAY_TABLE_XL9535` in `include/RelayBoardLaw.h` (and, if
> active-low, the XL9535 driver).

### 6b. Relay_v2 (TCA9554)

The owner's own 8-relay board **Relay_v2**, built for the new Control_v1 control board; it also
works on Control_v0. Its expander is a TI **TCA9554**, which has the PCA9557 register layout, so the
firmware drives it with a thin subclass of the PCA9557 driver (`include/TCA9554Expander.h`).
Supported since firmware **1.6.9** (setting `tca9554`, web *System → Relay board* "TCA9554
(Relay_v2)", telemetry `relay_board` = `"tca9554"`, MAVLink hardware-version bits 16–23 = **3**).

| Item | Value |
|------|-------|
| Bus | X15 / I2C2 (`Wire1`), 100 kHz — one relay board at a time |
| 7-bit address | `0x20`..`0x27` by A2A1A0 straps; **as built `0x27`** (A2A1A0 = 111, 0 Ω straps). Same block as the XL9535-K8V5 |
| Registers | input `0x00`, output `0x01`, polarity `0x02`, config `0x03` (1 = input) — identical to the PCA9557. Every command byte from `0x04` up is NACKed. Multi-byte reads repeat the same register (no auto-increment) |
| Power-on (bench read-back) | output `0xFF`, polarity `0x00`, config `0xFF`, inputs `0x00` (10K gate pull-downs) → **every relay off at power-up**. Because the latch is `0xFF`, the output-before-config init order is mandatory, exactly as for the XL9535 |
| Outputs | **active-high, all push-pull** (IO → 100 Ω → AO3400 gate). Nothing relies on push-pull vs. the PCA9557's open-drain IO0 |
| Reset / INT | no RESET pin; the INT output is not used. Brown-out → back to all inputs → caught by pin read-back, re-initialized every 1 s (no re-probe) |
| Expected boot scan | I2C2 = `0x1A 0x1C 0x27` |

> ⚠ **Control_v1's X15 connector has the opposite pin order to Control_v0** (a Control_v0 PCB bug,
> fixed on v1). Relay cables made for Control_v0 must **not** be reused on Control_v1 — make or
> re-pin the cable for the board it goes to.

**Routing — bench-verified 2026-12-17** (a diagnostic firmware walked Relay_1..8 one at a time, two
passes; every write read back correctly on reg 1 and reg 0, zero I2C errors). ⚠ **Relays 5..8 differ
from the PCA9557 `Relay.PrjPcb` table** — never reuse `RELAY_TABLE_PCA9557` for this board; the
firmware table is `RELAY_TABLE_TCA9554` in `include/RelayBoardLaw.h`.

| Relay | TCA9554 IO | Port bit | Function (quad bike) | Mask |
|-------|-----------|----------|----------------------|------|
| Relay_1 | IO4 | `0x10` | Ignition / ECU line — pair with Relay_2 | ignition `0x30` |
| Relay_2 | IO5 | `0x20` | Ignition / ECU line — pair with Relay_1 | |
| Relay_3 | IO6 | `0x40` | Starter solenoid | starter `0x40` |
| Relay_4 | IO7 | `0x80` | Front light | light `0x80` |
| Relay_5 | **IO0** | `0x01` | Front-wheel lock — pair with Relay_6 | lock `0x03` |
| Relay_6 | **IO1** | `0x02` | Front-wheel lock — pair with Relay_5 | |
| Relay_7 | **IO2** | `0x04` | Spare — reserved, off except in the web relay test (project rule, although this output is push-pull) | reserved `0x04` |
| Relay_8 | **IO3** | `0x08` | Headlight washer pump — timed pulse | washer `0x08` |

The quad masks are pinned by `static_assert`s in `src/RelayController.cpp` (the aztec buggy's
assignment and masks are documented on `aztec`).

**Detection — the kind probe.** The XL9535 and the TCA9554 share `0x20`..`0x27`, so when exactly one
address there answers (and the setting is `auto`, `xl9535` or `tca9554`, and not `auto` with `0x1F`
also answering), `RelayController::begin()` runs a **read-only** probe at that address **before any
register write to any device**:

1. address-only probe (zero-length write) → must ACK;
2. pointer-only write of `0x03` (address + one command byte + STOP, **no data byte**) → must ACK;
3. pointer-only write of `0x06` → ACK = XL9535 (its P0 config register), NACK = TCA9554;
4. address-only probe → must ACK.

The sequence runs **twice** and both runs must agree; anything else is *inconclusive* (on this core a
pointer NACK and an address NACK both return Wire error 4, so only the address ACKs around step 3
prove the device was there). Decision: `auto` → the probed kind, or `kind_unknown` (no board, relays
off) when inconclusive; a manual `xl9535` / `tca9554` setting that the probe positively contradicts →
`cfg_mismatch`; a manual setting with an inconclusive probe → used as set, with a log + journal
warning (`RELAY W board_probe`). The log line `[RELAY] Kind probe @0x27: tca9554 (runs: steps 0xB /
0xB …)` shows each run's step ACKs (bit0 addr, bit1 ptr `0x03`, bit2 ptr `0x06`, bit3 addr). The
probe runs only at boot; the fault recovery never re-probes.

**Bench evidence (Relay_v2 on I2C2, 2026-12-17):** pointers `0x00`..`0x03` ACK, every pointer from
`0x04` up (`0x04`..`0x0F`, `0x80`, `0xFF`) NACKs, consistently in two register states; 2000 reads at
100 kHz and 2000 at 400 kHz with zero errors on `0x1A`, `0x1C` and `0x27`. ⚠ The XL9535 side of the
probe (pointer `0x06` ACKs) is **not yet measured** on a physical XL9535 — it rests on the register
map and on the firmware already writing register `0x06` successfully on a bench XL9535; bench task
9.1 measures it before `auto` is relied on with an XL9535.

A wrong-kind decision cannot energize a relay: the XL9535 driver on a TCA9554 stops at its polarity
write (`0x04` NACKs) and never reaches the config register; the TCA9554 driver on an XL9535 never
writes the XL9535's P0 config `0x06`, so P0 stays all-inputs. Both surface as `init_failed` or a
relay write-verification fault (native suite `test_relay_board`).

---

## 7. 24V Boost Subsystem

`Buck Boost.PrjPcb` — TL494 two-phase converter, 12V → 24V, adjustable 0-26V / 0-15A, INA180 current
sense.

| Aspect | Detail |
|--------|--------|
| Enable | GPIO46 → X10 pin 1 (`Bust_On/OFF`), 100K pulldown R7 on the control board |
| Measurement | X10 pin 3 → 200K/24K divider → GPIO9 (÷9.33) |
| Loads | Steering VESC (Flipsky 75200), Starlink, Nvidia Jetson, cameras |
| Firmware to add | Enable control (on at boot), rail-voltage telemetry, correlation with steering driver-ok |

A separate 7s LiFePO4 battery also exists in the vehicle power system.

---

## 8. ⚠ Warnings & Bring-Up Checklist

1. **GPIO43/44 are shared copper** between the Prog connector and the CH9121T. A device on the Prog
   connector and an active LAN chip are mutually exclusive — CH9121T TXD1 through 100Ω wins over the
   Prog header through 510Ω. Keep the LAN section unpopulated / held silent until UART0 is truly free.
   The firmware keeps runtime core/IDF log output off UART0 (USB-CDC only). (On the aztec board
   R63/R64 are removed and UART0 drives the steering VESC on X1.)
2. **Strapping pins:** GPIO0 (boot / LED), GPIO45 (`CFG_CH9121T`), GPIO46 (boost enable — 100K pulldown
   keeps the boost off through reset; verify there is no enable glitch at boot), GPIO3 (JTAG source
   select strap — used as an ADC **input only**, which is fine).
3. **PWM-header UART links (X6 VESC, X9 MAVLink)** run through BSS138 bidirectional level shifters with
   10K pull-ups to 5V, 1K series and 100pF. Verified workable at 115200: a logic low arrives at ~0.5V at
   the ESP, highs reach ~5V through ~11K into the peripheral (Pixhawk TELEM and VESC STM32 pins are
   5V-tolerant). **Do not raise the baud rate** (rise time ~1 µs) and keep cables short.
4. **X9 pin 1 (5V) must NOT be wired to Pixhawk TELEM 5V** — both ends are supply outputs.
5. **Hall inputs (X3/X4/X5) are scaled for 5V sensors** (×0.65 divider) and are all **spare**. A 12V
   push-pull signal would exceed the GPIO absolute maximum — this is why the 12V driveline speed
   sensor uses the X2 opto input instead (warning 9).
   - 12V open-collector sensor: power the sensor from 12V and pull the signal up to the connector's 5V
     pin with 4.7-10K.
   - True 12V push-pull: change that channel's 1.2K series resistor to ~6.8K — the channel then becomes
     12V-only.
6. **I2C2 level-shifter low-side rail** is jumper-selected by 0Ω `R16` (3V3) / `R18` (1V8). With the
   WROOM-1 in `qio_qspi` mode GPIO47/48 are 3.3V IOs — verify **R16 populated, R18 not**.
7. **Debug console is USB-CDC.** Add the `ARDUINO_USB_CDC_ON_BOOT=1` build flag (`platformio.ini`
   currently has no `build_flags` for it); use the serial monitor over USB-C.
8. **Relay-board PCA9557 address straps: as-shipped A2A1A0 = 111 → 0x1F, KEPT.** Any strap **except
   0x1A (U10) and 0x1C (U2)** is acceptable — those two are the on-board expanders on I2C2. The
   board ships at **0x1F**, which collides with neither, so there is **no rework to do**; the earlier
   "must be strapped 0x18" instruction is withdrawn. `PCA9557_ADDR_RELAYS` is 0x1F.
   - The board lives on **X15 (I2C2)** and the firmware constructs `RelayController` with `Wire1`.
     A boot scan of I2C2 shows **0x1A, 0x1C, 0x1F** (or **0x1A, 0x1C, 0x20** with the XL9535-K8V5
     board of §6a instead).
   - ⚠ **X15 needed rework on the first assembled board.** As delivered it passed no I2C signals at
     all (a device on X15 never answered, while the same device answered immediately on X14). The
     fix was in the **`FB3`/`FB4` ferrite area** of the X15 SDA/SCL run — **check there first** on
     any board copy whose X15 is silent (continuity check, bridge/populate). If a connector is ever
     beyond repair, the relay board also works on X14 (I2C1) with `RelayController` constructed on
     `Wire` — contingency only.
   - ⚠ **The relay board's IO routing is NOT 1:1** (§6): `Relay_1=IO4, Relay_2=IO5, Relay_3=IO6,
     Relay_4=IO7, Relay_5=IO3, Relay_6=IO2, Relay_7=IO0, Relay_8=IO1`, verified from the
     `Relay.PrjPcb` netlist. Never "simplify" the firmware back to `Relay_N = bit N` — that would
     command the starter when the front light is requested. Firmware uses `RELAY_SET_*` through
     `RELAY_TABLE_PCA9557` (`include/RelayBoardLaw.h`).
   - Two loads are deliberately split across **paired** relays that switch together: the
     ignition/ECU line on **X4 + X5** (Relay_1 + Relay_2) and the front-wheel lock on **X8 + X9**
     (Relay_5 + Relay_6). Starter is **X6** (Relay_3), front light **X7** (Relay_4), headlight
     washer **X11** (Relay_8, since 1.6.3). X10 (Relay_7) stays unconnected and is written off,
     except in the web relay test (§6).
     (Quad bike; the aztec assignment is documented on `aztec`.)
9. **Driveline speed sensor is on GPIO8 — the X2 6N137 opto input, not a Hall channel.** The fitted
   sensor outputs **12V**; the Hall channels are scaled for 5V (warning 5), while the opto input is
   current-driven and galvanically isolated, so it takes 12V with a single external series resistor.
   The pending OpenSpec change `add-hall-speed-sensor` uses `PIN_SPEED_SENSOR` = **GPIO8**.
   - ⚠ **20 mA caveat:** at 12V the stock 470Ω `R22` alone draws ≈22 mA through the 6N137 LED —
     over its **20 mA absolute maximum**. Add **560Ω–1kΩ in series in the sensor cable** (preferred;
     ≈7–10 mA, in the 6–15 mA sweet spot) or rework `R22` to 1kΩ. Do this **before** first power-up
     with the sensor connected.
   - Wiring: push-pull 12V → signal to `X2.1`, sensor GND to `X2.2` (series R in line);
     open-collector NPN → +12V through the series R to `X2.1`, sensor output to `X2.2`.
   - The opto **inverts** the signal (LED on → GPIO8 low). Harmless for pulse counting; the PCNT
     config just picks one edge and records the inversion.
   - Consequence: **S-BUS as an RC-receiver input is gone for good** (no UART was available anyway),
     and Hall_1 (GPIO14 A / GPIO21 B, X3) returns to spare.

---

## 9. Firmware Migration Summary

### `include/Constants.h` — changed pins

| Constant | Old | New |
|----------|-----|-----|
| `PIN_THROTTLE_PWM` | GPIO 3 | **GPIO 15** |
| `PIN_TRANS_SERVO` | GPIO 9 | **GPIO 16** |
| `PIN_MAVLINK_TX` | GPIO 15 | **GPIO 17** |
| `PIN_MAVLINK_RX` | GPIO 8 | **GPIO 18** |
| `PIN_CAN_CS` | GPIO 10 | **GPIO 39** |
| `PIN_CAN_SCK` | GPIO 12 | **GPIO 40** |
| `PIN_CAN_MISO` | GPIO 13 | **GPIO 41** |
| `PIN_CAN_MOSI` | GPIO 11 | **GPIO 42** |
| `PIN_STEER_SDA` → `PIN_I2C1_SDA` | GPIO 41 | **GPIO 1** (renamed in 1.3.0; X14 empty, defined but unused) |
| `PIN_STEER_SCL` → `PIN_I2C1_SCL` | GPIO 42 | **GPIO 2** (renamed in 1.3.0; X14 empty, defined but unused) |
| `PIN_VESC_TX` / `PIN_VESC_RX` | GPIO 4 / 5 | unchanged (UART2, X6; GPIO 43 / 44 on aztec) |
| `PIN_BRAKE_LPWM` / `PIN_BRAKE_RPWM` | GPIO 6 / 7 | unchanged |

### New constants

| Constant | GPIO | Purpose |
|----------|------|---------|
| `PIN_CAN_INT` | 38 | MCP2515 interrupt → CAN task wake-up (FALLING edge); 2 ms polling fallback |
| `PIN_BOOST_EN` | 46 | 24V boost enable → X10 |
| `PIN_ADC_24V` | 9 | 24V rail measurement (÷9.33) |
| `PIN_ADC_IS_MUX` | 3 | CD4051 common output — BTS7960 IS channels; sampled since 1.6.10 (brake motor current) |
| `PIN_SPEED_SENSOR` | 8 | Driveline speed sensor (PCNT) via the X2 6N137 opto input, inverted — from the pending speed-sensor change |

### Removed constants (function moved off-GPIO)

| Constant | Old GPIO | New location |
|----------|----------|--------------|
| `PIN_BRAKE_SENSOR` | 14 | Opto input **bit 4** (PCA9557 U10, I2C2) |
| `PIN_GEAR_REVERSE` | 19 | Opto input **bit 1** (see §5) |
| `PIN_GEAR_NEUTRAL` | 20 | Opto input **bit 0** (see §5) |
| `PIN_GEAR_LOW` | 21 | Opto input **bit 6** (see §5) |
| `PIN_GEAR_HIGH` | 47 | Opto input **bit 7** (see §5) |
| `PIN_RELAY1` | 36 | Relay board ignition/ECU line — **Relay_1 + Relay_2** (IO4+IO5, `RELAY_SET_IGNITION`) |
| `PIN_RELAY2` | 37 | Relay board starter — **Relay_3** (IO6, `RELAY_SET_STARTER`) |
| `PIN_RELAY3` | 38 | Relay board front light — **Relay_4** (IO7, `RELAY_SET_FRONT_LIGHT`) |
| `PIN_WHEEL_LOCK` | 39 | Relay board front-wheel lock — **Relay_5 + Relay_6** (IO3+IO2, `RELAY_SET_WHEEL_LOCK`) |
| `PIN_STEER_RPWM` / `PIN_STEER_LPWM` | 17 / 18 | Fully released — GPIO17/18 are now MAVLink UART1. The "RESERVED/FREED" placeholders (and `LEDC_CH_STEER_RPWM`/`LEDC_CH_STEER_LPWM`) must be deleted, not kept reserved |

### New / reworked drivers

| Item | Work |
|------|------|
| PCA9557 input reader | New driver on **I2C2** @ 0x1A (U10) — supplies gear switches and the brake limit sensor to `TransmissionController` / brake logic (replaces `digitalRead`) |
| `RelayController` | Rewrite from direct GPIO to the relay-board PCA9557 @ 0x1F — bus passed in by `main.cpp` (**`Wire1`/I2C2** via X15) |
| Boost control / telemetry | `PIN_BOOST_EN` on at boot; `PIN_ADC_24V` rail voltage into telemetry |
| Console | Add `ARDUINO_USB_CDC_ON_BOOT=1` build flag (USB-CDC over USB-C) |
| CD4051 IS mux (`BrakeCurrentSense`, since 1.6.10) | PCA9557 U2 @ 0x1C (`PCA9557_ADDR_IS_MUX`) drives A/B/C + INH; read on `PIN_ADC_IS_MUX` — brake-motor current (CH1 retract / CH2 extend) |

**Source files touched by the removed constants:** `include/Constants.h`, `include/VehicleController.h`,
`src/main.cpp`, `src/RelayController.cpp`, `src/TransmissionController.cpp`.
