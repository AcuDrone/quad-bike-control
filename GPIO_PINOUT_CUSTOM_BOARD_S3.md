# ESP32-S3 GPIO Pinout — Custom Control Board "Control_v0"

**Hardware:** custom control PCB `Control_v0` — ESP32-S3-WROOM-1U (external antenna), `qio_qspi` mode
**Vehicle (branch `aztec`):** ODES JUNGLECROSS 800 EFI/EPS buggy — the quad bike on the same board is documented on `master`
**Schematic:** `Control_v0.PrjPcb` (7 sheets, Altium) — Alexandr Tulusha, 14.06.2026
**Companion boards:** `Buck Boost.PrjPcb` (→ X10; **not fitted on aztec** — X10 pin 3 is the 12 V battery sense), `Relay.PrjPcb` (→ **X15 / I2C2**, bench-verified)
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
7. [X10 battery sense (aztec)](#7-x10-battery-sense-aztec)
7a. [X3 tacho input (aztec)](#7a-x3-tacho-input-aztec)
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
| Steering VESC | Flipsky 75200 on **X6** (UART2, GPIO4/5, 115200, BSS138-shifted) — the same on both vehicles (aztec since fw 1.6.7; it was on UART0 / X1 from 1.2.0) |
| Parking brake (aztec) | BTS7960 on **X7** (GPIO6/7, LEDC ch7/ch6, 10 kHz) driving the self-locking hand-brake cable actuator — timed runs, no position feedback (fw 1.5.29; on X6 until fw 1.6.7). **aztec only — on master X7 is the quad's service brake** |
| Digital inputs | 8× 5V opto-isolated (PC817) → PCA9557 U10 on **I2C2** (scan-verified, §4) |
| Relays | off-board `Relay` PCB — 8× SRD-12VDC + PCA9557 @ 0x1F on **X15 / I2C2** (scan-verified, all relay functions bench-tested) |
| 24V rail | master: off-board `Buck Boost` PCB — TL494 two-phase 12V→24V, 0-26V / 0-15A, INA180 current sense (X10). **aztec: no boost board** — the steering VESC runs from a 7s LiFePO4 pack; X10 pin 3 measures the 12 V battery |
| CAN | MCP2515 + TJA1051T/3, **8 MHz** crystal |
| Wired LAN | CH9121T + RJ45 (X18) — **disconnected on the aztec board** (R63/R64 removed; UART0 is reserved and drives nothing — the steering VESC left X1 in fw 1.6.7) |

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
| **4** | PWM_1 → X6 pin 2 (L_PWM) | `PIN_VESC_TX` — UART2 TX (same as master) | `PIN_VESC_TX` | UNCHANGED (aztec: parking brake 1.5.29–1.6.6, VESC again since 1.6.7) |
| **5** | PWM_2 → X6 pin 3 (R_PWM) | `PIN_VESC_RX` — UART2 RX (same as master) | `PIN_VESC_RX` | UNCHANGED (aztec: parking brake 1.5.29–1.6.6, VESC again since 1.6.7) |
| **6** | PWM_3 → X7 pin 2 (L_PWM) | `PIN_PARK_BRAKE_LPWM` — LEDC ch7, aztec parking brake (10 kHz) | `PIN_BRAKE_LPWM` | NEW function (aztec only, fw 1.6.7; free 1.6.0–1.6.6) |
| **7** | PWM_4 → X7 pin 3 (R_PWM) | `PIN_PARK_BRAKE_RPWM` — LEDC ch6, aztec parking brake (10 kHz) | `PIN_BRAKE_RPWM` | NEW function (aztec only, fw 1.6.7; free 1.6.0–1.6.6) |
| **8** | Opto-isolated input via 6N137 (X2, ex-"S-BUS") | `PIN_SPEED_SENSOR` — driveline speed (PCNT) ⚠ inverted, see §3/§8.9 | `PIN_MAVLINK_RX` | RE-PINNED |
| **9** | X10 pin 3 via 200K/24K divider (aztec: 12 V battery +) | `PIN_ADC_24V` — ADC1, 12 V battery sense | `PIN_TRANS_SERVO` | NEW feature |
| **10** | Hall_3 channel A (X5) | spare | `PIN_CAN_CS` | SPARE |
| **11** | Hall_3 channel B (X5) | spare | `PIN_CAN_MOSI` | SPARE |
| **12** | Hall_2 channel A (X4) | spare | `PIN_CAN_SCK` | SPARE |
| **13** | Hall_2 channel B (X4) | spare | `PIN_CAN_MISO` | SPARE |
| **14** | Hall_1 channel A (X3) | `PIN_TACHO` — ECU tacho input (aztec) via an external PC817 emitter follower, RISING-edge ISR, not inverted — see §7a | `PIN_BRAKE_SENSOR` | NEW feature (aztec) |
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
| **43** | UART0 TX → Prog X1 TxD (510Ω R13); R63 → CH9121T **removed** on the buggy board | RESERVED — no function (no console, no UART, no log output) | console TX | RESERVED (aztec 1.2.0–1.6.6: VESC TX) |
| **44** | UART0 RX ← Prog X1 RxD (510Ω R14); R64 → CH9121T **removed** on the buggy board | RESERVED — no function | console RX | RESERVED (aztec 1.2.0–1.6.6: VESC RX) |
| **45** | `CFG_CH9121T` via BSS138 | LAN config-mode toggle — unused (CH9121T disconnected on aztec) | FREE | RESERVED ⚠ strapping |
| **46** | `Bust_On/OFF` → X10 pin 1 | `PIN_BOOST_EN` — boost enable output (driven HIGH; nothing fitted on aztec) | FREE | NEW ⚠ strapping |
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
| **X1** | Prog / programming header | 1=3V3, 2=RESET, 3=GND, 4=TxD (GPIO43), 5=RxD (GPIO44), 6=BOOT. 3.3V logic, direct through 510Ω R13/R14 (no level shifter). Nothing connected in normal use; UART flashing over X1 is usable again (fw 1.6.7; R63/R64 removed on the buggy board, so the CH9121T does not interfere). *History:* carried the aztec steering VESC on UART0 from fw 1.2.0 to 1.6.6 |
| **X2** | Driveline speed sensor (12V), opto-isolated | 1 = In+, 2 = In− → 470Ω `R22` → 6N137 LED → open-collector output + pull-up → **GPIO8**. ⚠ **Inverted** (LED on → GPIO8 low) and ⚠ **needs an extra series resistor** — see below |
| **X3** | Hall 1 — **ECU tacho input** (aztec) | 1=5V → PC817 collector, 2=Hall A (GPIO14) ← PC817 emitter, 3=Hall B (GPIO21, spare), 4=GND (unused). No pull-up — see §7a |
| **X4** | Hall 2 — spare | 1=5V, 2=Hall A (GPIO12), 3=Hall B (GPIO13), 4=GND |
| **X5** | Hall 3 — spare | 1=5V, 2=Hall A (GPIO10), 3=Hall B (GPIO11), 4=GND |
| **X6** | VESC steering (UART2) — as on master | 1=5V(fused), 2=L_PWM → **VESC RX** (GPIO4 TX), 3=R_PWM → **VESC TX** (GPIO5 RX), 4/5=IS n/c (mux CH3/CH0), 6=GND. *History (aztec):* steering VESC until fw 1.2.0, parking-brake BTS7960 1.5.29–1.6.6, VESC again since 1.6.7 |
| **X7** | Parking-brake BTS7960 (aztec only, since fw 1.6.7 — on master X7 is the quad's service brake) | 1=5V(fused), 2=L_PWM (GPIO6, `PIN_PARK_BRAKE_LPWM`), 3=R_PWM (GPIO7, `PIN_PARK_BRAKE_RPWM`), 4/5=L_IS/R_IS (CD4051 mux CH1 (L_IS) / CH2 (R_IS), **not sampled**), 6=GND. Enables hard-wired. Same actuator-header circuit as X6 (schematic `Control_v0.PDF`: X6/X7/X8 are instances of one actuator sheet). Which pin tightens the cable is NVS `pbrake`/`invert` (harness moved from X6 pin for pin). *History (aztec):* service-brake BTS7960 until 1.6.0, free 1.6.0–1.6.6 |
| **X8** | Servos | 1=5V(fused, servo supply), 2=throttle PWM (GPIO15), 3=transmission PWM (GPIO16 — GXservo HS-1005SGT 150KG on aztec), 4/5=IS, 6=GND |
| **X9** | MAVLink → Pixhawk TELEM | 2 → Pixhawk RX (GPIO17 TX), 3 ← Pixhawk TX (GPIO18 RX), 6=GND. ⚠ **Do NOT connect pin 1 (5V)**; leave 4/5 unconnected |
| **X10** | Buck Boost board (master) / none (aztec) | 1 = Boost On/Off (GPIO46, unused on aztec), 2 = GND, 3 = 12 V battery + sense (no boost board on aztec; +24V measure on master) → divider → GPIO9 |
| **X11** | Power in | 3× +12V, 3× GND (main 12V input) |
| **X12** | LAN UART2 | CH9121T's second UART — LAN-side, **not** an ESP UART |
| **X13** | CAN | CANL, GND, CANH — TJA1051T/3, split termination 2×60Ω + 47n, common-mode choke. One 500 kbit/s bus shared by the **engine ECU** (OBD-II), the **Bosch LWS steering-angle sensor** (0x305) and, on aztec since 1.6.0, the **Bosch iBooster Gen2** service brake (X150 pins 18 / 10) — see §4 "SPI (CAN)" for termination |
| **X14** | I2C1 header — **empty** (no device fitted; `Wire` is not started). Kept as the relay-board contingency | VCC 3V3, SDA (GPIO1), SCL (GPIO2), GND |
| **X15** | I2C2 header — relay board @ 0x1F, **working / bench-verified** | VCC, SDA (GPIO48), SCL (GPIO47), GND. ⚠ *History:* on the first assembled board this connector passed no signals until rework in the `FB3`/`FB4` ferrite area — **check that area first on any board copy that shows a silent X15** |
| **X16** | Opto inputs | In1..In4 (In_Plus / In_Minus pairs) + GND |
| **X17** | Opto inputs | In5..In8 (In_Plus / In_Minus pairs) + GND — all spare on aztec (In5 was the brake endstop until 1.6.0) |
| **X18** | Ethernet | RJ45 (CH9121T) |
| **USB-C** | Flashing + console | Native USB (GPIO19/20), USB-CDC |

⚠ **Transmission servo supply (aztec):** the GXservo HS-1005SGT 150KG (180°, 500–2500 µs capable;
firmware uses the verified 800–2200 µs range) is rated for **16.8 V max**. It must **not** be
powered from the 24 V supply (boost rail on master, the 7s LiFePO4 VESC pack on aztec).

**Hall input conditioning (X3/X4/X5):** ferrite bead (1 kΩ @ 100 MHz) → 1.2K / 2.2K divider (×0.65)
→ PESD3V3L1UA TVS + 100n. Designed for **5V** sensors. X3 channel A (GPIO14) carries the ECU tacho
on aztec (§7a); the other channels are **spare** — the driveline speed sensor is a 12V type and uses
the X2 opto input instead.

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

---

## 4. Peripheral / Bus Summary

### UART Allocation

| UART | RX | TX | Baud | Purpose |
|------|----|----|------|---------|
| UART0 | 44 | 43 | — | **RESERVED** — no function, no log output (aztec board: R63/R64 removed, so only X1 is on it). Console is USB-CDC |
| UART1 | 18 | 17 | 115200 | MAVLink 2 ↔ Pixhawk TELEM (via X9) |
| UART2 | 5 | 4 | 115200 | VESC steering driver (Flipsky 75200) via X6 — as on master (aztec since fw 1.6.7) |
| — | — | — | — | No UART is free for S-BUS; **S-BUS is dropped for good** and GPIO8 (X2 opto) is now the speed-sensor pulse input |

### I2C Allocation

| Bus | SDA | SCL | Speed | Devices |
|-----|-----|-----|-------|---------|
| I2C1 (`Wire`) | 1 | 2 | 100 kHz | **X14 header only — no device fitted**, so `Wire` is not started (`PIN_I2C1_SDA`/`PIN_I2C1_SCL` defined, unused). The steering angle sensor is on CAN |
| I2C2 (`Wire1`) | 48 | 47 | 100 kHz | **Both on-board PCA9557s plus the relay board.** Opto-input **U10 @ 0x1A** (A2A1A0 = 010); mux-control **U2 @ 0x1C** (A2A1A0 = 100); external relay board **@ 0x1F** on header X15. Opened once in `setup()` with a 20 ms transaction timeout; afterwards only the main-owned `I2cBusRecovery` routine restarts it (see "I2C2 timeout and bus unlock") |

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
| Bosch iBooster Gen2 (Tesla Model 3/Y, P/N 1044671-00-x) — aztec, fw 1.6.0 | we send `0x38B` / `0x38C` / `0x38D` every 10 ms (TXB1 / TXB2, CAN task); it sends `0x38E` (10 ms), `0x38F` (20 ms), `0x39D` (40 ms) | Service brake. Wake from the ignition line (Relay_1): asleep with the ignition OFF. `0x38B` byte 2 (vehicle speed, 0.4 km/h per count) = max(wheel speed, 2 km/h) since fw 1.6.1: never below 5 counts, also standing or with the speed sensor invalid (only this byte; the rest of the firmware keeps the true speed). Wiring: X150 table below |

- **Receive filters** (`applyRxFilters()`): RXB0 = mask `0x7F8` / filters 0–1 `0x7E8` (OBD-II
  replies); RXB1 = mask `0x7FF` / filter 2 `0x305` (steering angle), filter 3 `0x38E`, filter 4
  `0x38F`, filter 5 `0x39D` (iBooster, aztec 1.6.0; consumed in the CAN task). Extended frames are
  rejected; RXB0 → RXB1 rollover stays on. RXB1 carries ≈ 275 frames/s and relies on the INT wake
  (GPIO38).
- **Transmit buffers:** TXB0 (TXP 1) = the general queue (OBD-II, LWS zero-set); TXB1 (TXP 2) and
  TXB2 (TXP 3) = the iBooster frames only.

**X150 — Bosch iBooster Gen2 connector (aztec, fw 1.6.0; owner decision 3):**

| X150 pin | Wire | Notes |
|----------|------|-------|
| 1 | +12 V **straight from the battery**, 4 mm², no diode, no converter | the unit regenerates into its supply on a fast rod return; a supply that cannot sink current makes it reboot (bench). Power-cycling this pin is the only confirmed way out of a latched `failure` |
| 9 | Ground, common with the control board | without a common ground the bus stays silent |
| 20 | Wake — the ACC / ignition line switched by **Relay_1** | ignition OFF (also fail-safe `allOff()`) → the unit sleeps → **no service brake** (accepted) |
| 18 | CAN-H → X13 | control bus. Do not swap with pin 16 (bench pitfall) |
| 10 | CAN-L → X13 | |
| 25 / 16 | the unit's second ("vehicle") bus | **not connected** |
| X158 | pedal-travel sensor connector on the unit | **stays connected** |

No new relay; Relay_7 / Relay_8 stay reserved.
- **`0x7C0` is transmitted only by the "Set sensor zero" sequence**, with exactly `05 00`, ~100 ms,
  `53 30` (zero here, keep output ID `0x305`). Never `03 00`: it moves the sensor's output to ID
  `0x000`.
- The sensor latches a fault (code 9) beyond about **±600°**; only a 12 V power cycle — restarting
  the vehicle — clears it. Closed-loop steering is kept within ±550°.
- ⚠ **Termination:** the bus must have **exactly two 120 Ω terminators**, one at each end. With the
  power off, measure **≈ 60 Ω between CAN-H and CAN-L**; ≈ 40 Ω means three terminators (remove the
  one in the middle of the bus), ≈ 120 Ω means one is missing. Keep the stub to the sensor short.
- **iBooster termination (aztec 1.6.0 — to be measured, task 9.1 of
  replace-aztec-brake-with-ibooster, before the first power-up):** X150 pin 18–10 on the unit alone
  (≈ 120 Ω = internal terminator, open = none): **not yet measured**; assembled bus (board, ECU, LWS,
  iBooster): **not yet measured** — must read ≈ 60 Ω. Record here which nodes terminate.

### LEDC PWM Channels

| Channel | GPIO | Function | Frequency | Resolution |
|---------|------|----------|-----------|------------|
| 1 | **15** | Throttle servo | 50 Hz | 14-bit |
| 2 | **16** | Transmission servo | 50 Hz | 14-bit |
| 0 / 3 | — | FREE | — | — |
| 4 / 5 | — | FREE on aztec since 1.6.0 (were the X7 brake RPWM / LPWM on GPIO7 / 6) | — | — |
| 6 | 7 | Parking brake RPWM (aztec, X7) | 10 kHz | 8-bit |
| 7 | 6 | Parking brake LPWM (aztec, X7) | 10 kHz | 8-bit |

Channels 6–7 use `LEDC_TIMER_1`, configured by the first `BTS7960Controller::begin()` — on aztec
since 1.6.0 the parking brake's, the only BTS7960 left.
Channels 6 / 7 were the former steering PWM channels (GPIO17/18 are now MAVLink).

Channel numbers are unchanged; only the throttle/transmission pins move to 15/16.

### ADC

| GPIO | Source | Scaling |
|------|--------|---------|
| 3 | BTS7960 IS current sense, 8 channels via CD4051 (channel select A/B/C + enable on PCA9557 U2, I2C2) | per-channel 4.7K/10K + clamp |
| 9 | 12 V battery (aztec, X10 pin 3) | 200K/24K → V = Vadc × 224/24 ≈ **Vadc × 9.33** (12.6V → ~1.35V), × user calibration factor (0.80–1.20, NVS `bat12`/`cal`) |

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

**This is the aztec buggy assignment** (branch `aztec`). The quad bike reads the gear one-hot on four
lines (bit 0 NEUTRAL, bit 1 REVERSE, bit 6 LOW, bit 7 HIGH — observed bytes between `0x1C`, R `0x1E`,
N `0x1D`, L `0x5C`, H `0x9C`); that assignment is documented on `master`. The aztec gear selector
instead drives a **3-bit code** on three of the same lines, and bit 7 is **not wired** — firmware
ignores it completely (it may float HIGH).

| Port bit | Connector | Function (aztec) | Asserted level |
|----------|-----------|----------|----------------|
| 0 | X16 | Gear code bit A — left/MSB (quad-bike NEUTRAL line) | **HIGH** |
| 1 | X16 | Gear code bit B — middle (quad-bike REVERSE line) | **HIGH** |
| 6 | X16 | Gear code bit C — right/LSB (quad-bike LOW line) | **HIGH** |
| 7 | X16 | Not wired on aztec — ignored | — |
| 2, 3, 4, 5 | X17 | Spare — no firmware function (bit 4 / In5 was the brake "released" endstop until fw 1.6.0; `BOARD_IN_BIT_BRAKE_LIMIT` and `BOARD_INPUT_ACTIVE_LOW` removed) | — |

Gear code, written `[bit0 bit1 bit6]` (`GEAR_CODE_*` in `Constants.h`, decoded only in
`TransmissionController::decodeGearCode()`):

| Gear | Code | bit 0 | bit 1 | bit 6 |
|------|------|-------|-------|-------|
| L (LOW) | `101` | 1 | 0 | 1 |
| H (HIGH) | `001` | 0 | 0 | 1 |
| N (NEUTRAL) | `011` | 0 | 1 | 1 |
| R (REVERSE) | `010` | 0 | 1 | 0 |
| — | `000`, `100`, `110`, `111` | | | → `GEAR_UNKNOWN` |

The code lines keep the same **engaged-HIGH** opto polarity as the quad bike: an opto conducts at
rest (pin LOW) and an engaged line opens it, driving its pin HIGH ("1").

This still fails safe in both directions: losing the opto feed floats all three code bits HIGH →
`111` → `GEAR_UNKNOWN`; with all lines open (e.g. mid-shift) the code reads `000` → `GEAR_UNKNOWN`.
Telemetry publishes the raw code as `gear_code` (0..7, -1 when the inputs are stale) and its instant
decode as `gear_sensed`, so the wiring can be checked on the bench.

---

## 6. Relay Board Assignment

`Relay.PrjPcb` — 8× SRD-12VDC relays (NO / COM / NC per relay), board powered from 12V, driven by its
own PCA9557 **@ 0x1F** (as-shipped straps A2A1A0 = 111 — kept, see warning 8). It sits on its
intended home **X15 / I2C2** and answers at 0x1F; every relay function below has been exercised on
the bench. **X4..X11 below are the RELAY BOARD's own connectors** — not the main board's X4/X5 Hall
headers in §3.

**This is the aztec buggy assignment** (branch `aztec`). The same relay PCB is wired differently on
the quad bike — ignition on the paired Relay_1 + Relay_2 and a front-wheel lock on the paired
Relay_5 + Relay_6; that assignment is documented on `master`. The PCB's IO routing below is identical
on both vehicles.

| Relay | PCA9557 IO | Port bit | Connector | Function (aztec) |
|-------|-----------|----------|-----------|----------|
| Relay_1 | **IO4** | `0b00010000` | X4 | Ignition / ECU line (single relay) |
| Relay_2 | **IO5** | `0b00100000` | X5 | Starter solenoid |
| Relay_3 | **IO6** | `0b01000000` | X6 | Front light |
| Relay_4 | **IO7** | `0b10000000` | X7 | Lock (switched together with Relay_5 + Relay_6) |
| Relay_5 | **IO3** | `0b00001000` | X8 | Lock (switched together with Relay_4 + Relay_6) |
| Relay_6 | **IO2** | `0b00000100` | X9 | Lock (switched together with Relay_4 + Relay_5) |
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
through the detected board's table (on aztec only the lock is a group — three relays switched together):

| Function | Set (`include/Constants.h`) | PCA9557 mask | XL9535 mask | Relays |
|----------|-----------------------------|--------------|-------------|--------|
| Ignition / ECU line | `RELAY_SET_IGNITION` | `0b00010000` | `0b00000001` | Relay_1 (IO4 / P0.0) |
| Starter | `RELAY_SET_STARTER` | `0b00100000` | `0b00000010` | Relay_2 (IO5 / P0.1) |
| Front light | `RELAY_SET_FRONT_LIGHT` | `0b01000000` | `0b00000100` | Relay_3 (IO6 / P0.2) |
| Lock | `RELAY_SET_WHEEL_LOCK` | `0b10001100` (`0x8C`) | `0b00111000` (`0x38`) | Relay_4 + Relay_5 + Relay_6 (IO7 + IO3 + IO2 / P0.3..P0.5) |
| Headlight washer | `RELAY_SET_WASHER` | `0b00000010` | `0b10000000` | Relay_8 (IO1 / P0.7) — timed pulse, only while the washer fitted switch is on (web, default off) |
| Spare | `RELAY_SET_RESERVED` | `0b00000001` | `0b01000000` | Relay_7 (IO0 / P0.6) — 0 except in the web relay test |

**Lock (fw 1.5.25, `RELAY_WHEEL_LOCK_FITTED = 1`).** The firmware's existing "wheel lock" function
drives the buggy's lock: Relay_4, Relay_5 and Relay_6 are energized and released **together** in one
verified whole-port write. Commands: the web *Lock* button (`set_wheel_lock`) or the GCS lock command
(`MAV_CMD_USER_2`); MAVLink `servo7_raw` drove it from 1.5.25 until 1.5.33 and is unused since 1.5.34.
State in telemetry `wheel_lock_on` and MAVLink `EFI_STATUS` digital-output bit0. A LOCK switches every
web test relay off; a relay test ON is refused while the lock is engaged. The fail-safe all-off
(`RelayController::allOff()`) **holds** the lock in its last commanded state, the same as the quad
bike's front-wheel lock. No ignition interlock: the lock works with the ignition in any state, as on
the quad bike.

**Harness wiring note (aztec).** The ignition/ECU line is wired to **X4**, the starter solenoid to
**X5**, and the front light to **X6**. **X7, X8 and X9** carry the three lock relays, switched
together as one lock function, and, where fitted, the headlight washer pump is on **X11**. Nothing
is landed on X10. The whole 8-bit port is written from a single shadow byte and read back for verification.

**Web relay test (wiring check).** The web UI's *Relay Test* card has an on/off toggle for each of
the eight relays (`set_relay_test`), so the harness — in particular each of the three lock relays
Relay_4/5/6 on X7/X8/X9 on its own — can be checked with a multimeter. A relay can be switched ON only
while the ignition is **OFF** and no function relay (ignition, starter, light, lock) is energized.
Each test relay switches off by itself after 30 s (`RELAY_TEST_TIMEOUT_MS`); the starter relay
(Relay_2) after 2 s (`RELAY_TEST_STARTER_MAX_MS`). Any ignition / crank / light-on / lock command, the
fail-safe all-off and a relay-board fault switch every test relay off immediately. The test bits go
through the same shadow byte and read-back as the functions; telemetry `relay_test` reports them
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

| Relay | XL9535 bit | Function (aztec) |
|-------|-----------|------------------|
| Relay_1 | P0.0 | Ignition / ECU line |
| Relay_2 | P0.1 | Starter solenoid |
| Relay_3 | P0.2 | Front light |
| Relay_4..Relay_6 | P0.3..P0.5 | Lock — the three relays switched together (`RELAY_SET_WHEEL_LOCK`, `0x38`) |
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

| Relay | TCA9554 IO | Port bit | Function (aztec buggy) | Mask |
|-------|-----------|----------|------------------------|------|
| Relay_1 | IO4 | `0x10` | Ignition / ECU line (single relay) | ignition `0x10` |
| Relay_2 | IO5 | `0x20` | Starter solenoid | starter `0x20` |
| Relay_3 | IO6 | `0x40` | Front light | light `0x40` |
| Relay_4 | IO7 | `0x80` | Lock — switched together with Relay_5 + Relay_6 | lock `0x83` |
| Relay_5 | **IO0** | `0x01` | Lock | |
| Relay_6 | **IO1** | `0x02` | Lock | |
| Relay_7 | **IO2** | `0x04` | Spare — reserved, off except in the web relay test (project rule, although this output is push-pull) | reserved `0x04` |
| Relay_8 | **IO3** | `0x08` | Headlight washer pump — timed pulse | washer `0x08` |

The buggy masks are pinned by `static_assert`s in `src/RelayController.cpp` (the quad bike's
assignment and masks are documented on `master`).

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

## 7. X10 battery sense (aztec)

The aztec buggy has **no** `Buck Boost.PrjPcb`: the steering VESC runs from its own 7s LiFePO4 pack.
X10 is reused to measure the **12 V lead-acid battery**.

| Aspect | Detail |
|--------|--------|
| Wiring | Battery (+) → X10 pin 3 → on-board 200K/24K divider → GPIO9 (ADC1, 11 dB); X10 pin 2 = GND |
| Scaling | V = Vadc × 9.33 × cal; 8 readings averaged every 500 ms |
| Calibration | Web console: type the multimeter reading → `cal_bat_v`; factor 0.80–1.20 in NVS `bat12`/`cal`; `reset_bat_v_cal` → 1.0 |
| "Not connected" | raw ≤ 5 V → `bat_v_valid` false, no warning, MAVLink `ignition_voltage` NaN |
| Low warning | < 11.8 V, cleared > 12.1 V; suppressed while the starter relay is on and 2 s after; warning only |
| Consumers | Telemetry `ecu_voltage` / `ecu_voltage_low` (the MT05 ECU never answers PID 0x42), MAVLink `EFI_STATUS.ignition_voltage` |
| GPIO46 | Still driven HIGH at boot (X10 pin 1 is unconnected on aztec — harmless) |

**master (quad bike)** keeps the boost semantics: `Buck Boost.PrjPcb` (TL494 two-phase 12V → 24V,
0-26V / 0-15A, INA180) on X10, GPIO46 = enable, X10 pin 3 = +24V rail measurement into the same
divider. This section describes the aztec branch only.

---

## 7a. X3 tacho input (aztec)

The Delphi MT05 ECU never reports engine RPM over CAN (PID 0x0C always 0, no broadcast frame), so
engine RPM comes from the ECU **tachometer output** — grey connector **J1 pin 6**, a ≈12 V square
wave of ≈50 % duty that the ECU drives with or without the original dash. It reaches GPIO14 through
an external **PC817** optocoupler wired as an **emitter follower** on X3 (Hall_1 channel A).

```
TACHO (J1-6) ──1k 0.25W───► PC817 pin1 (A)      PC817 pin4 (C) ──► X3.1 (5 V)
vehicle GND  ◄───────────── PC817 pin2 (K)      PC817 pin3 (E) ──► X3.2 (GPIO14 via 1.2K/2.2K + TVS)
                                                 X3.4 (GND) unused, no pull-up resistor
```

| Aspect | Detail |
|--------|--------|
| LED side | **1 kΩ** 0.25 W series since fw 1.5.11 (was 1.5 kΩ: ≈7.5 mA, too little margin on the ≈3.0 V high): ≈11 mA at 12.5 V, ≈13 mA at 14.5 V, ≈0.18 W in the resistor (PC817 IF max 50 mA); LED cathode to vehicle GND |
| Output side | Collector → X3.1 (5 V), emitter → X3.2. The on-board 1.2K + 2.2K (≈3.4 kΩ) divider is the emitter load; PC817 CTR ≥ 50 % gives ≥ 3.7 mA available vs ≈1.5 mA needed (≥ 2.5× margin) |
| Levels | LED on → ≈4.8 V at X3.2 → **≈3.1 V at GPIO14** (high, must be ≥ 2.5 V); LED off → the 2.2K pulls GPIO14 to **0 V** |
| Polarity | **Not inverted** (ECU high = GPIO high). Firmware times validated RISING edges; since fw 1.5.11 both high and low must last ≥ 2 ms, which the ≈50 % duty ECU signal satisfies up to 250 Hz (7500 RPM at 2 ppr) |
| Firmware | `PIN_TACHO` (GPIO14), plain input; IRAM ISR on **both** edges reads the pin and timestamps it (µs); a rising edge counts only when the LOW before it and the HIGH after it each last ≥ 2 ms (`TACHO_MIN_LEVEL_US`, fw 1.5.11 — replaces the 1.5.10 lock window), 1.5 ms sanity floor between accepted rises, RPM from the **median** of the last 8 periods (fw 1.5.10), 0 RPM after 500 ms without pulses |
| ppr | NVS `tacho`/`ppr` ∈ {0.5, 1, 2, 3, 4}, default 1; web `cal_tacho_ppr` (reference RPM, snapped), `set_tacho_ppr`, `reset_tacho_ppr` |
| Expected | ≈25–26 Hz at the ≈1500 RPM idle with ppr 1 (crank reference: 24-1 wheel, RPM = crank Hz × 60 / 23) |
| Consumers | Effective RPM (tacho first, CAN fallback): gear gate, starter cut-off / crank interlock, boost PID, hour meter, telemetry, MAVLink `EFI_STATUS.rpm` |

⚠ Why emitter follower: the first common-emitter draft with a 4.7 kΩ pull-up to 5 V would give only
5 × 3.4 / 8.1 ≈ 2.1 V at X3.2 → ≈1.36 V at GPIO14, below the ESP32-S3 V_IH (≈2.48 V). Do **not** add
a pull-up. See warning 10.

⚠ **Noise (fw 1.5.10 field finding):** at a ≈1400 RPM dash idle fw 1.5.9 read 1100–2800 RPM — extra
edges (ignition noise on the TACHO wire, or ringing on the slow opto edges) and occasional missed ones.
The tacho card's **Діагностика / Diagnostics** block shows the last 8 raw periods, min / max over 1 s
and accepted / rejected edges per second (`tacho_periods`, `tacho_min_ms`, `tacho_max_ms`,
`tacho_acc`, `tacho_rej`, `tacho_rej_total`). Healthy: periods all alike, `rej/s` ≈ 0. **If `rej/s`
stays high, add 100 nF across the PC817 LED (pins 1–2) and keep the TACHO wire away from the coil
leads** (route it as a twisted pair with GND).

⚠ **Edges (fw 1.5.11 field finding):** with ppr 1 at a ≈1400 RPM idle fw 1.5.10 showed periods of
exactly ≈21.5 and ≈43–46 ms (halves / doubles). The rising edge is fast (emitter follower turning
on), but the **falling edge is slow**: the emitter follower turns off and the GPIO node discharges
only through the 2.2K, then through the board's 100 Ω + 100 nF RC (τ ≈ 0.25 ms) — a slow crossing of
the input threshold can produce a spurious edge at 50 % of the period; and the ≈3.0 V high is close
to V_IH (2.48 V), so weak pulses can be missed. fw 1.5.11 validates the pulse width (high and low
≥ 2 ms) and shows high / low times in the Diagnostics block (`tacho_hi_ms`, `tacho_lo_ms`,
`tacho_hi_min_ms`, `tacho_hi_max_ms`): high ≈ low ≈ 10.7 ms → the ECU gives 2 ppr; ≈21.5 ms → 1 ppr.
The LED series resistor is now **1 kΩ** (was 1.5 kΩ) for more drive margin on the high level.

---

## 8. ⚠ Warnings & Bring-Up Checklist

1. **GPIO43/44 (UART0) are RESERVED — no firmware function.** They are shared copper between the Prog
   connector and the CH9121T (CH9121T TXD1 through 100Ω wins over X1 through 510Ω). On the buggy board
   **R63/R64 are removed** (kept that way), so UART0 reaches only X1; the firmware no longer depends on
   that rework (since fw 1.6.7 the steering VESC is on X6 / UART2). Runtime core/IDF logs are kept off
   UART0 by the firmware; the ROM bootloader banner at reset reaches only X1. X1 is usable for UART
   flashing again. *History:* fw 1.2.0–1.6.6 ran the aztec steering VESC on UART0 / X1.
2. **Strapping pins:** GPIO0 (boot / LED), GPIO45 (`CFG_CH9121T`), GPIO46 (boost enable — 100K pulldown
   keeps the boost off through reset; verify there is no enable glitch at boot; nothing fitted on aztec), GPIO3 (JTAG source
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
   - Aztec assignment (the quad bike's paired assignment lives on `master`): ignition/ECU line on
     **X4** (Relay_1), starter on **X5** (Relay_2), front light on **X6** (Relay_3), lock on
     **X7/X8/X9** (Relay_4/5/6, IO7/IO3/IO2 — switched together, mask `0x8C`; fw 1.5.25),
     headlight washer on **X11** (Relay_8, since 1.6.3). X10 (Relay_7) stays unconnected and is
     written off; the only exception is the web relay test (§6), ignition OFF only and auto-off
     after 30 s.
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
     and Hall_1 (GPIO14 A / GPIO21 B, X3) returns to spare (on aztec GPIO14 is now the tacho, warning 10).
10. **ECU tacho on X3 (aztec) — emitter-follower wiring only** (§7a). PC817 collector to X3.1 (5 V),
    emitter to X3.2, **no pull-up resistor**, X3.4 (GND) **unused**; the LED is driven from the TACHO
    wire through 1 kΩ 0.25 W (1.5 kΩ before fw 1.5.11) to vehicle GND. A pull-up / common-emitter wiring leaves GPIO14 below
    V_IH and counts nothing.
    - **Bench first:** drive the LED from 12 V via 1 kΩ and measure GPIO14 — ≈3.1 V high (must be
      ≥ 2.5 V), ≈0 V low (≤ 0.8 V) — before trusting the counts.
    - **Do not tap the crank sensor** (24-1 wheel): any load on it risks the ECU's ignition timing. It
      may be measured with a separate instrument as a calibration reference only.
    - Run the TACHO wire as a **twisted pair with GND** away from the ignition coil leads; the opto,
      the 1 ms software glitch filter and the 4-period mean handle residual noise.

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
| `PIN_VESC_TX` / `PIN_VESC_RX` | GPIO 4 / 5 | unchanged since fw 1.6.7 (UART2, X6 — as on master; GPIO 43 / 44 / UART0 / X1 on aztec 1.2.0–1.6.6) |
| `PIN_BRAKE_LPWM` / `PIN_BRAKE_RPWM` | GPIO 6 / 7 | **removed on aztec in 1.6.0** (with `LEDC_CH_BRAKE_*` 4 / 5): the service brake is the iBooster on CAN; GPIO6 / 7 left unconfigured |

### New constants

| Constant | GPIO | Purpose |
|----------|------|---------|
| `PIN_CAN_INT` | 38 | MCP2515 interrupt → CAN task wake-up (FALLING edge); 2 ms polling fallback |
| `PIN_BOOST_EN` | 46 | Boost enable → X10 pin 1 (driven HIGH; no board on aztec) |
| `PIN_ADC_24V` | 9 | 12 V battery sense on aztec, X10 pin 3 (÷9.33 × cal) |
| `PIN_ADC_IS_MUX` | 3 | CD4051 common output — BTS7960 IS channels |
| `PIN_SPEED_SENSOR` | 8 | Driveline speed sensor (PCNT) via the X2 6N137 opto input, inverted — from the pending speed-sensor change |
| `PIN_TACHO` | 14 | ECU tacho input (aztec) on X3 Hall_1 A via an external PC817 emitter follower, not inverted, RISING-edge ISR (§7a) |
| `PIN_PARK_BRAKE_LPWM` / `PIN_PARK_BRAKE_RPWM` | 6 / 7 | Aztec parking-brake BTS7960 on X7 (LEDC `LEDC_CH_PARK_BRAKE_LPWM` 7 / `LEDC_CH_PARK_BRAKE_RPWM` 6, 10 kHz, 8-bit) — aztec only; GPIO 4 / 5 on X6 in fw 1.5.29–1.6.6 |

Parking-brake constants (fw 1.5.29, `include/ParkBrakeLaw.h` keeps the same literals):
`PARK_BRAKE_DRIVE_DUTY` 255, `PARK_BRAKE_TRAVEL_MS_DEFAULT` 2000 (MIN 1000 / MAX 5000),
`PARK_BRAKE_TRAVEL_MARGIN_MS` 500, `PARK_BRAKE_REVERSE_DWELL_MS` 200,
`PARK_BRAKE_THR_PASS_PCT_DEFAULT` 50 (MIN 20 / MAX 100), `PARK_BRAKE_APPLY_MAX_SPEED_MS` 0.833 (3 km/h),
`PARK_BRAKE_DRIVE_AWAY_THROTTLE_PCT` 10, NVS namespace `pbrake` (keys `state`, `travel_ms`, `thr_pass`,
`invert`), GCS flags `EFI_DIGITAL_FLAG_PARK_BRAKE` 0x04 / `EFI_DIGITAL_FLAG_PARK_BRAKE_UNSETTLED` 0x08.

### Removed constants (function moved off-GPIO)

| Constant | Old GPIO | New location |
|----------|----------|--------------|
| `PIN_BRAKE_SENSOR` | 14 | Opto input **bit 4** (PCA9557 U10, I2C2) — removed altogether on aztec in 1.6.0 (no brake endstop) |
| `PIN_GEAR_REVERSE` | 19 | Opto input **bit 1** (see §5) |
| `PIN_GEAR_NEUTRAL` | 20 | Opto input **bit 0** (see §5) |
| `PIN_GEAR_LOW` | 21 | Opto input **bit 6** (see §5) |
| `PIN_GEAR_HIGH` | 47 | Opto input **bit 7** (see §5) |
| `PIN_RELAY1` | 36 | Relay board ignition/ECU line — **Relay_1** (IO4, `RELAY_SET_IGNITION`; aztec) |
| `PIN_RELAY2` | 37 | Relay board starter — **Relay_2** (IO5, `RELAY_SET_STARTER`; aztec) |
| `PIN_RELAY3` | 38 | Relay board front light — **Relay_3** (IO6, `RELAY_SET_FRONT_LIGHT`; aztec) |
| `PIN_WHEEL_LOCK` | 39 | Relay board lock — **Relay_4 + Relay_5 + Relay_6** (IO7/IO3/IO2, `RELAY_SET_WHEEL_LOCK`; aztec, fw 1.5.25) |
| `PIN_STEER_RPWM` / `PIN_STEER_LPWM` | 17 / 18 | Fully released — GPIO17/18 are now MAVLink UART1. The "RESERVED/FREED" placeholders (and `LEDC_CH_STEER_RPWM`/`LEDC_CH_STEER_LPWM`) must be deleted, not kept reserved |

### New / reworked drivers

| Item | Work |
|------|------|
| PCA9557 input reader | New driver on **I2C2** @ 0x1A (U10) — supplies the gear switches to `TransmissionController` (replaces `digitalRead`; the brake limit sensor it also carried is gone on aztec since 1.6.0) |
| `RelayController` | Rewrite from direct GPIO to the relay-board PCA9557 @ 0x1F — bus passed in by `main.cpp` (**`Wire1`/I2C2** via X15) |
| Battery sense / telemetry | `PIN_BOOST_EN` HIGH at boot (harmless); `PIN_ADC_24V` = 12 V battery → `ecu_voltage` telemetry and MAVLink `EFI_STATUS.ignition_voltage`, web calibration `cal_bat_v` |
| `TachoSensor` (aztec) | New: `PIN_TACHO` IRAM ISR + period averaging (`include/TachoLaw.h`), ppr in NVS `tacho`; `VehicleController` composes the effective RPM (TACHO → CAN fallback); `ENGINE_RUNNING_RPM_THRESHOLD` 1500 → 800 |
| Console | Add `ARDUINO_USB_CDC_ON_BOOT=1` build flag (USB-CDC over USB-C) |
| CD4051 IS mux (future) | PCA9557 U2 @ 0x1C drives A/B/C + enable; read on `PIN_ADC_IS_MUX` — brake-motor current monitoring, and the X7 IS lines (CH1 L_IS / CH2 R_IS) for a current-based parking-brake end-of-travel / stall detection. Full mux map (schematic): CH0 `Analog_2` (X6 R_IS), CH1 `Analog_3` (X7 L_IS), CH2 `Analog_4` (X7 R_IS), CH3 `Analog_1` (X6 L_IS), CH4 `Analog_8`, CH5 `Analog_5`, CH6 `Analog_7`, CH7 `Analog_6` (X8 → `Analog_5`/`6`, X9 → `Analog_7`/`8`) |

**Source files touched by the removed constants:** `include/Constants.h`, `include/VehicleController.h`,
`src/main.cpp`, `src/RelayController.cpp`, `src/TransmissionController.cpp`.
