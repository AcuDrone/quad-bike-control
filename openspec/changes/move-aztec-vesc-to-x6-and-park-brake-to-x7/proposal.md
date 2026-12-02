# Change: Aztec steering VESC back on UART2 / X6, parking brake moves to X7

> **Hardware and firmware change together (BREAKING, aztec only).** Firmware 1.6.7 expects the VESC
> on X6 and the parking-brake BTS7960 on X7. On a buggy ("багі") still wired the old way the
> steering does not work and the parking brake does not move (design.md "Mismatch consequences").
> Flash and re-wire in one stop, in the order of design.md "Migration Plan".

## Why
- Since fw 1.2.0 (commit `d255b8a`, change `update-aztec-vesc-uart0`) the buggy's steering VESC runs
  on UART0 / GPIO43 / GPIO44 on the Prog header X1. The quad bike (`master`) runs the same VESC on
  UART2 / GPIO4 / GPIO5 on X6. The two vehicles therefore differ in pins, UART, level shifting and
  harness, for no remaining reason.
- X6 was freed for a fourth BTS7960, which became the parking brake (fw 1.5.29). Since fw 1.6.0 the
  service brake is the Bosch iBooster on CAN, so X7 — the BTS7960 header the old service brake used —
  is free (`include/Constants.h:72`). The parking brake can take X7 and give X6 back to the VESC.
- The owner has decided: parking brake X6 → X7 (`PIN_PARK_BRAKE_LPWM` GPIO4 → GPIO6, X7 pin 2;
  `PIN_PARK_BRAKE_RPWM` GPIO5 → GPIO7, X7 pin 3), and steering VESC X1 / UART0 → X6 / UART2
  (`PIN_VESC_TX` GPIO4, `PIN_VESC_RX` GPIO5, `VESC_UART_NUM` 2, 115200 — exactly `master`
  `include/Constants.h:47-50`).
- What this gains:
  - one VESC wiring, UART and pin map on both vehicles; the VESC constants become identical to
    `master`;
  - the ROM bootloader banner on GPIO43 at every reset no longer reaches the VESC;
  - X1 is a Prog header again: GPIO43/44 carry nothing, so UART flashing over X1 is possible (on
    the buggy R63/R64 are removed, so the CH9121T does not interfere);
  - R63/R64 no longer need to stay removed for the firmware to work (any board can run aztec
    firmware without that rework; on the buggy they stay removed — Decisions 2);
  - the VESC UART runs through the same BSS138-shifted X6 path that has carried the quad's VESC at
    115200 for months.

## What Changes
- **`include/Constants.h`** (aztec):
  - `PIN_VESC_TX` = `GPIO_NUM_4`, `PIN_VESC_RX` = `GPIO_NUM_5`, `VESC_UART_NUM` = 2,
    `VESC_UART_BAUD` = 115200 — the lines and comment copied from `master` (X6 via BSS138 shifters,
    115200 only).
  - `PIN_PARK_BRAKE_LPWM` = `GPIO_NUM_6` (X7 pin 2), `PIN_PARK_BRAKE_RPWM` = `GPIO_NUM_7` (X7 pin 3).
    **LEDC channels unchanged:** `LEDC_CH_PARK_BRAKE_RPWM` 6, `LEDC_CH_PARK_BRAKE_LPWM` 7
    (design D2). Channels 0/3/4/5 stay free.
  - GPIO43/44 get master's comment: UART0, reserved, no console / UART / log output. The "R63/R64
    must be removed" precondition and the "X7 is free" note are removed; the pin-header comment lists
    X6 = VESC, X7 = parking brake.
- **UART0 log silencing stays exactly as it is** — `uartSetDebug(NULL)`,
  `esp_log_set_vprintf(usbOnlyLogVprintf)` (`src/main.cpp:132-164`) and `-DCORE_DEBUG_LEVEL=0`
  (`platformio.ini:33`). That code is already byte-identical to `master`; only the comments that say
  "the steering VESC on aztec" change to master's "reserved UART0" wording (design D3).
- **Code text that names the old pins** (no behaviour change):
  - `src/ParkBrakeController.cpp:98` prints the hard-coded strings `"RPWM GPIO5"` / `"LPWM GPIO4"`:
    print `PIN_PARK_BRAKE_RPWM` / `PIN_PARK_BRAKE_LPWM` as numbers instead, so the log cannot go
    stale again;
  - comments: `include/ParkBrakeLaw.h:179`, `include/ParkBrakeController.h:10`,
    `src/VescMotorDriver.cpp:22-28` (the RX pull-up note about X1 / GPIO44),
    `src/main.cpp:30-48, 132-164, 270-275` (also the error text "Park brake actuator (X6) failed"),
    `src/MavlinkInterface.cpp:168-170`, `src/VehicleController.cpp:722, 825, 1389-1391, 1474, 1627`,
    `src/TelemetryManager.cpp:339`, `src/WebPortal.cpp:1078`, `include/Constants.h:21-31, 44-59,
    72-84, 1157`, `platformio.ini:19-24`.
  - `data/index.html` has five `X6` code comments, none visible to the operator (lines 598, 1714,
    2101, 2775, 4528); they are left
    for the next change that touches the page, so this change needs **no LittleFS upload**.
- **Docs:** `GPIO_PINOUT_CUSTOM_BOARD_S3.md` (§1 summary rows, §2 GPIO 4/5/6/7/43/44 rows, §3 X1 /
  X6 / X7 rows, §4 UART table and LEDC table, §8 warning 1 and 3, §9 migration table and the future
  IS-mux note), `openspec/project.md` (vehicles paragraph, hardware list), `MAVLINK_SETUP.md`
  (lines 476, 1087: "X6 driver" → "X7 driver"), `WEB_PORTAL_SETUP.md:382`,
  `DRONECAN_RESEARCH.md:129` (X6 / GPIO4/5 are the VESC again; the TWAI note), and the API
  compatibility page `UGV/API/README.md` (lines 99, 130, 161 say "драйвер X6") per the project rule.
- **Version and changelog:** `FIRMWARE_VERSION` 1.6.6 → **1.6.7** (`include/Constants.h:1346`; owner
  decision, see Decisions), `include/Changelog.h` entry (uk + en): on the buggy the steering VESC
  moves to X6 and the parking brake to X7 — re-wire both harnesses before or right after flashing,
  otherwise steering does not work and the parking brake does not move; no recalibration needed (when the
  parking-brake harness is moved pin for pin); no LittleFS upload needed; the quad bike changes
  nothing.
- **Specs:** `vehicle-actuators`, `vehicle-systems`, `debug-logging`, `mavlink-interface` deltas (X6
  → X7 for the parking brake, UART0 → UART2 for the VESC; the quad-only "Steering VESC on UART2"
  requirement now covers both vehicles and is renamed).
- **BREAKING (hardware, aztec only):**
  - VESC harness X1 → X6: VESC RX ← X6 pin 2 (GPIO4 TX), VESC TX → X6 pin 3 (GPIO5 RX), GND → X6
    pin 6 — the same as the quad's X6 VESC harness. 5 V logic through the BSS138 shifters (the
    Flipsky 75200 UART pins are 5 V tolerant — `master` pinout §8 warning 3).
  - Parking-brake harness X6 → X7, pin for pin (1 5 V, 2 L_PWM, 3 R_PWM, 4 L_IS, 5 R_IS, 6 GND).
    Kept pin for pin, the actuator's apply direction and NVS `pbrake`/`invert` stay valid. X7 is the
    same actuator-header circuit as X6 (schematic `Control_v0.PDF`); its IS lines go to CD4051 mux
    CH1 (L_IS) / CH2 (R_IS) and are not sampled.
- **No NVS migration.** Pins and UART number are compile-time; the `pbrake` keys (`state`,
  `travel_ms`, `thr_pass`, `invert`), the steering limits and every other setting are unchanged.

## Impact
- Affected specs:
  - `vehicle-actuators` — MODIFIED "BTS7960 Motor Driver Control", "Hardware Configuration", "VESC
    Brushed-DC Steering Driver", "VESC UART RX Idle Pull-Up";
  - `vehicle-systems` — RENAMED + MODIFIED "Quad Bike Steering VESC on UART2" → "Steering VESC on
    UART2"; MODIFIED "GCS Handbrake Command", "Aztec Parking Brake Actuator", "Parking Brake State
    Persistence", "Configurable Parking Brake Travel Time, Throttle Release Point and Direction";
  - `debug-logging` — MODIFIED "USB-CDC Serial Console";
  - `mavlink-interface` — MODIFIED "GCS Vehicle Commands via MAV_CMD_USER_2", "Vehicle Command
    Queries", "Vehicle Capability Broadcast" (only "X6 driver" → "parking-brake driver").
- **Archive order:** the three `mavlink-interface` deltas are copied from the versions in the active
  change `add-headlight-washer-relay` (implemented, bench pending, not archived), which modifies the
  same requirements. **Archive `add-headlight-washer-relay` first.** If its deltas change before
  then, re-base these three. No other active change (`reduce-web-heap-usage`,
  `update-remote-status-card`, `add-rc-channels-remote-buttons`) touches a requirement modified here.
- Affected code: `include/Constants.h`, `src/main.cpp`, `src/ParkBrakeController.cpp`,
  `include/ParkBrakeController.h`, `include/ParkBrakeLaw.h` (comment), `src/VescMotorDriver.cpp`
  (comment), `src/MavlinkInterface.cpp` (comment), `src/VehicleController.cpp` /
  `src/TelemetryManager.cpp` / `src/WebPortal.cpp` (comments), `platformio.ini` (comment),
  `include/Changelog.h`. No native test references a pin (`test/` greps clean); the suites run
  unchanged.
- Affected docs: listed under What Changes.
- Hardware: both harnesses on the buggy; R63/R64 stay removed (Decisions 2).
- **Mismatched firmware and harness** (details and the measured-from-code reasoning in design.md):
  - new firmware, old harness — the VESC on X1 gets no frames (steering link down, every steering
    command refused, the VESC coasts on its own timeout); UART2 TX bytes on GPIO4 reach the
    parking-brake BTS7960 L_PWM input on X6 as short low pulses (a 6-byte `COMM_GET_VALUES` every
    300 ms ≈ 0.5 ms of line activity, ≈ 0.1 % average), not expected to move the self-locking
    actuator; park-brake commands drive the empty X7, so the stored park-brake state stops matching
    the actuator;
  - old firmware, new harness — GPIO4/5 are LEDC outputs at zero duty: GPIO4 holds the VESC RX low
    (a permanent break), GPIO5 drives against the VESC TX output through the level shifter; steering
    link down; a park-brake run puts 10 kHz PWM onto the VESC UART lines, the actuator on X7 does not
    move, and the stored state again stops matching the actuator.
  - Neither mismatch can move the steering. Both make the stored park-brake state wrong if a
    park-brake command (web, GCS, or a service-brake press that releases it) is issued. Hence the
    one-stop order in design.md, ending with one observed RELEASE and APPLY.
- **`master` is not changed.** Its code already has the VESC on X6 / UART2 and no parking brake.
  Its OpenSpec specs, however, still describe the aztec VESC wiring (`vehicle-actuators`
  "Hardware Configuration" / "VESC Brushed-DC Steering Driver" / "VESC UART RX Idle Pull-Up",
  `debug-logging` "USB-CDC Serial Console" — GPIO43/44 / UART0 / X1) while master's code uses
  GPIO4/5 / UART2, and master's `include/Constants.h:45` comment still says "the aztec buggy runs
  its VESC on UART0 / X1". After this change the aztec specs describe the X6 / UART2 VESC that both
  vehicles run, which is what master's specs should say. Correcting master's specs is a separate,
  spec-only follow-up on `master`; do not cherry-pick this change's code into `master` (aztec →
  master is cherry-pick only, and the parking brake is aztec-only).

## Decisions (owner, 2026-12-02)
1. **Version: 1.6.7** (chosen over 1.7.0). Both branches share one number sequence and
   `openspec/project.md` reserves 1.7.0 as master's next minor; the changelog states plainly that
   both harnesses must be re-wired.
2. **R63/R64 on the buggy board stay as they are (removed).** Nothing is connected there, so it
   makes no difference; the firmware does not depend on them either way.
3. **X7 IS lines on the CD4051 mux, read from the board schematic `Control_v0.PDF`:** X7 pin 4 L_IS →
   ADC_L → net `Analog_3` → CD4051 pin 14 = **CH1**; X7 pin 5 R_IS → ADC_R → net `Analog_4` → pin 15 =
   **CH2**. Cross-check: X6 L_IS → `Analog_1` → pin 12 = CH3 and X6 R_IS → `Analog_2` → pin 13 = CH0,
   as already recorded for X6. Full mux map: CH0 `Analog_2` (pin 13), CH1 `Analog_3` (14), CH2
   `Analog_4` (15), CH3 `Analog_1` (12), CH4 `Analog_8` (1), CH5 `Analog_5` (5), CH6 `Analog_7` (2),
   CH7 `Analog_6` (4); L_IS / R_IS of X6 → `Analog_1`/`2`, X7 → `Analog_3`/`4`, X8 → `Analog_5`/`6`,
   X9 → `Analog_7`/`8`. X6, X7 and X8 are instances of the same actuator sheet ("Актуатор 1/2/3":
   L_PWM/R_PWM/L_IS/R_IS → PWM_L/PWM_R/ADC_L/ADC_R), X7 carrying PWM_3 (pin 2) / PWM_4 (pin 3), so the
   X7 PWM and IS path is the same circuit as X6's. The firmware does not sample the IS lines; the
   parking-brake current sense stays a later change.
