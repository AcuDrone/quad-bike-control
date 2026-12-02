## 0. Preconditions
- [x] 0.1 Proposal approved by the owner. Decisions recorded in proposal.md (2026-12-02): 1.6.7,
  R63/R64 stay removed, X7 IS lines = CD4051 mux CH1 (L_IS) / CH2 (R_IS) from the schematic.
- [x] 0.2 Work on `aztec` only. Do not cherry-pick any of this into `master`.
- [x] 0.3 Version check before the bump: `FIRMWARE_VERSION` is still 1.6.6 on `aztec`
  (`include/Constants.h:1346`) and no other change has taken 1.6.7 on either branch.

## 1. Pin map (`include/Constants.h`)
- [x] 1.1 VESC block replaced by master's (`master:include/Constants.h:43-50`): `PIN_VESC_TX`
  `GPIO_NUM_4` (X6 pin 2), `PIN_VESC_RX` `GPIO_NUM_5` (X6 pin 3, pull-up note), `VESC_UART_NUM` 2,
  `VESC_UART_BAUD` 115200; comment "X6 via BSS138 shifters — 115200 only"; leave out master's
  line 45 ("The aztec buggy runs its VESC on UART0 / X1 instead"); drop the R63/R64 precondition
  and the ROM-banner note.
- [x] 1.2 `PIN_PARK_BRAKE_LPWM` `GPIO_NUM_6` (X7 pin 2), `PIN_PARK_BRAKE_RPWM` `GPIO_NUM_7` (X7 pin 3);
  `LEDC_CH_PARK_BRAKE_RPWM` 6 / `LEDC_CH_PARK_BRAKE_LPWM` 7 unchanged; block comment says X7, IS lines
  on CD4051 mux CH1 (L_IS) / CH2 (R_IS), "not sampled".
- [x] 1.3 Header comments: the "no firmware function" list gets master's GPIO43/44 entry (UART0
  reserved, no console / UART / log); "GPIO4/5 are not free: steering VESC on X6"; the "X7 is free"
  note (line 72) removed; the steering-actuator comment (lines 44-47) says UART2 and "LEDC 6/7 drive
  the aztec parking brake on X7"; the serial-debug comment (line 1157) uses master's wording.
- [x] 1.4 Grep: no `GPIO_NUM_43` / `GPIO_NUM_44` / `UART_NUM_0` / `VESC_UART_NUM 0` left in `include/`
  or `src/`; `git diff master aztec -- include/Constants.h` shows no difference in the VESC block.

## 2. Code text (no behaviour change)
- [x] 2.1 `src/ParkBrakeController.cpp:98`: print `PIN_PARK_BRAKE_RPWM` / `PIN_PARK_BRAKE_LPWM` as
  numbers (e.g. `"RPWM GPIO%d"`) instead of the hard-coded `"RPWM GPIO5"` / `"LPWM GPIO4"`.
- [x] 2.2 `src/main.cpp`: comments at 30-34 and 44-48 (VESC UART2 / X6 on both vehicles; parking
  brake on X7), 132-136 and 158-162 (master's UART0 wording; the silencing code itself unchanged),
  270-275 (X7; error text "Park brake actuator (X7) failed").
- [x] 2.3 Comments: `include/ParkBrakeLaw.h:179` (RPWM GPIO7, LPWM GPIO6), `include/ParkBrakeController.h:10`,
  `src/VescMotorDriver.cpp:22-28` (RX pull-up: GPIO5 on X6 behind the BSS138 shifter, as on master),
  `src/MavlinkInterface.cpp:168-170`, `src/VehicleController.cpp:722, 825, 1389-1391, 1474, 1627`,
  `src/TelemetryManager.cpp:339`, `src/WebPortal.cpp:1078`, `platformio.ini:19-24` (master's wording
  for UART0).
- [x] 2.4 `data/index.html` left unchanged (comments only; no LittleFS upload in this change).

## 3. Version and changelog
- [x] 3.1 `FIRMWARE_VERSION` "1.6.6" → "1.6.7" (`include/Constants.h:1346`).
- [x] 3.2 `include/Changelog.h` entry 1.6.7 (uk + en, operator wording, "багі" in Ukrainian): on the
  buggy the steering VESC moves to X6 and the parking brake to X7, both harnesses must be re-wired
  together with this firmware, otherwise the steering does not work and the parking brake does not
  move; after re-wiring release and apply the parking brake once; no recalibration and no LittleFS
  upload needed; nothing changes on the quad bike.

## 4. Docs
- [x] 4.1 `GPIO_PINOUT_CUSTOM_BOARD_S3.md`: §1 summary rows (parking brake on X7; wired LAN line
  — UART0 no longer drives the VESC); §2 rows GPIO 4/5 (`PIN_VESC_TX`/`RX`, UART2, same as master),
  6/7 (`PIN_PARK_BRAKE_LPWM`/`RPWM`, LEDC 7/6), 43/44 (reserved, no function; R63/R64 removed on
  the buggy board); §3 X1 (Prog header, UART flashing usable again), X6 (VESC UART2, as on master),
  X7 (parking-brake BTS7960, IS on mux CH1 (L_IS) / CH2 (R_IS), not sampled; same actuator-header
  circuit as X6 per the schematic); §4 UART table (UART0 reserved, UART2 = VESC)
  and LEDC table (ch 6/7 = parking brake on X7); §8 warning 1 (GPIO43/44 reserved) and warning 3
  (X6 VESC and X9 MAVLink through BSS138, as on master); §9 migration table and the future IS-mux
  row (X7 IS lines CH1 / CH2; full mux map in proposal.md Decisions 3).
- [x] 4.2 `openspec/project.md`: vehicles paragraph (VESC on UART2 / X6 on both vehicles, R63/R64
  not needed by the firmware, X7 = parking brake) and the hardware list ("aztec parking brake …
  (X7)").
- [x] 4.3 `MAVLINK_SETUP.md:476, 1087`, `WEB_PORTAL_SETUP.md:382`, `DRONECAN_RESEARCH.md:129`: X6 →
  X7 for the parking brake; X6 / GPIO4/5 are the VESC again.
- [x] 4.4 Per the project rule for `MAVLINK_SETUP.md` changes, update the API compatibility page
  `UGV/API/README.md` (lines 99, 130, 161: "драйвер X6" → "драйвер X7"); no API item changes.

## 5. Checks
- [x] 5.1 `pio run -e esp32-s3-devkitc-1` builds with no new warnings in project code.
- [x] 5.2 `pio test -e native` green (no suite references a pin; run them all anyway).
- [x] 5.3 `openspec validate move-aztec-vesc-to-x6-and-park-brake-to-x7 --strict` passes.
- [x] 5.4 Archive order noted: `add-headlight-washer-relay` is archived before this change (its
  `mavlink-interface` deltas are the base of ours); re-base if they changed.

## 6. Bench and vehicle (separate from §1–5; nothing here is done by code)
Order per design.md "Migration Plan". Wheels chocked.
- [ ] 6.1 Re-wire with the board off: VESC X1 → X6 (VESC RX ← pin 2, VESC TX → pin 3, GND ← pin 6,
  as on the quad); parking-brake harness X6 → X7 pin for pin. Record the actuator's state before.
- [ ] 6.2 VESC comms: USB log `[VESC] UART2 started: RX=5 (pull-up on) TX=4 @ 115200 baud`;
  telemetry `VESC_OK` = 1 within a few seconds of the VESC powering up; no growing CRC / stop-byte /
  resync counters over 5 minutes with WiFi and the web page open.
- [ ] 6.3 Steering: boot centring when calibrated, web jog both ways, MAVLink steering both ways,
  limits and centre as before (no recalibration expected).
- [ ] 6.4 Parking brake on X7: one RELEASE and one APPLY watched at the actuator — direction as
  before (`invert` unchanged), full travel within `travel_ms` + 500 ms, the web card state matches the
  actuator afterwards; USB log `[PBRAKE] Drive … (RPWM GPIO7 / LPWM GPIO6 …)`.
- [ ] 6.5 Reset behaviour: power-cycle, press RESET and do one OTA reboot; the parking-brake
  actuator does not twitch and the steering does not move on any of them.
- [ ] 6.6 GCS: caps query still `0x3F` (washer off) / `0x7F` (washer on) on the buggy.
- [ ] 6.7 Optional: UART flashing over X1 with a USB-UART adapter (TxD/RxD/GND, BOOT + RESET) works.
