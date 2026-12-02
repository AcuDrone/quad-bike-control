# Design: move-aztec-vesc-to-x6-and-park-brake-to-x7

## Context
- **Today on aztec (verified in code):**
  - VESC: `PIN_VESC_TX` GPIO43, `PIN_VESC_RX` GPIO44, `VESC_UART_NUM` 0 (`include/Constants.h:56-59`),
    opened by `steeringVesc.begin(PIN_VESC_RX, PIN_VESC_TX, VESC_UART_BAUD)` (`src/main.cpp:243`).
    X1 is 3.3 V direct through 510 Ω R13/R14, no level shifter; R63/R64 to the CH9121T are removed.
  - Parking brake: `PIN_PARK_BRAKE_LPWM` GPIO4 (LEDC 7), `PIN_PARK_BRAKE_RPWM` GPIO5 (LEDC 6)
    (`include/Constants.h:81-84`), `parkBrakeActuator.begin(RPWM, LPWM, LEDC 6, LEDC 7)`
    (`src/main.cpp:273`). The only `BTS7960Controller`; it configures `LEDC_TIMER_1` (10 kHz, 8-bit).
  - X7 (GPIO6/7): nothing in `src/` or `include/` configures or mentions these pins except comments
    (`include/Constants.h:72`, `src/main.cpp:46`). The one-time NVS cleanup of the old X7 service
    brake (`brake` namespace keys `travel_ms` / `hold_pwm`, `src/IboosterBrake.cpp:112`,
    `src/main.cpp:302`) is about NVS keys, not pins, and does not conflict.
  - No `#ifdef` or build flag selects pins; the pin map is only `Constants.h`.
- **On master (verified):** the VESC is on GPIO4/5 / UART2 / X6 (`master:include/Constants.h:47-50`);
  X7 carries the quad's service-brake BTS7960 on GPIO6/7 (LEDC 5/4). The UART0 silencing code in
  `src/main.cpp` (`usbOnlyLogVprintf`, `uartSetDebug(NULL)`, `esp_log_set_vprintf`) and
  `-DCORE_DEBUG_LEVEL=0` are identical on both branches; `git diff master aztec -- platformio.ini`
  shows only the native test list.
- **Board circuit (GPIO_PINOUT_CUSTOM_BOARD_S3.md):** X6 pins 2/3 = PWM_1/PWM_2 (GPIO4/5), X7 pins
  2/3 = PWM_3/PWM_4 (GPIO6/7), both "L_PWM / R_PWM" BTS7960 headers with pin 1 = 5 V fused, 6 = GND,
  4/5 = IS to the CD4051 mux (X6: CH3 L_IS / CH0 R_IS; X7: CH1 L_IS / CH2 R_IS — schematic
  `Control_v0.PDF`, proposal.md Decisions 3). Master's pinout (§8 warning 3) states the X6 and X9
  header lines pass through BSS138 bidirectional shifters with 10 K pull-ups to 5 V, 1 K series and
  100 pF, verified at 115200, and that the VESC STM32 pins are 5 V tolerant. The schematic shows
  X6, X7 and X8 as instances of the same actuator sheet ("Актуатор 1/2/3"), so the X7 PWM / IS path
  is the same circuit as X6's; X7 also drove a BTS7960 at 10 kHz on both vehicles for months (quad
  service brake, aztec service brake before 1.6.0), so it is proven for this load.
- **Strapping:** pinout §8 warning 2 lists GPIO0, GPIO3, GPIO45, GPIO46 as strapping pins. GPIO4–7
  and GPIO43/44 are not strapping pins.

## Goals / Non-Goals
- Goals: the owner's pin moves; VESC constants identical to master; GPIO43/44 unused as on master;
  no behaviour change other than which connector carries what.
- Non-Goals: parking-brake current sensing; changes on `master` (code or specs); refitting R63/R64;
  the postponed VESC-on-CAN idea (`move-aztec-vesc-to-can`, postponed, no proposal open).

## Decisions
- **D1 — Copy master's VESC block verbatim.** `PIN_VESC_TX` GPIO4, `PIN_VESC_RX` GPIO5,
  `VESC_UART_NUM` 2, `VESC_UART_BAUD` 115200, and master's comment (X6 via BSS138, 115200 only).
  After this change `git diff master aztec -- include/Constants.h` shows no VESC difference.
  The RX internal pull-up (`src/VescMotorDriver.cpp:36`) stays: master applies it on GPIO5 too, and
  it is harmless next to the board's shifter pull-up.
- **D2 — Keep LEDC channels 6/7 for the parking brake.** `BTS7960Controller::begin()` takes pin and
  channel separately and routes through the GPIO matrix; nothing ties a channel to a connector.
  Channels 4/5 (master's X7 numbering) would only matter if the code were shared with master, and it
  is not (the parking brake is aztec-only). Changing them would touch the spec scenario "Former
  steering PWM pins are reallocated" and the LEDC table for no gain.
- **D3 — UART0 handling: adopt master as is.** The silencing stays — it is not VESC-specific, it is
  what keeps X1 (and the CH9121T on the quad) quiet. Only comments change, to master's wording.
  Nothing else in aztec code exists because the VESC was on UART0 (no UART0-specific branch in
  `VescMotorDriver`; `VESC_UART_NUM` is only used for the constructor and a log line).
- **D4 — Park-brake log line prints the pin constants.** `src/ParkBrakeController.cpp:98` hard-codes
  `"RPWM GPIO5"` / `"LPWM GPIO4"`; it prints `PIN_PARK_BRAKE_RPWM` / `PIN_PARK_BRAKE_LPWM` instead.
- **D5 — Spec wording names the driver, not the connector, where the connector is incidental.**
  "X6 driver" in the MAVLink / GCS requirements becomes "parking-brake driver", so the next move does
  not touch those requirements again. The parking-brake hardware requirement names X7 and its pins.
- **D6 — No LittleFS change.** The page has only code comments that mention X6; they wait for the
  next page change.

## Mismatch consequences (firmware and harness out of step)
Worked out from the code; not bench-measured.
- **New firmware (1.6.7), old harness (VESC on X1, parking-brake BTS7960 on X6):**
  - GPIO43/44 are not configured at runtime; the VESC on X1 gets only the ROM bootloader banner at
    reset (as today). No `COMM_GET_VALUES` reply → `driverOk()` false after
    `STEER_VESC_COMM_TIMEOUT_MS` (1 s) → every steering command refused; the VESC releases the motor
    on its own timeout. The steering cannot move.
  - GPIO4 is UART2 TX (idle high) on X6 pin 2 = BTS7960 L_PWM. GPIO5 is UART2 RX (input, internal
    pull-up) on X6 pin 3 = R_PWM, so R_PWM reads high or floats at the shifter's pull-up level. The
    driver sends a 6-byte `COMM_GET_VALUES` frame every `STEER_VESC_TELEM_MS` (300 ms) and a zero-duty
    frame on each `stop()`: ≈ 0.5 ms of line activity per 300 ms. During its 0-bits L_PWM is low
    while R_PWM is high, i.e. short pulses in the RPWM direction (APPLY with `invert` 0), ≈ 0.1 %
    average. Between frames both inputs are high (both high-sides on, motor terminals at the same
    potential, no torque). A self-locking actuator is not expected to move, but this is not the
    spec'd "both PWM 0" rest state — unplug X6 from the actuator if the buggy must run like this.
  - A park-brake command drives GPIO6/7 into an empty X7: the run completes, the actuator does not
    move, and NVS `pbrake`/`state` records `APPLIED` / `RELEASED` that is not true.
- **Old firmware (≤ 1.6.6), new harness (VESC on X6, parking-brake BTS7960 on X7):**
  - The VESC on X6 sees GPIO4/5 as LEDC outputs at zero duty: VESC RX held low (permanent break, no
    valid frame) and GPIO5 driven low against the VESC TX output through the shifter (current
    limited by the 1 K series path; not a designed state — do not leave it). Steering link down.
  - X7 (GPIO6/7) is not configured by the old firmware; the parking-brake BTS7960 is not driven.
  - A park-brake run puts 10 kHz PWM on the VESC UART lines; the actuator does not move; NVS state
    becomes wrong as above.
- **Common to both:** the steering cannot be driven; the parking brake does not move; the stored
  park-brake state can go wrong if any park-brake command (web, GCS, or a service-brake press that
  triggers "Parking Brake Release by Service-Brake Press") is issued while mismatched.

## Boot and reset behaviour after the change
- GPIO6/7 are not strapping pins and sit on the same header circuit as GPIO4/5, so the parking-brake
  inputs see the same levels through reset as they do on X6 today; nothing new is introduced. The
  firmware still drives nothing at boot (`begin()` + `stop()`, state only restored).
- GPIO5 (VESC RX) is an input; GPIO4 (VESC TX) idles high through the shifter pull-up during reset,
  so the VESC sees an idle line. The ROM banner goes to GPIO43 only — no longer the VESC.

## Risks / Trade-offs
- Flashing without re-wiring leaves the buggy without steering → mitigated by the one-stop order
  below, the changelog line and the warning at the top of proposal.md.
- X7 is the same actuator-header circuit as X6 (schematic) and has driven a BTS7960 at 10 kHz on both
  vehicles → bench task 6.4 checks the direction and travel anyway.
- The VESC goes from 3.3 V direct (X1) to the 5 V BSS138 path (X6) → that path runs the same VESC
  model at the same baud on the quad; bench task 6.2 watches CRC / resync counters with WiFi on.

## Migration Plan
1. Before the stop: note the parking-brake state shown on the web card; choose the state to leave
   the buggy in (applied, wheels chocked, is the safe default) and do not command it again until
   step 5.
2. Flash 1.6.7 (USB-C, or OTA). From here until step 4 do not issue steering or park-brake commands.
3. Power the board off (main 12 V off; the VESC and the actuator supply too).
4. Re-wire: VESC harness X1 → X6 (VESC RX ← pin 2, VESC TX → pin 3, GND ← pin 6, like the quad);
   parking-brake harness X6 → X7 pin for pin.
5. Power on. Check `[VESC] UART2 started: RX=5 (pull-up on) TX=4`, `VESC_OK` = 1 and steering both
   ways. Then one RELEASE and one APPLY on the parking brake, watching the actuator, so the stored
   state matches the hardware again; if the direction is reversed, the harness was not moved pin for
   pin — fix the harness or flip `invert`.
- **Rollback:** the same steps with 1.6.6 and the old harness positions.

## Open Questions
None. The owner's answers (1.6.7, R63/R64 stay removed, X7 IS on mux CH1 / CH2) are in proposal.md
"Decisions (owner, 2026-12-02)".
