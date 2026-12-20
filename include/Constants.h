#ifndef CONSTANTS_H
#define CONSTANTS_H

#include <Arduino.h>
#include "RelayBoardLaw.h"   // RELAY_N() for the relay-number sets below
#include "IboosterProto.h"   // IB_ID_* for the RXB1 acceptance filters

// ============================================================================
// GPIO PIN ASSIGNMENTS — custom control board "Control_v0" (ESP32-S3-WROOM-1U)
// ============================================================================
//
// WIRING AUTHORITY: GPIO_PINOUT_CUSTOM_BOARD_S3.md (§2 full pin table, §9 the
// migration summary this header was written from). If this header and that
// document disagree about a pin, the document describes what the copper does —
// resolve the divergence before running the firmware on the vehicle.
//
// This is a HARD SWITCH: the ESP32-S3-DevKitC-1 hand-wired map (GPIO_PINOUT_S3.md)
// is no longer supported and there is no board-selection build flag.
//
// Pins that deliberately have NO firmware function:
//   GPIO19/20 — native USB D-/D+ (USB-CDC console, flashing). Never assign.
//   GPIO43/44 — UART0, the Prog header X1 (R63/R64 to the CH9121T are removed on
//               the aztec board). RESERVED: no console, no UART and no log output
//               on them (the console is USB-CDC, ARDUINO_USB_CDC_ON_BOOT=1).
//   GPIO45    — CFG_CH9121T (LAN config strap), untouched.
//   GPIO0/21, GPIO10-13 — spare (system LED, Hall_1 B, Hall_2/3).
//   GPIO14 (Hall_1 A, X3) is no longer spare on aztec: it is the ECU tacho input
//   (PIN_TACHO, change add-tacho-rpm-input).
// GPIO4/5 are NOT free: they carry the steering VESC on X6 (UART2, see PIN_VESC_TX).
// GPIO6/7 are NOT free: they carry the aztec PARKING-BRAKE BTS7960 on X7
// (PIN_PARK_BRAKE_LPWM / PIN_PARK_BRAKE_RPWM below).

// MAVLink telemetry link (UART1 to Pixhawk TELEM, connector X9 via BSS138 shifters)
// ⚠ Verified at 115200 only — do NOT raise the baud rate (pinout §8.3).
#define PIN_MAVLINK_RX      GPIO_NUM_18  // UART1 RX <- Pixhawk TX (X9 pin 3)
#define PIN_MAVLINK_TX      GPIO_NUM_17  // UART1 TX -> Pixhawk RX (X9 pin 2)
#define MAVLINK_UART_NUM    UART_NUM_1   // UART1 for MAVLink
#define MAVLINK_BAUD_RATE   115200       // Pixhawk TELEM baud

// Transmission Servo (GXservo HS-1005SGT 150KG, aztec) — X8 pin 3
#define PIN_TRANS_SERVO     GPIO_NUM_16  // LEDC Channel 2

// Steering Actuator — driven by a Flipsky 75200 VESC over UART2 (brushed-DC mode).
// See "VESC STEERING DRIVER CONFIGURATION" below. The former BTS7960 steering PWM
// pins (GPIO17/18) and their LEDC channels (6/7) are fully released: GPIO17/18 are
// now the MAVLink UART and LEDC 6/7 drive the aztec parking brake on X7.

// VESC steering driver UART (UART_NUM_2; UART0 reserved for LAN, UART1 = MAVLink)
// Connector X6 via BSS138 shifters — 115200 only (pinout §8.3).
#define PIN_VESC_TX         GPIO_NUM_4    // ESP TX -> VESC RX (X6 pin 2)
#define PIN_VESC_RX         GPIO_NUM_5    // ESP RX <- VESC TX (X6 pin 3); internal pull-up set in VescMotorDriver::begin()
#define VESC_UART_NUM       2             // UART_NUM_2
#define VESC_UART_BAUD      115200        // VESC app default baud

// I2C1 ("Wire") — the EXTERNAL header bus on X14: NO device fitted (the steering
// angle sensor is a Bosch LWS on the CAN bus), so `Wire` is not started. DEFINED
// ONLY — kept for the documented contingency of moving the relay board to X14
// (see the bus map below).
#define PIN_I2C1_SDA        GPIO_NUM_1    // I2C1 SDA (X14) — defined, unused
#define PIN_I2C1_SCL        GPIO_NUM_2    // I2C1 SCL (X14) — defined, unused

// Throttle Servo (PWM via LEDC) — X8 pin 2
#define PIN_THROTTLE_PWM    GPIO_NUM_15  // LEDC Channel 1
#define LEDC_CH_THROTTLE    1

// Parking-brake linear actuator (BTS7960) — X7, AZTEC ONLY (change add-aztec-parking-brake;
// moved from X6 by move-aztec-vesc-to-x6-and-park-brake-to-x7).
// Self-locking actuator with built-in limit switches, no position feedback: a run is timed
// (travel + margin at full duty, then both PWM 0, no hold). The only BTS7960 on aztec: its begin()
// configures the shared motor timer (LEDC_TIMER_1, MOTOR_PWM_FREQ 10 kHz, 8-bit). L_IS / R_IS go to the CD4051
// mux CH1 (L_IS) / CH2 (R_IS) and are not sampled. Which pin tightens the cable is set by NVS
// "pbrake"/invert. On master X7 is the quad's service brake: never cherry-pick this into master.
#define PIN_PARK_BRAKE_LPWM      GPIO_NUM_6   // LEDC Channel 7 (X7 pin 2)
#define PIN_PARK_BRAKE_RPWM      GPIO_NUM_7   // LEDC Channel 6 (X7 pin 3)
#define LEDC_CH_PARK_BRAKE_RPWM  6
#define LEDC_CH_PARK_BRAKE_LPWM  7

// SPI CAN Controller (MCP2515 + TJA1051T/3, 8 MHz crystal → MCP_8MHZ). One shared
// 500 kbit/s bus: the engine ECU (OBD-II 0x7DF/0x7E8), the Bosch LWS steering angle sensor
// (0x305, 100 Hz) AND the Bosch iBooster service brake (0x38B-0x38D ours, 0x38E/0x38F/0x39D its).
// See "CAN CONTROLLER CONFIGURATION" for the filter plan.
#define PIN_CAN_MOSI        GPIO_NUM_42  // SPI MOSI
#define PIN_CAN_MISO        GPIO_NUM_41  // SPI MISO
#define PIN_CAN_SCK         GPIO_NUM_40  // SPI SCK
#define PIN_CAN_CS          GPIO_NUM_39  // SPI Chip Select
#define PIN_CAN_INT         GPIO_NUM_38  // MCP2515 INT → CAN task wake-up (FALLING edge); the task also polls every CAN_POLL_MS

// X10 (Buck-Boost connector). aztec has NO boost board: pin 3 carries the 12 V battery +
// for the battery sense (see "12 V BATTERY SENSE"). GPIO46 is still driven HIGH (harmless).
#define PIN_BOOST_EN        GPIO_NUM_46  // Boost enable (X10 pin 1) — unused on aztec. 100K pulldown R7
#define PIN_ADC_24V         GPIO_NUM_9   // X10 pin 3 through the 200K/24K divider, ADC1 — 12 V battery sense on aztec

// Driveline speed sensor (12V hall) pulse input — connector X2, PCNT counted.
// Signal path: X2.1/X2.2 -> 470R R22 -> 6N137 LED -> open-collector + pull-up -> GPIO8.
// ⚠ The optocoupler INVERTS the signal (LED conducting = GPIO8 LOW), so the firmware
// counts the FALLING edge and does not "fix" the polarity — pulse rate is identical on
// either edge.
// ⚠ HARDWARE: a 12V sensor needs 560R-1k extra in series in the cable (or R22 reworked to
// 1k); the stock 470R alone passes ≈22 mA, over the 6N137's 20 mA absolute maximum.
#define PIN_SPEED_SENSOR    GPIO_NUM_8

// ECU tachometer input (aztec: Delphi MT05 grey connector J1 pin 6, ≈12 V square wave,
// ≈50 % duty) — connector X3 (Hall_1 channel A), external PC817 wired as an EMITTER FOLLOWER:
//   TACHO -> 1.5 kΩ 0.25 W -> PC817 pin 1 (A); pin 2 (K) -> vehicle GND;
//   pin 4 (C) -> X3.1 (5 V); pin 3 (E) -> X3.2 -> 1.2K/2.2K divider + TVS -> GPIO14.
//   NO pull-up resistor, X3.4 (GND) unused. The divider is the emitter load.
// The signal is NOT inverted: LED on (ECU output high) -> ≈3.1 V at GPIO14 (high), LED off ->
// the 2.2K pulls GPIO14 to 0 V. The firmware times the RISING edge only, so neither polarity
// nor duty matters. Plain input, no internal pull. The crank sensor is NOT tapped.
#define PIN_TACHO           GPIO_NUM_14

// CD4051 8:1 current-sense mux common output (BTS7960 IS channels), ADC1.
// DEFINED ONLY — the mux-control PCA9557 U2 @ 0x1C is not driven by this firmware,
// so this pin is not sampled. GPIO3 is also the JTAG-source strap; input-only use is safe.
#define PIN_ADC_IS_MUX      GPIO_NUM_3

// ============================================================================
// I2C BUSES AND PORT EXPANDERS
// ============================================================================
//
// Functions that used to be direct GPIO (gear switches, four relays) now live behind PCA9557 port expanders, so reads and writes are
// fallible. Every expander driver instance is bound to exactly one bus and one
// address at construction — there is no bus scanning.
//
// BUS MAP — scan-verified on the assembled board. It overrides the schematic
// port names, which suggested U10 was on I2C1:
//
//   I2C1 "Wire"  (GPIO1/2)   : external header X14 only — NO device fitted, not started
//   I2C2 "Wire1" (GPIO48/47) : BOTH on-board PCA9557s —
//                              opto-input U10 0x1A, CD4051 mux U2 0x1C
//                              + ONE external relay board on header X15:
//                                the PCA9557 relay board 0x1F, or
//                                the XL9535-K8V5 relay board 0x20..0x27 (default 0x20), or
//                                the Relay_v2 TCA9554 relay board 0x20..0x27 (as built 0x27)
//
// Expected boot scan: I2C2 = 0x1A 0x1C + 0x1F (PCA9557 relay board) or one of
// 0x20..0x27 (XL9535-K8V5 or Relay_v2 TCA9554 relay board — told apart by the read-only
// kind probe). The relay board is selected once at boot
// (RelayController::begin(), setting NVS "relay"/"board"). No expander driver restarts
// Wire1; after setup() only the main-owned I2cBusRecovery routine does (SCL unlock +
// Wire1.end()/begin() on bus evidence, 1.5.26). Each expander keeps its own fail-safe
// (BoardInputs re-configures itself, RelayController verifies every write on the pins and
// re-inits the relay port while faulted).
// (Steering feedback is on CAN since firmware 1.3.0 — the former AS5600 pair on
// X14/X15 is gone.)
//
// ⚠ The I2C2 level shifter low side is jumper-selected: R16 populated (3V3),
//   R18 not (pinout §8.6).

#define PIN_RELAY_SDA       GPIO_NUM_48  // I2C2 SDA (on-board U10/U2 + X15 relay board, BSS138 level shifted)
#define PIN_RELAY_SCL       GPIO_NUM_47  // I2C2 SCL (on-board U10/U2 + X15 relay board, BSS138 level shifted)
// I2C runs at 100 kHz (the relay board sits at the end of a cable run on X15); 400 kHz was
// tried and rejected for lack of margin. Raising it again would need a stronger pull-up.
#define I2C_BUS_FREQ_HZ     100000       // 100 kHz (see note above)
// I2C2 timeout + bus unlock (I2cBusRecovery, change add-event-journal-and-link-recovery D11).
// Wire1.setTimeOut(I2C_TIMEOUT_MS) after every Wire1.begin(): a dead bus can no longer hold a
// transaction for the core's 50 ms default. Only I2cBusRecovery restarts Wire1 after setup().
#define I2C_TIMEOUT_MS             20    // ms — max duration of one Wire1 transaction
#define I2C_UNLOCK_CLOCKS          9     // SCL pulses bit-banged to free a slave holding SDA low
#define I2C_RECOVER_MIN_MS         1000  // ms — min spacing between bus recoveries (all callers)
#define BOARD_INPUT_UNLOCK_FAILS   8     // consecutive failed opto-input polls (~200 ms) before a bus recovery

#define PCA9557_ADDR_INPUTS        0x1A  // On-board opto-input expander U10 (I2C2)
// PCA9557 relay board on X15 → I2C2, as shipped strapped A2A1A0 = 111 → 0x1F.
// The strap is kept: 0x1F collides with neither on-board expander (0x1A / 0x1C).
#define PCA9557_ADDR_RELAYS        0x1F  // External PCA9557 relay board
// XL9535-K8V5 relay board (PCA9535-compatible, port P0 only): pads A0..A2 → 0x20..0x27,
// default 0x20. Collides with nothing on I2C2. Hardware: J1 removed, VIN from the X15
// 3.3 V side, the 5V relay terminal fed separately (≈0.6 A), shared GND.
#define XL9535_ADDR_MIN            0x20  // XL9535 relay board, pads A2A1A0 = 000 (default)
#define XL9535_ADDR_MAX            0x27  // XL9535 relay board, pads A2A1A0 = 111
// Relay_v2 relay board (TI TCA9554, PCA9557 register layout): straps A2A1A0 → 0x20..0x27,
// as built 111 = 0x27. Same block as the XL9535; RelayController's kind probe (pointer 0x06:
// XL9535 ACKs, TCA9554 NACKs) tells them apart before any register write.
#define TCA9554_ADDR_MIN           0x20  // Relay_v2 TCA9554, straps A2A1A0 = 000
#define TCA9554_ADDR_MAX           0x27  // Relay_v2 TCA9554, straps A2A1A0 = 111 (as built)
#define PCA9557_ADDR_MUX_RESERVED  0x1C  // On-board CD4051 mux control U2 (I2C2) — NEVER addressed

// Opto-isolated input bit indices on PCA9557 U10.
//
// ⚠ The In1..In8 = bits 0..7 assumption taken from the schematic is WRONG for the
//   gear channels — the routing is not 1:1, same story as the relay board above.
//   Bench-verified 2026-08-21 (quad-bike lever sweep, live raw dump): the X16 gear
//   lines land on port bits 0, 1, 6 and 7. Bits 2, 3 and 4 sat HIGH and bit 5 LOW
//   throughout — none of them ever moved.
//
// AZTEC GEAR SENSING — 3-bit CODE, not one-hot. The aztec buggy's gear selector
// drives three of those lines as a binary code (the quad bike's one-hot four-line
// assignment — NEUTRAL=0 REVERSE=1 LOW=6 HIGH=7 — lives on `master`). Bit 7 (the
// quad bike's HIGH line) is NOT wired on aztec and is ignored completely: it may
// float HIGH.
//
// Same opto polarity as before: a line reads HIGH ("1") when it is engaged (the
// opto conducts at rest → pin LOW; engaging the line opens it → pin HIGH).
// X17 (bits 2-5) is spare; bit 4 (In5) was the brake "released" endstop until the iBooster.
//
// Code bit order, written left to right as [A B C] = [bit 0, bit 1, bit 6]:
//   code = (A << 2) | (B << 1) | C, so the literal 0b101 reads A=1 B=0 C=1.
#define BOARD_IN_BIT_GEAR_CODE_A   0     // X16 — code MSB (quad-bike NEUTRAL line), engaged = HIGH
#define BOARD_IN_BIT_GEAR_CODE_B   1     // X16 — code middle (quad-bike REVERSE line), engaged = HIGH
#define BOARD_IN_BIT_GEAR_CODE_C   6     // X16 — code LSB (quad-bike LOW line), engaged = HIGH

// DEFAULT gear codes ([bit0 bit1 bit6]); the web gear code calibration may override them at
// runtime (NVS "transmission" code_r/n/h/l). Every other code — 000, 100, 110, 111 — decodes to
// GEAR_UNKNOWN: 000 (all lines open, e.g. mid-shift) and 111 (opto feed lost, all
// float HIGH) both land there, keeping the fail-safe of the old one-hot decode.
#define GEAR_CODE_LOW              0b101
#define GEAR_CODE_HIGH             0b001
#define GEAR_CODE_NEUTRAL          0b011
#define GEAR_CODE_REVERSE          0b010
static_assert(GEAR_CODE_LOW != GEAR_CODE_HIGH && GEAR_CODE_LOW != GEAR_CODE_NEUTRAL &&
              GEAR_CODE_LOW != GEAR_CODE_REVERSE && GEAR_CODE_HIGH != GEAR_CODE_NEUTRAL &&
              GEAR_CODE_HIGH != GEAR_CODE_REVERSE && GEAR_CODE_NEUTRAL != GEAR_CODE_REVERSE,
              "gear codes must be distinct");
static_assert(GEAR_CODE_LOW <= 0b111 && GEAR_CODE_HIGH <= 0b111 &&
              GEAR_CODE_NEUTRAL <= 0b111 && GEAR_CODE_REVERSE <= 0b111,
              "gear codes are 3-bit");
static_assert(GEAR_CODE_LOW != 0b000 && GEAR_CODE_HIGH != 0b000 && GEAR_CODE_NEUTRAL != 0b000 &&
              GEAR_CODE_REVERSE != 0b000 && GEAR_CODE_LOW != 0b111 && GEAR_CODE_HIGH != 0b111 &&
              GEAR_CODE_NEUTRAL != 0b111 && GEAR_CODE_REVERSE != 0b111,
              "000 (mid-shift) and 111 (lost opto feed) must stay UNKNOWN");

// Relay function assignment, as RELAY-NUMBER sets (bit0 = Relay_1 … bit7 = Relay_8 — the
// same encoding as the `relay_test` telemetry), NOT port masks. RelayController::begin()
// builds the whole-port masks from these through the DETECTED board's Relay_N → bit table
// (include/RelayBoardLaw.h):
//   PCA9557 relay board (0x1F) — ⚠ NOT 1:1, verified against the Relay.PrjPcb netlist;
//     do NOT "simplify" it to Relay_N = bit N-1 (that would crank on a light request):
//       Relay_1=IO4  Relay_2=IO5  Relay_3=IO6  Relay_4=IO7
//       Relay_5=IO3  Relay_6=IO2  Relay_7=IO0  Relay_8=IO1
//   XL9535-K8V5 relay board (0x20..0x27) — identity, Relay_N = P0.(N-1), active-high
//     (bench-confirmed 2026-11-07 on an XL9535-K8V5 @0x20, tasks.md 1.4).
//   Relay_v2 TCA9554 relay board (0x20..0x27) — active-high, bench-verified 2026-12-17;
//     ⚠ relays 5..8 differ from the PCA9557 table:
//       Relay_1=IO4  Relay_2=IO5  Relay_3=IO6  Relay_4=IO7
//       Relay_5=IO0  Relay_6=IO1  Relay_7=IO2  Relay_8=IO3
// Compile-time checks (RelayController.cpp): the sets are disjoint and cover all eight
// relays, all three tables are permutations, and the mapped masks are disjoint and OR to
// 0xFF on EVERY board; begin() repeats the mask check at runtime.
//
// AZTEC BUGGY assignment (this branch). The quad bike's assignment — ignition on the
// paralleled pair Relay_1+Relay_2, starter Relay_3, light Relay_4, front-wheel lock on
// Relay_5+Relay_6, headlight washer Relay_8, spare Relay_7 — lives on master; the aztec
// harness is wired differently. Every function is a SET (not a single relay), so the aztec
// lock — three relays switched together — needs no driver change.
// Resulting masks — PCA9557 / XL9535 / TCA9554 (Relay_v2): ignition 0x10 / 0x01 / 0x10,
// starter 0x20 / 0x02 / 0x20, front light 0x40 / 0x04 / 0x40, lock 0x8C / 0x38 / 0x83,
// headlight washer 0x02 / 0x80 / 0x08, reserved 0x01 / 0x40 / 0x04.
#define RELAY_SET_IGNITION     RELAY_N(1)  // Relay_1 (PCA9557 IO4, X4 / XL9535 P0.0) — ignition/ECU line (single relay)
#define RELAY_SET_STARTER      RELAY_N(2)  // Relay_2 (PCA9557 IO5, X5 / XL9535 P0.1) — starter solenoid
#define RELAY_SET_FRONT_LIGHT  RELAY_N(3)  // Relay_3 (PCA9557 IO6, X6 / XL9535 P0.2) — front light
// Lock ("блокування"): Relay_4, Relay_5 and Relay_6 are wired to the buggy's three locks
// and are switched TOGETHER as one function — the existing wheel-lock function (web
// `set_wheel_lock`, GCS lock command MAV_CMD_USER_2, EFI bit0; MAVLink servo channel 7
// until 1.5.33, no RC channel since 1.5.34).
//   ⚠ On the PCA9557 board these are IO7 / IO3 / IO2 (X7 / X8 / X9) — NOT IO3..IO5; on the
//     Relay_v2 TCA9554 board IO7 / IO0 / IO1 (0x83).
#define RELAY_SET_WHEEL_LOCK   (RELAY_N(4) | RELAY_N(5) | RELAY_N(6))  // PCA9557 IO7|IO3|IO2 = 0x8C, X7/X8/X9 / XL9535 P0.3..P0.5 = 0x38
#define RELAY_SET_WASHER       RELAY_N(8)  // Relay_8 (PCA9557 IO1, X11 / XL9535 P0.7) — headlight washer pump, timed pulse (both vehicles)
// Relay_7 is spare: outside the web relay test (below) a reserved relay is never set by
// the driver — every port write leaves that bit 0. Connectors X4..X11 here are the
// PCA9557 RELAY BOARD's connectors, not the main board's X4/X5 Hall headers.
// Relay_7 stays unused — faulty on some boards (likely PCA9557 IO0 = the chip's only
// open-drain output; not verified).
#define RELAY_SET_RESERVED     RELAY_N(7)  // Relay_7 — spare

// Web relay test (bench wiring check). Any of the eight relays can be toggled from the
// web UI, but ONLY while the ignition is OFF and no real function relay is energized;
// the per-relay number -> port bit lookup is the active board's table (RelayController::
// relayIoMask()). A test relay is the only way a reserved relay is ever energized. Every test
// bit auto-releases after RELAY_TEST_TIMEOUT_MS; the starter relay (Relay_2) is capped
// much shorter so a test cannot crank the engine for long.
#define RELAY_TEST_TIMEOUT_MS      30000UL  // ms a test relay stays on before auto-off
#define RELAY_TEST_STARTER_MAX_MS  2000UL   // ms cap for a Relay_2 (starter) test

// The lock function is FITTED on the aztec buggy (RELAY_SET_WHEEL_LOCK above, Relay_4..6).
// The web `set_wheel_lock` command and the GCS lock command (MAV_CMD_USER_2) drive it, the
// EFI_DIGITAL_FLAG_WHEEL_LOCK telemetry bit reports it; no RC channel drives it since 1.5.34.
// The relay test refuses an ON while it is engaged, and a LOCK command drops every test relay.
// 0 = no relay behind the function (RelayController then rejects a LOCK and reports
// released + not fitted); RELAY_SET_WHEEL_LOCK is then ignored, so Relay_4..6 must go back
// into RELAY_SET_RESERVED and the aztec mask static_asserts in RelayController.cpp updated —
// the compile-time checks fail until both are done.
#define RELAY_WHEEL_LOCK_FITTED 1           // 1 = Relay_4 + Relay_5 + Relay_6 drive the lock

// Expander timing / fault policy
#define BOARD_INPUT_POLL_MS        25    // ms between opto-input polls
#define BOARD_INPUT_STALE_MS       250   // ms without a good read before the snapshot is invalid
#define BOARD_INPUT_RECOVER_MS     1000  // ms between re-init attempts while faulted
#define RELAY_WRITE_RETRIES        3     // pin read-back verification retries per port write
#define RELAY_RECOVER_MS           1000  // ms between relay-port re-inits (initPort + shadow write) while faulted

// Relay board selection (persisted; read once in RelayController::begin(), applied at boot).
// uint8: 0 = auto (default, also for an absent or out-of-range value), 1 = pca9557, 2 = xl9535,
// 3 = tca9554 (Relay_v2, since 1.6.9; older firmware reads 3 as out of range → auto, not rewritten).
#define RELAY_BOARD_NVS_NS         "relay"
#define RELAY_BOARD_NVS_KEY        "board"

// Headlight washer ("омивач фар", Relay_8, change add-headlight-washer-relay). One wash =
// Relay_8 on for the pulse length, then RelayController releases it by itself. Only with
// the ignition on (ACC / IGNITION) and never during an engine start. Both settings are
// per vehicle in NVS namespace "washer", owned by VehicleController:
//   pulse_ms — uint16 ms, 2000..20000, missing = 3000;
//   fitted   — bool, missing = false (washer off until the operator enables it).
// The pulse literals MUST match include/WasherLaw.h (static_assert in RelayController.cpp).
#define WASHER_PULSE_MS_MIN        2000   // ms
#define WASHER_PULSE_MS_MAX        20000  // ms
#define WASHER_PULSE_MS_DEFAULT    3000   // ms
#define WASHER_NVS_NAMESPACE       "washer"
#define WASHER_PULSE_NVS_KEY       "pulse_ms"  // uint16, ms
#define WASHER_FITTED_NVS_KEY      "fitted"    // bool

// ============================================================================
// 12 V BATTERY SENSE (X10 / GPIO9 — aztec: no Buck-Boost board fitted)
// ============================================================================
// The 12 V lead-acid battery (+) is wired straight to X10 pin 3 → on-board 200K/24K
// divider → GPIO9 (PIN_ADC_24V, ADC1, ADC_11db). Pure math in include/BatteryVoltage.h.
// It is the source of the "ECU/module voltage" telemetry (the Delphi MT05 never answers
// OBD PID 0x42). Warning only — nothing is ever switched off on a low battery.
#define BAT12_SAMPLE_INTERVAL_MS   500    // ms between battery voltage samples
#define BAT12_ADC_SAMPLE_COUNT     8      // readings averaged per sample (ADC1 is noisy)
#define BAT12_DIVIDER_RATIO        9.33f  // 200K/24K divider: V = Vadc × 224/24
#define BAT12_PRESENT_MIN_V        5.0f   // V raw - below this nothing is wired to X10 (bat_v_valid=false)
#define BAT12_LOW_V                11.8f  // V - low warning set below this (lead-acid ≈ 30 % SoC at rest)
#define BAT12_LOW_CLEAR_V          12.1f  // V - low warning cleared only above this (hysteresis)
#define BAT12_CRANK_HOLDOFF_MS     2000   // ms after the starter relay releases during which low is suppressed
#define BAT12_CAL_MIN              0.80f  // accepted user calibration factor range
#define BAT12_CAL_MAX              1.20f
#define BAT12_CAL_MEASURED_MIN_V   8.0f   // V - accepted multimeter reading for cal_bat_v
#define BAT12_CAL_MEASURED_MAX_V   16.0f  // V
#define BAT12_CAL_NVS_NS           "bat12" // NVS namespace (owned by VehicleController)
#define BAT12_CAL_NVS_KEY          "cal"   // float factor; absent / invalid → 1.0

// Cranking Parameters
#define CRANKING_TIMEOUT           5000  // ms - maximum cranking duration per start attempt; the starter is released earlier as soon as engineRpm ≥ ENGINE_RUNNING_RPM_THRESHOLD (2026-11-06: 2 s was too short); default; per vehicle from the web (NVS crank/max_ms)
#define ACC_PRECRANK_DWELL_MS      3000  // ms - ignition/ECU line (Relay_1+Relay_2) must be powered this long before the starter (Relay_3) engages; default; per vehicle from the web (NVS crank/dwell_ms)
// Pre-crank dwell range accepted from the web / NVS (change add-precrank-dwell-setting).
// 1 s keeps a minimum ECU wake-up; 8 s is well beyond any fuel-pump prime we know of and
// keeps a mistyped value from turning the RC switch into "nothing happens".
// The literals MUST match include/CrankLaw.h.
#define CRANK_DWELL_MS_MIN         1000  // ms
#define CRANK_DWELL_MS_MAX         8000  // ms
#define CRANK_NVS_NAMESPACE        "crank"     // owned by VehicleController
#define CRANK_DWELL_NVS_KEY        "dwell_ms"  // uint16, ms
// Starter time limit range accepted from the web / NVS (change add-crank-time-limit-setting).
// 2 s was the old fixed cap and too short for a cold start (raised to 5 s in 1.5.22);
// 10 s is the owner's ceiling (starter heat, battery, a running engine cranked to the
// limit when the RPM reads low). The literals MUST match include/CrankLaw.h.
#define CRANK_MAX_MS_MIN           2000  // ms
#define CRANK_MAX_MS_MAX           10000 // ms
#define CRANK_MAX_NVS_KEY          "max_ms"    // uint16, ms
// 800 on aztec (change add-tacho-rpm-input): above the starter's cranking speed (≈250–400 RPM)
// and safely BELOW the ≈1500 RPM warm idle, so an idling engine always counts as running
// (MAVLink gear gate, crank interlock, starter cut-off). The quad (master) keeps 1500.
#define ENGINE_RUNNING_RPM_THRESHOLD 800   // RPM - engine considered running at or above this

// ----------------------------------------------------------------------------
// ECU TACHO INPUT (PIN_TACHO, aztec) — NVS namespace "tacho", key "ppr"
// ----------------------------------------------------------------------------
// Both-edge (CHANGE) IRAM ISR with microsecond timestamps; RPM from the MEDIAN of the last
// TACHO_MEDIAN_PERIODS periods between accepted RISING edges (fw 1.5.10). fw 1.5.11: a rising edge
// is accepted only when the LOW before it and the HIGH after it each last >= TACHO_MIN_LEVEL_US
// (pulse-width validation; replaces the 1.5.10 lock window, which locked onto a doubled period
// and then rejected true edges). Accepted rises closer than TACHO_MIN_PERIOD_US are still dropped.
// Pure math in include/TachoLaw.h (test/test_tacho).
#define TACHO_TIMEOUT_MS        500      // ms without an accepted edge -> 0 Hz / 0 RPM, buffer cleared
#define TACHO_MEDIAN_PERIODS    8        // periods in the median (ring buffer holds one more edge)
// The ECU TACHO is a ≈50 % duty square wave: below 3000 RPM at 2 ppr (100 Hz) high and low each
// last >= 5 ms (≈10.7 ms at a 1400 RPM idle, 2 ppr). 2 ms rejects bounce / ringing on the slow
// opto falling edge (board RC ≈0.25 ms) and ignition spikes. Ceiling: 250 Hz at 50 % duty
// (7500 RPM at 2 ppr, 3750 RPM at 4 ppr).
#define TACHO_MIN_LEVEL_US      2000     // µs - minimum LOW before and HIGH after an accepted rising edge
#define TACHO_MIN_PERIOD_US     1500     // µs - sanity floor between accepted rises (667 Hz = ppr 4 @ 10 000 RPM)
#define TACHO_DIAG_WINDOW_MS    1000     // ms - rolling window for the min/max period and edges/s diagnostics
#define TACHO_MAX_RPM           10000    // RPM above this is implausible and discarded
#define TACHO_PPR_DEFAULT       1.0f     // pulses per revolution when nothing is stored
#define TACHO_CAL_REF_MIN_RPM   300.0f   // accepted reference RPM for cal_tacho_ppr
#define TACHO_CAL_REF_MAX_RPM   8000.0f
#define TACHO_CAL_TOLERANCE     0.25f    // |raw - snapped| must be <= 25 % of snapped
#define TACHO_NVS_NS            "tacho"  // NVS namespace (owned by TachoSensor)
#define TACHO_NVS_KEY           "ppr"    // float, one of {0.5, 1, 2, 3, 4}; absent = default + not calibrated

// ----------------------------------------------------------------------------
// ENGINE HOUR METER ("мотогодини") — NVS namespace "engine", key "hours_s"
// ----------------------------------------------------------------------------
// Deliberately NOT ENGINE_RUNNING_RPM_THRESHOLD (800 on aztec). That one is a gear-change /
// crank-interlock SAFETY threshold, chosen to sit between cranking speed and the ≈1500 RPM
// idle; it is tuned for a different purpose, so the hour meter keeps its own lower floor
// and counts every second the crank turns. The floor rests on a physical argument: a starter cranks at
// ~200-300 RPM and a petrol engine idles at 800-1500, so anything above ~300 means
// the crank is turning under its own power or under the starter — both are running
// time. Below it, "ignition on, engine stopped" (CAN valid, rpm 0) counts nothing.
#define ENGINE_HOURS_MIN_RPM          300    // RPM - at or above this the crank is turning

// Single-update cap. The main loop is cooperative and non-blocking, so a delta of
// even 200 ms is already unusual; 5 s is an order of magnitude above anything the
// loop legitimately does. A longer delta is a symptom (a stall, a long flash
// operation, a debugger halt), not attested running time, and is DISCARDED whole —
// at most this much real running time is lost per stall event.
#define ENGINE_HOURS_MAX_DELTA_MS     5000   // ms - a longer single update adds nothing

// Hour-meter persistence interval, in ACCUMULATED seconds of growth (not wall clock:
// a parked vehicle with the controller powered writes nothing). Plus one write on every
// ignition-OFF transition and on fail-safe entry, which makes a normal shutdown lossless
// and bounds a power-cut loss to 10 minutes. The budget: NVS is wear-levelled and
// log-structured, so ~126 writes of the one uint64 key fill a 4096-byte page and cost
// one erase — 6 writes per engine-hour means ≈480 erases over 10 000 engine hours,
// ≈0.48 % of the flash's ~100 000-cycle endurance. A quad engine is rebuilt long before.
#define ENGINE_HOURS_NVS_WRITE_INTERVAL_S  600ULL  // s of accumulated growth between NVS writes

// ============================================================================
// MAVLINK / COMMAND CHANNEL CONFIGURATION
// ============================================================================

// Servo-output channel assignments (SERVO_OUTPUT_RAW servoN_raw indices, 1-16).
// Mirrors the function map previously used for S-bus. ArduPilot SERVOn_FUNCTION
// outputs must align with these indices.
// Only steering and throttle/brake come from SERVO_OUTPUT_RAW (since 1.6.4, change
// add-rc-channels-remote-buttons). Servo channels 3-8 are unused: their raw values are decoded
// and shown on the web page but drive nothing (3 / 4 / 6 were gear / ignition / light up to
// 1.6.3; 7 was the lock, Relay_4+5+6, up to 1.5.33). Gear / ignition / arm / light come from the
// remote buttons and switches in RC_CHANNELS (RcChannelConfig below) and from the GCS commands.
struct ServoChannelConfig {
    static constexpr uint8_t STEERING = 1;      // Steering (-100% to +100%)
    static constexpr uint8_t THROTTLE = 2;      // Throttle/Brake combined (above center=throttle, below=brake)
};

// Remote button / switch channels (RC_CHANNELS chanN_raw, 1-18, RAW µs — never clamped).
// Pulse remote = HotRC DS-650 through the PPM encoder (6 channels): momentary buttons on CH3-CH6,
// one action per confirmed press (toggle). Level remote = RadioMaster TX12 over ELRS/CRSF
// (16 channels): switch levels on CH9 / CH10 / CH12, an action only on a confirmed change.
// CH11 on the TX12 is the arm switch of the AUTOPILOT (RC11_OPTION=153) and is NOT read here.
// The decisions live in include/RcRemoteLaw.h.
struct RcChannelConfig {
    static constexpr uint8_t PULSE_GEAR     = 3;   // DS-650 gear toggle (L <-> R; N -> L, H -> R)
    static constexpr uint8_t PULSE_IGNITION = 4;   // DS-650 ignition toggle (OFF/ACC -> ON with auto-crank, ON -> OFF)
    static constexpr uint8_t PULSE_ARM      = 5;   // DS-650 arm / disarm toggle (COMMAND_LONG 400 from the ESP32)
    static constexpr uint8_t PULSE_LIGHT    = 6;   // DS-650 headlight toggle
    static constexpr uint8_t LEVEL_GEAR     = 9;   // TX12 3-position gear switch (L / N / R)
    static constexpr uint8_t LEVEL_IGNITION = 10;  // TX12 3-position ignition switch (OFF / ACC / ON)
    static constexpr uint8_t LEVEL_LIGHT    = 12;  // TX12 headlight switch
    // CH11 is the TX12 arm switch of the autopilot (RC11_OPTION=153): never acted on here. It is
    // only SHOWN on the web page (since 1.6.5, ArduPilot aux-switch convention: > 1800 µs on,
    // < 1200 µs off, between = middle).
    static constexpr uint8_t LEVEL_ARM_SHOWN = 11;  // display only (web telemetry rc_ch[6])
};

// Web telemetry `rc_ch` (since 1.6.5, change update-remote-status-card): raw RC_CHANNELS µs of the
// seven function channels plus CH11, in this order — 0 = absent (outside RC_CHANNEL_VALID_MIN_US ..
// _MAX_US, incl. never received). The page decodes them with mirrored thresholds (data/index.html
// RCX_* constants). Changing the order or the length breaks the page.
#define RC_TELEMETRY_CHANNEL_COUNT 8

// RC_CHANNELS (#65) — second inbound stream, buttons / switches only (never steering / throttle,
// never the input source or the fail-safe). Requested with SET_MESSAGE_INTERVAL next to the
// SERVO_OUTPUT_RAW request, re-requested every MAVLINK_STREAM_REREQUEST_MS while its own rate is
// below RC_CHANNELS_MIN_RATE_HZ. Stale after RC_CHANNELS_TIMEOUT_MS: buttons and switches inert.
#define MAVLINK_RC_CHANNELS_RATE_HZ   25     // requested RC_CHANNELS rate (Hz) — 40 000 µs interval
#define RC_CHANNELS_TIMEOUT_MS        500    // ms without an accepted RC_CHANNELS → not fresh
#define RC_CHANNELS_MIN_RATE_HZ       10.0f  // re-request while the measured RC_CHANNELS rate is below this

// Active remote from RC_CHANNELS.chancount: 0 → none, 1 .. (this − 1) → pulse remote (DS-650,
// 6 channels), ≥ this → level remote (TX12, 16 channels). Bench task 8.1 checks the real counts.
#define RC_REMOTE_LEVEL_MIN_CHANCOUNT 9

// Pulse-remote buttons: pressed above the threshold (DS-650 reads 2000 µs pressed, 1000 µs at
// rest); a level must repeat for RC_BUTTON_CONFIRM_SAMPLES consecutive fresh samples to count.
// Level-remote switches: a new position must repeat for RC_SWITCH_CONFIRM_SAMPLES samples
// (filters the middle position a 3-position switch passes on its way L <-> R). Bench task 8.6.
#define RC_BUTTON_THRESHOLD_US        1520
#define RC_BUTTON_CONFIRM_SAMPLES     2
#define RC_SWITCH_CONFIRM_SAMPLES     2

// Outbound autopilot command (MAV_CMD_COMPONENT_ARM_DISARM from the pulse remote's CH5) with
// COMMAND_ACK tracking (include/AutopilotCommandLaw.h): no ACK within the timeout → resend, at
// most MAX_ATTEMPTS sends in total; IN_PROGRESS keeps it waiting for at most IN_PROGRESS_MAX_MS.
#define MAVLINK_AP_CMD_ACK_TIMEOUT_MS      500
#define MAVLINK_AP_CMD_MAX_ATTEMPTS        3
#define MAVLINK_AP_CMD_IN_PROGRESS_MAX_MS  3000

// MAVLink transport / link parameters
#define MAVLINK_SERVO_OUTPUT_RATE_HZ  25     // Requested SERVO_OUTPUT_RAW stream rate
#define MAVLINK_STREAM_REREQUEST_MS   3000   // ms between SET_MESSAGE_INTERVAL retries until the stream is healthy
#define MAVLINK_STREAM_MIN_RATE_HZ    10.0f  // re-request the stream while command rate is below this
#define MAVLINK_CMD_TIMEOUT_MS        500    // ms without a command frame before fail-safe
#define MAVLINK_HEARTBEAT_TIMEOUT_MS  3000   // ms without an autopilot heartbeat before link is "down"
#define MAVLINK_HEARTBEAT_TX_MS       1000   // ms between outbound HEARTBEAT messages (1 Hz)
#define MAVLINK_REPORT_TX_MS          200    // ms between outbound engine/state reports (5 Hz)
#define MAVLINK_STEER_SLOW_TX_MS      1000   // ms between the SLOW steering-VESC named floats
                                             // (VESC_TEMP, VESC_OK) — 1 Hz. The other three
                                             // (STEER_POS, STEER_A, VESC_V) ride the
                                             // MAVLINK_REPORT_TX_MS tick at 5 Hz
#define MAVLINK_STATUSTEXT_MIN_MS     250    // ms minimum spacing between STATUSTEXT messages

// Autopilot parameter subscription (READ-ONLY — the firmware never sends PARAM_SET).
// TWO parameters are subscribed, both read-only, through ONE shared mechanism (one poll, one
// PARAM_VALUE handler, one set of value-hygiene rules — see MavlinkInterface's param table):
//   SPEED_MAX        (m/s) — the ONLY operator-set source of the max-speed limiter ceiling (the
//                            effective limit is min(SPEED_MAX, GEAR_SPEED_CEILING_* of the gear)).
//   MOT_SPD_SCA_BASE (m/s) — the FALLBACK source of the steering speed-scaling base; the
//                            ESP32's own NVS value (steer_sca_base) takes priority over it.
// Both an unsolicited PARAM_VALUE and a periodic PARAM_REQUEST_READ are honored: ArduPilot's
// broadcast-on-set behaviour is version- and routing-dependent, so the POLL is the change
// detector and the broadcast only makes it sooner.
#define MAVLINK_PARAM_SPEED_MAX_ID    "SPEED_MAX"  // ArduPilot cruise-speed ceiling (m/s); 0 = "no limit"
#define MAVLINK_PARAM_SPEED_MAX_MS    30.0f  // m/s — ArduPilot's own range bound; above this → rejected
#define MAVLINK_PARAM_SPD_SCA_BASE_ID "MOT_SPD_SCA_BASE"  // ArduPilot steering speed-scaling base (m/s); 0 = "no scaling"
#define MAVLINK_PARAM_SPD_SCA_BASE_MAX 10.0f // m/s — ArduPilot's own range bound for that parameter
#define MAVLINK_PARAM_POLL_MS         5000   // ms between PARAM_REQUEST_READ polls (never stops)
#define MAVLINK_PARAM_FIRST_DELAY_MS  1000   // ms after the autopilot is learned before the first request
#define MAVLINK_PARAM_STALE_MS        16000  // ms without a PARAM_VALUE before the value is unusable (~3 polls)
#define MAVLINK_PARAM_EPSILON_MS      0.005f // m/s — smaller differences are "unchanged" (never compare floats with ==)

// Inbound COMMAND_LONG handling. Two commands are implemented: a trip reset, carried as
// MAV_CMD_USER_1 with a magic param1 so that a stray, replayed or mis-scripted MAV_CMD_USER_1
// cannot silently destroy the operator's trip reading, and the GCS vehicle commands below.
#define MAVLINK_CMD_TRIP_RESET_MAGIC  1.0f   // param1 magic for MAV_CMD_USER_1 (trip reset)
#define MAVLINK_CMD_PARAM_EPSILON     0.01f  // param1/param2 match tolerance (never compare floats with ==)

// GCS vehicle commands: MAV_CMD_USER_2 (31011) to 1/25, control-protocol version 1
// (change add-gcs-vehicle-commands). param1 = function, param2 = value, param3..7 ignored:
//   0 query (0 caps, 1 firmware version, 2 hardware version)
//   1 gear (R -1, N 0, H 1, L 2)        caps bit0 R/N/L, bit1 H
//   2 ignition (OFF 0, ACC 1, ON 2)     caps bit2
//   3 headlight (OFF 0, ON 1)           caps bit3
//   4 diff lock (OFF 0, ON 1)           caps bit4
//   5 handbrake (OFF 0, ON 1)           caps bit5 — aztec only, never on the quad bike
//   6 headlight washer (stop 0, wash 1) caps bit6 — only while the washer fitted switch is on
// TEMPORARILY_REJECTED reasons in result_param2: 1 engine not running, 2 speed > 1.4 m/s,
// 3 fail-safe / not under MAVLink control, 4 speed > 3 km/h (handbrake apply), 5 ignition
// not on / engine start in progress (headlight washer). The decisions
// live in include/VehicleCommandLaw.h (its literals mirror these).
#define VCMD_PROTOCOL_VERSION     1
#define VCMD_CAPS_TX_MS           10000  // ms between QB_CAPS NAMED_VALUE_INT broadcasts
#define VCMD_CAP_GEARS_RNL        0x01
#define VCMD_CAP_GEAR_H           0x02
#define VCMD_CAP_IGNITION         0x04
#define VCMD_CAP_LIGHT            0x08
#define VCMD_CAP_LOCK             0x10
#define VCMD_CAP_HANDBRAKE        0x20
#define VCMD_CAP_WASHER           0x40   // runtime: set only while the washer fitted switch is on
// RC_CHANNELS values (raw µs) outside this band — incl. 0 and UINT16_MAX = "no RC input" — are
// "absent": never a position, no change of state. Equal to the outer edges of the gear and
// ignition bands below (static_assert'ed in src/MavlinkInterface.cpp).
#define RC_CHANNEL_VALID_MIN_US   880
#define RC_CHANNEL_VALID_MAX_US   2160

// Body-frame wheel odometry (VISION_POSITION_DELTA — wheel speed into the autopilot's EKF3).
// The delta is measured along the vehicle's OWN longitudinal axis, so no heading is needed and
// nothing inbound is subscribed: EKF3 rotates it with its own attitude. VISION_SPEED_ESTIMATE
// (earth-frame) was falsified on the 2026-08-21 bench — see
// openspec/changes/add-extnav-velocity/design.md.
#define MAVLINK_VISO_ENABLED           1     // compile-time switch; runtime switch is the autopilot's VISO_TYPE
#define MAVLINK_VISO_CONFIDENCE        100.0f  // 0-100 quality → EKF3 velErr = EK3_VIS_VERR_MIN..MAX; 100 picks
                                             // the MIN end (0.1 m/s default), well under the 1.0 aiding gate
#define MAVLINK_VISO_MAX_DT_US         1000000 // µs: a longer gap since the last send is treated as a break —
                                             // re-baseline (skip one interval) rather than integrate a stale dt
#define MAVLINK_VISO_NEUTRAL_ZERO_MS   0.14f // m/s — in NEUTRAL only readings below this are sent (as a
                                             // zero-motion update); above it the direction sign is
                                             // unrecoverable → stay silent

// ESP32 MAVLink identity (distinct component on the vehicle's system)
#define MAVLINK_SYSTEM_ID             1      // Same system as the autopilot
#define MAVLINK_COMPONENT_ID          25     // MAV_COMP_ID_USER1 (peripheral component)

// Command channel value range (microseconds) — SERVO_OUTPUT_RAW carries µs directly
#define RC_US_MIN     1100   // Minimum command microseconds
#define RC_US_MAX     1900   // Maximum command microseconds
#define RC_US_CENTER  1500   // Center point (split between throttle and brake)

// Deadband Configuration
#define RC_STEERING_DEADBAND  2.0f   // % center deadband for steering
#define RC_THROTTLE_DEADBAND  2.0f   // % idle deadband for throttle

// Level-remote (TX12) switch bands, decoded from the RAW RC_CHANNELS value (not from
// SERVO_OUTPUT_RAW since 1.6.4). Identical on every vehicle; RC never selects H.
// Gear Selection Ranges (in microseconds) - 3-position switch: L/N/R (RC_CHANNELS CH9)
// Full span 880-2160 divided into three equal ~427µs bands, LOW at low PWM
#define RC_GEAR_LOW_MIN       880
#define RC_GEAR_LOW_MAX       1306
#define RC_GEAR_NEUTRAL_MIN   1307
#define RC_GEAR_NEUTRAL_MAX   1733
#define RC_GEAR_REVERSE_MIN   1734
#define RC_GEAR_REVERSE_MAX   2160

// Ignition State Ranges (in microseconds) - 3-position switch: OFF/ACC/IGNITION (RC_CHANNELS CH10)
// Note: a change to IGNITION triggers cranking (auto-stops when engine starts)
#define RC_IGNITION_OFF_MIN   880
#define RC_IGNITION_OFF_MAX   1200
#define RC_IGNITION_ACC_MIN   1201
#define RC_IGNITION_ACC_MAX   1520
#define RC_IGNITION_ON_MIN    1521
#define RC_IGNITION_ON_MAX    2160

// Front Light Threshold (in microseconds) — RC_CHANNELS CH12
#define RC_FRONT_LIGHT_THRESHOLD 1520  // >1520 = ON, <=1520 = OFF

// Digital output states reported back to the GCS as a bitmask carried in
// EFI_STATUS.pt_compensation (float). MUST stay in sync with the MP plugin decode.
// bits 2–3 = buggy parking brake (never reused; always 0 on the quad bike);
// bit5+ reserved for future digital outputs.
#define EFI_DIGITAL_FLAG_WHEEL_LOCK  0x01  // bit0 — lock engaged (aztec: Relay_4+5+6 energized)
#define EFI_DIGITAL_FLAG_FRONT_LIGHT 0x02  // bit1 — front light on
#define EFI_DIGITAL_FLAG_PARK_BRAKE  0x04  // bit2 — parking brake APPLIED (aztec)
#define EFI_DIGITAL_FLAG_PARK_BRAKE_UNSETTLED 0x08  // bit3 — parking brake APPLYING / RELEASING / UNKNOWN; bits 2+3 clear = RELEASED
#define EFI_DIGITAL_FLAG_WASHER      0x10  // bit4 — headlight washer pulse running (both vehicles)

// ============================================================================
// SERVO CONFIGURATION
// ============================================================================

// Servo PWM Parameters
#define SERVO_PWM_FREQ        50     // Hz (20ms period)

// Steering Actuator Parameters
// Position feedback: Bosch LWS steering-angle sensor 0 265 005 486 (PSA 9650236180)
// mounted DIRECTLY on the steering shaft, read over the shared MCP2515 CAN bus
// (frame 0x305, DLC 6, 100 Hz; decoder include/Lws305.h, health src/LwsSensor.cpp).
// It is absolute over several turns (measured range ≈ ±600°, beyond which it LATCHES
// fault code 9 until its 12 V — the ignition key — is power-cycled) and stores its own zero.
//  - SIGN: on a normal mount the sensor's angle is positive = LEFT (counter-clockwise) and
//    the firmware position is pos = −angle; on a mirrored mount (NVS flag `inv` = true) it is
//    pos = +angle. Either way positive = RIGHT, like IMotorDriver::setSpeed() and steering_pct.
//    The flag is inferred at limit capture (include/SteerSensorDir.h), never set by hand.
//  - UNITS: every steering position, limit, tolerance and gain below is in 0.1° of
//    steering-shaft angle (int32).
//  - CENTER = the sensor's own stored zero (angle 0.0), set with the web "Set sensor zero"
//    (0x7C0 [05 00], ~100 ms, [53 30] — see CANController). There is no centre capture.
//  - NVS namespace "steering" (shared with steer_sca_base — NEVER clear() it), layout v4:
//    cal_ver (=4), lim_l, lim_r (0.1°, firmware sign), inv (bool, true = mirrored). v3 limits
//    are kept with inv = false. Older keys (v2 fc_raw/cc_raw/fl_pos/cl_raw/fr_pos/cr_raw,
//    v1 c_ang/l_ang/r_ang) are removed one by one on first boot -> recalibration required.
//    Calibrated = both limits stored and valid.
//  - Percent commands need a healthy sensor + both limits; jog/nudge only need the VESC link
//    (sensorless open loop is allowed, with no stall backstop).
// The values marked bench-tune were converted from AS5600 counts (1 count ≈ 0.88 × 0.1°).
#define STEER_POSITION_TOLERANCE  4     // 0.1° (0.4°) - aztec keeps 0.4° (the rack coasts; master/quad uses 0.2°);
                                        //      park window: driving stops (coast, the worm holds) within this;
                                        //      measured 2026-11-05 on the quad: coast after cut ≈ 0, with 1.0° goto 0 stopped 0.2–0.6° short
#define STEER_RESTART_TOLERANCE   10    // 0.1° (1.0°) - a parked loop drives again only beyond this (stop hysteresis);
                                        //      measured 2026-11-05 on the quad: no overshoot / no restarts from ±9.3°, 3.0° blocked small moves
#define STEER_MOVE_TIMEOUT        7500  // ms - max time continuously behind the target by more than STEER_RESTART_TOLERANCE
                                        //      (re-armed whenever within it) — bench-check a full lock-to-lock move
#define STEER_STALL_THRESHOLD     5     // 0.1° (0.5°) - progress below this over STEER_STALL_TIMEOUT = stall — bench-tune
#define STEER_STALL_TIMEOUT       500   // ms - time without position change = stall
#define STEER_CAL_MIN_SPAN        200   // 0.1° (20.0°) - min |limit| from the sensor zero accepted at capture, also the min |angle| that may toggle the sensor direction — bench-tune
#define STEER_BOOT_CENTER_TIMEOUT_MS  5000  // ms - a pending boot centering (waits for sensor + VESC link) is dropped after this

// Bosch LWS sensor health, range guard and zero-set
#define STEER_LWS_TIMEOUT_MS      100   // ms - no ACCEPTED 0x305 frame for this long = fault "timeout" (frames every 10 ms)
#define STEER_LWS_RECOVER_FRAMES  5     // consecutive good frames (≈50 ms) before the sensor is healthy again
#define STEER_LWS_SAFE_RANGE      5500  // 0.1° (550.0°) - closed-loop (percent) targets are clamped to ±this and
                                        // stopped driving outward beyond it, keeping clear of the ~600° latch.
                                        // NOT applied to jog/nudge/limit captures (operator's decision)
#define STEER_LWS_ZERO_GAP_MS     100   // ms - pause between 0x7C0 [05 00] and [53 30] (non-blocking)
#define STEER_LWS_ZERO_CONFIRM_MS 1000  // ms - after [53 30], wait this long for OK=1 fault=0 cal=1 |angle| ≤ tolerance
#define STEER_LWS_ZERO_TOLERANCE  10    // 0.1° (1.0°) - |angle| accepted as "zero confirmed"

// Proportional PWM control (include/SteerPositionLaw.h):
//   duty = clamp(max(|error| * STEER_KP, floor) + boost, floor, MAX), signed toward the target;
// floor = STEER_PWM_MIN_DUTY (break-away) from rest / after a reversal until 0.3° of progress
// (STEER_BOOST_MIN_PROGRESS), then STEER_PWM_TRACK_MIN_DUTY while tracking. The anti-stall boost
// adds on top of the floor (never hidden under it). Measured 2026-11-05 on the quad (USB diag,
// goto ±10): at a tracking floor of 70 a 10° move had 5–6 stop/go plateaus (17–27 A standing,
// 2.0–2.5 s per move), each broke free at duty 89–107; parked 0.3–0.4° short at a 0.4° window.
#define STEER_KP                  1.15f // PWM duty (0-255) per 0.1° of error (saturates at ≈22°) — bench-tune
// aztec (rack steering) measured 2026-11-06: break-away L 18 / R 14, 40×50 ms = 0.3°, 100×100 = 5.6°
// (50×50 = 0.65°, 70×80 = 2.4°). The quad values below (80 / 70 / 100×100 / 120) were 2–3× too strong:
// centring from ±10° overshot 0.7–1.2° past zero (≈44°/s approach at TRACK_MIN 70) and a restart floor
// of 80 gave a ±1.1° limit cycle. Park window 0.4° / restart 1.0° / STEER_KP unchanged; at KP 1.15 the
// P term exceeds the 30 floor only beyond ≈2.6° of error. STEER_PWM_MAX_DUTY 255 kept (large moves only).
#define STEER_PWM_MIN_DUTY        30    // aztec (was 80 on the quad); break-away floor: overcomes the worm's static friction (measured 2026-11-05 on the quad:
                                        // sustained break-away L 46–50 / R 42–44, 140 was ~3× too high);
                                        // used from rest until 0.3° of progress; also the rate-mode, jog and nudge floor
#define STEER_PWM_TRACK_MIN_DUTY  30    // aztec (was 70 on the quad); floor while driving after break-away; must exceed the worm's running friction
                                        // (measured 2026-11-05 on the quad: break-away 42–50, coast after cut ≈ 0)
#define STEER_PWM_MAX_DUTY        255   // full speed for large errors
static_assert(STEER_PWM_MIN_DUTY >= STEER_PWM_TRACK_MIN_DUTY, "break-away floor must not be below the tracking floor");

// Anti-stall boost: steering load rises toward the locks; when commanded motion
// makes no progress, duty escalates above the P term until movement resumes.
// (Bench: closed-loop stalled ~72 counts short of the left lock at MIN duty.)
#define STEER_BOOST_CHECK_MS      100   // ms - progress check period
#define STEER_BOOST_MIN_PROGRESS  3     // 0.1° (0.3°) per check period considered "moving" — bench-tune
#define STEER_BOOST_STEP          30    // duty added per check when stalled (on top of the floor)
#define STEER_BOOST_DECAY         30    // duty removed per check when moving inside STEER_BOOST_HOLD_ERR (never below 0): fast shed inside 2° (10 let a held +30 reach centre: 0.7° overshoot, 2026-11-06)
// Boost hold band: while the wheel moves and |error| > this, the boost is held (no decay); a stalled
// check still adds STEER_BOOST_STEP anywhere. Measured 2026-11-06 on the loaded quad (~200 kg, dry
// steering, floors 70–100): outward 10° moves stalled at 35–44 A 2–3 times — +30 broke the wheel
// free, the −10/100 ms decay removed it within ≈300 ms and it stalled again (duty 103–150).
#define STEER_BOOST_HOLD_ERR      20    // 0.1° (2.0°) - bench-tune

// Calibration jog (momentary open-loop drive from the web UI)
#define STEER_JOG_DUTY            50    // aztec (was 120 on the quad); PWM duty while jogging (default when the UI sends no speed; measured 2026-11-05 on the quad:
                                        // break-away 42–50, so 120 is a controllable jog)
#define STEER_JOG_TIMEOUT_MS      500   // ms - auto-stop if the jog command is not refreshed
#define STEER_NUDGE_DUTY          40    // aztec (was 100; 40×50 ms ≈ 0.3° on the buggy); PWM duty for a precision nudge pulse (measured 2026-11-05 on the quad: ≤ 100 × 70 ms does nothing)
#define STEER_NUDGE_MS            50    // aztec (was 100 on the quad); ms - nudge pulse length (measured 2026-11-05 on the quad: 100 duty × 100 ms = 0.4–0.6° per tap)

// Sensorless rate mode (aztec, include/SteerRate.h): with the LWS unhealthy, the source MAVLink
// and the autopilot in MANUAL/unknown, the stick is a rotation-rate command. It adds NO tunable:
// it reuses RC_STEERING_DEADBAND (stop zone), STEER_PWM_MIN_DUTY / STEER_PWM_MAX_DUTY (duty =
// MIN + (MAX − MIN)·d²) and STEER_JOG_TIMEOUT_MS (stop without a fresh SERVO_OUTPUT_RAW).

// Continuous tracking + stall latch (MAVLink streams steering at ~25 Hz). While the loop is
// driving or parked, every percent command only replaces the target: the move timer, the stall
// window, the progress baseline, the boost and break-away are reset only by a start from rest
// (idle → driving, or parked → driving beyond STEER_RESTART_TOLERANCE). The stall window also
// restarts (boost → 0) on a drive-direction flip; the move timer is re-armed while the error is
// within STEER_RESTART_TOLERANCE. The stall latch is checked only on a command from idle.
#define STEER_STALL_COOLDOWN_MS   700   // ms — same-direction moves refused after a stall; opposite direction always allowed

// Park correction (include/SteerParkLaw.h, change add-steering-park-correction): a parking that
// ended between STEER_PARK_TRIGGER_TOL (0.4°) and STEER_RESTART_TOLERANCE (1.0°) off target is
// finished with a ladder of short open-loop pulses (setSpeed(dir × duty) then stop(), no
// STEER_PWM_MIN_DUTY floor), escalating only when the wheel did not move. Measured 2026-11-05 on
// the quad (USB steering diagnostics): sustained break-away L 46–50 / R 42–44, coast after the cut
// ≈ 0 (self-locking 1:40 worm), ≤ 100 × 70 ms moves nothing at standstill, 100 × 100 ms moves
// 0.4–0.6°, a closed-loop goto stops 0.2–0.4° short. Rolling tyres need less, hence rung 1 below
// the standstill threshold.
// Compile-time only (NOT web settings): these five decide WHEN the firmware moves the wheel by
// itself and how a move is judged. A short settle, a small gap or a move threshold below the
// sensor's 0.1° resolution gives pulses while driving or a buzzing wheel, which only the USB
// diagnostics can show — change them only with a reflash after a diagnostics run.
#define STEER_PARK_TRIGGER_TOL    4     // 0.1° (0.4°) — no correction within max(this, done tolerance); separate from the
                                        //      0.2° park window STEER_POSITION_TOLERANCE (fix-steering-jerk-and-centre-undershoot D5)
#define STEER_PARK_SETTLE_MS      1000  // ms — parked with a stable target this long before the first pulse
#define STEER_PARK_TARGET_STABLE  3     // 0.1° (0.3°) — a target move beyond this cancels and restarts the settle clock
#define STEER_PARK_PULSE_GAP_MS   500   // ms — wait after a pulse's end before its result is judged
#define STEER_PARK_MOVE_MIN       1     // 0.1° (0.1°) — smaller position change = "did not move" (escalate)
// Web settings (NVS "steering", owned by SteeringController): defaults and bounds
#define STEER_PARK_ENABLED_DEFAULT     true
// aztec (rack steering, bench-verified on the buggy 2026-11-06): 40×50 / 40×60 / 50×60, measured
// 0.3° / 0.55° / 1.0° per pulse (40×40 ≈ 0.1°, barely moves the rack). Non-decreasing in both duty
// and ms, as the ladder requires. Quad: 70×80 / 85×90 / 100×100, which gives 2.4–5.6° per pulse on
// the buggy. Applies to a fresh NVS only; saved web values win.
#define STEER_PARK_DUTY1_DEFAULT       40    // rung 1 duty (0-255); = STEER_PARK_DUTY_MIN
#define STEER_PARK_DUTY2_DEFAULT       40
#define STEER_PARK_DUTY3_DEFAULT       50
#define STEER_PARK_MS1_DEFAULT         50    // rung 1 length, ms
#define STEER_PARK_MS2_DEFAULT         60
#define STEER_PARK_MS3_DEFAULT         60
#define STEER_PARK_DONE_TOL_DEFAULT    2     // 0.1° (0.2°) — a correction ends within this
#define STEER_PARK_MAX_PULSES_DEFAULT  5     // pulses per parking (a done does not refill the budget)
#define STEER_PARK_DUTY_MIN            40
#define STEER_PARK_DUTY_MAX            150
#define STEER_PARK_MS_MIN              40    // ms
#define STEER_PARK_MS_MAX              200   // ms
#define STEER_PARK_DONE_TOL_MIN        1     // 0.1° (0.1°)
#define STEER_PARK_DONE_TOL_MAX        5     // 0.1° (0.5°)
#define STEER_PARK_MAX_PULSES_MIN      1
#define STEER_PARK_MAX_PULSES_MAX      10
// NVS keys in the EXISTING "steering" namespace (beside lim_l / lim_r / inv / cal_ver /
// steer_sca_base). Never clear() it; the v4 migration and eraseLimits() leave these keys alone.
#define STEER_PARK_EN_NVS_KEY     "park_en"    // bool
#define STEER_PARK_D1_NVS_KEY     "park_d1"    // uint8 duty, rung 1..3
#define STEER_PARK_D2_NVS_KEY     "park_d2"
#define STEER_PARK_D3_NVS_KEY     "park_d3"
#define STEER_PARK_T1_NVS_KEY     "park_t1"    // uint16 ms, rung 1..3
#define STEER_PARK_T2_NVS_KEY     "park_t2"
#define STEER_PARK_T3_NVS_KEY     "park_t3"
#define STEER_PARK_TOL_NVS_KEY    "park_tol"   // int32, 0.1°
#define STEER_PARK_MAX_NVS_KEY    "park_max"   // uint8

// VESC steering driver telemetry monitor + failsafe
// (Over-current is left to the VESC itself: Motor Current Max clamp, Absolute Max
//  Current fault — surfaced here as a fault code — and MOSFET temperature limiting.
//  Mechanical jams are caught by the steering-angle stall detector, STEER_STALL_TIMEOUT,
//  while the sensor is healthy; sensorless jog relies on the VESC current clamp + fault stop.)
#define STEER_VESC_TELEM_MS         300   // ms — COMM_GET_VALUES poll period (~3 Hz)
#define STEER_VESC_COMM_TIMEOUT_MS  1000  // ms — no valid GET_VALUES reply for this long -> driver fault (stop, reject moves)
#define VESC_RX_GAP_MS              5     // ms — byte gap that ends an incomplete frame (VescRxParser resync)
#define VESC_LINK_DOWN_SNAP_MS      10000 // ms — journal `VESC W link_down_snap` period while the link is down
// Steering VESC input voltage below this = "low" (telemetry steer_vin_low → web "Увага" warning only,
// no control action). 21.5 V ≈ 3.58 V/cell on a 6s NMC pack, ≈ 3.07 V/cell on a 7s LiFePO4 pack —
// low but not yet harmful for either. Adjust per vehicle build.
#define STEER_VIN_LOW_V             21.5f // V

// ----------------------------------------------------------------------------
// STEERING DIAGNOSTICS (USB serial) — include/SteerDiag.h, include/SteerDiagLaw.h,
// host script tools/steer_diag.py (change add-steering-serial-diagnostics).
// Line commands on the USB-CDC `Serial` console only (never UART0 / UART2). While
// `diag on` the console owns the steering: external commands are refused.
// ----------------------------------------------------------------------------
#define STEER_DIAG_LINE_MAX          96     // bytes — longest accepted command line (longer lines are dropped)
#define STEER_DIAG_LOG_MS            20     // ms — D-line period (50 Hz) while an experiment runs
#define STEER_DIAG_KEEPALIVE_MS        100    // ms — `K` line period inside the keepalive window (HWCDC stuck-TX workaround)
#define STEER_DIAG_KEEPALIVE_WINDOW_MS 30000  // ms — keepalive while diag on and this long after the last command line
#define STEER_DIAG_REFRESH_MS        100    // ms — open-loop duty re-sent to the VESC at least this often
#define STEER_DIAG_VESC_TELEM_MS     50     // ms — COMM_GET_VALUES period while diag is on (normal: STEER_VESC_TELEM_MS)
#define STEER_DIAG_IDLE_TIMEOUT_MS   60000  // ms — automatic `diag off` (motor stopped) without any command line
#define STEER_DIAG_HOST_LOST_MS      500    // ms — `(bool)Serial` false this long (after it was true once since diag on) = USB host lost
#define STEER_DIAG_MAX_SPEED_KMH     0.5f   // km/h — diag on / experiments refused, running ones aborted, above this
#define STEER_DIAG_LIMIT_MARGIN      20     // 0.1° (2.0°) — abort when driving to within this of a captured limit
#define STEER_DIAG_MOVE_POS          5      // 0.1° (0.5°) — ramp: |angle − start| at which the wheel counts as moving
#define STEER_DIAG_MOVE_RATE         5      // °/s — ramp: LWS rate (toward the drive) at which the wheel counts as moving
#define STEER_DIAG_SETTLE_MS         600    // ms — logging after the duty is cut (coast) / after the loop stops (goto)
#define STEER_DIAG_RAMP_TIMEOUT_MS   15000  // ms — ramp hard timeout
#define STEER_DIAG_RAMP_MAXHOLD_MS   1000   // ms — ramp ends "no_move" after this long at its max duty without movement
#define STEER_DIAG_GOTO_TIMEOUT_MS   12000  // ms — goto hard timeout (longer than STEER_MOVE_TIMEOUT)
#define STEER_DIAG_PULSE_MAX_MS      1000   // ms — longest `pulse`
#define STEER_DIAG_HOLD_MAX_MS       1500   // ms — longest `hold`
#define STEER_DIAG_GOTO_MAX_DEG      60.0f  // °  — |goto| target bound (the targets are also clamped to the limits)

// Throttle Servo Parameters
#define THROTTLE_SERVO_MIN_US    800   // Minimum servo pulse width (µs) — mechanical range floor / slider bound
#define THROTTLE_SERVO_MAX_US    2200  // Maximum servo pulse width (µs) — mechanical range ceiling / slider bound
// Throttle calibration: 0..100% maps linearly from idle_us to full_us (either order: full_us < idle_us
// on a mirrored servo mount, e.g. the aztec buggy 2200 -> 800). These endpoints are runtime-editable
// via the web calibration flow and persisted in NVS ("throttle" namespace); the values below are
// only the defaults used on first boot / when stored values are missing or invalid.
#define THROTTLE_DEFAULT_IDLE_US 901   // idle pulse width (previously 13° over the 800–2200µs range)
#define THROTTLE_DEFAULT_FULL_US 1344  // full-throttle pulse width (previously 70° over the 800–2200µs range)
#define THROTTLE_MIN_SPAN_US     100   // minimum accepted |full_us - idle_us| separation (full may be below idle on a mirrored servo)
// Throttle OPENING rate limit (optional; include/ThrottleSlewLaw.h, applied in
// ThrottleController::setThrottlePercent). Closing is never rate-limited. 0 = limit off (the plain
// instant throttle) is the default on every vehicle since 1.5.31: the quad stall that motivated the
// limit (1.5.16) turned out to be engine overheating, not the snap from idle. A softer opening can
// still be set per vehicle from the web (NVS "throttle"/open_slew; a stored value survives updates).
// Range: the engine needs ≈0.5–1 s from idle before it can take load, so a 1–2 s idle→full ramp
// is the useful window; 30 %/s (3.3 s) is the slowest still drivable.
#define THROTTLE_OPEN_SLEW_DEFAULT_PCT_S 0.0f    // %/s - 0 = off by default; 60 %/s (idle→full 1.67 s) is an example opening rate; the limit is optional
#define THROTTLE_OPEN_SLEW_MIN_PCT_S     30.0f   // %/s - lowest accepted non-zero rate (3.3 s to full)
#define THROTTLE_OPEN_SLEW_MAX_PCT_S     100.0f  // %/s - highest accepted rate (1 s to full)
#define THROTTLE_OPEN_SLEW_NVS_KEY       "open_slew"  // NVS "throttle" namespace, float %/s (owned by ThrottleController)
#define THROTTLE_OPEN_SLEW_MAX_DT_S      0.1f    // s - cap on the elapsed time per write, so a silent path never steps open

// ============================================================================
// BTS7960 MOTOR DRIVER CONFIGURATION
// ============================================================================

// Motor PWM Parameters
#define MOTOR_PWM_FREQ        10000  // Hz (10kHz to avoid audible noise)

// Motor Speed Limits (for safety)
#define MOTOR_MAX_FORWARD     255    // Maximum forward speed
#define MOTOR_MAX_REVERSE     -255   // Maximum reverse speed

// ============================================================================
// TRANSMISSION SYSTEM CONFIGURATION
// ============================================================================

// Transmission Servo Parameters (GXservo HS-1005SGT 150KG, 180° range, 500–2500 µs capable).
// 800–2200 µs below is the verified working range on this servo — do not widen it.
// ⚠ Supply limit 16.8 V — the servo must never be fed from the 24V boost rail.
#define LEDC_CH_TRANS_SERVO                 2
#define TRANS_SERVO_MIN_US                  800
#define TRANS_SERVO_MAX_US                  2200
#define TRANS_SERVO_MS_PER_PCT              35      // ms per 1% travel — conservative for the HS-1005SGT, bench-tunable
#define TRANS_SERVO_SETTLE_MIN_MS           300     // minimum settle time for short moves
#define TRANS_GEAR_OVERSHOOT_R_PCT          4.5f
#define TRANS_GEAR_OVERSHOOT_N_PCT          1.0f
#define TRANS_GEAR_OVERSHOOT_L_PCT          5.0f
#define TRANS_GEAR_OVERSHOOT_H_PCT          5.0f

#define TRANS_OVERSHOOT_DWELL_MS            2000    // ms - overshoot dwell TIMEOUT: ends earlier on sensor confirmation, else gear assumed engaged
#define TRANS_SEQUENCE_STEP_DWELL_MS        1000    // ms - inter-step pause TIMEOUT: ends earlier when the sensor confirms the completed step
#define TRANS_DWELL_CONFIRM_MS              200     // ms - sensor must read the expected gear continuously this long to end a dwell / pause early (300–400 if the linkage bounces)

// Default gear positions (percent: 0.0 = 800µs, 100.0 = 2200µs)
#define TRANS_GEAR_DEFAULT_REVERSE_PCT      40.0f
#define TRANS_GEAR_DEFAULT_NEUTRAL_PCT      48.0f
#define TRANS_GEAR_DEFAULT_LOW_PCT          68.0f
#define TRANS_GEAR_DEFAULT_HIGH_PCT         58.0f

// Safety limits
#define TRANS_UNKNOWN_GEAR_THROTTLE_MAX     (float)8.5   // % - max throttle when physical gear UNKNOWN
#define TRANS_GEAR_CHECK_INTERVAL           500        // ms - physical gear verification period
#define TRANS_GEAR_READ_INTERVAL_MS         100        // ms - GPIO debounce cache for getPhysicalGear()
#define TRANS_GEAR_READ_RETRY_COUNT         3          // extra snapshot reads while the gear code is UNKNOWN and the servo is idle
#define TRANS_RESYNC_CONFIRM_CHECKS         2          // consecutive idle checks with the same sensor gear != target before adopting it
#define TRANS_INIT_SETTLE_MS                1500       // ms - init-step overshoot move from an unknown servo position (max 20 % + 1 % overshoot ≈ 0.75 s at 35 ms/%, doubled)

// ============================================================================
// SERVICE BRAKE — Bosch iBooster Gen2 on CAN (aztec, change replace-aztec-brake-with-ibooster)
// ============================================================================
// Pure law in include/IboosterLaw.h (IB_LAW_* literals, checked against these by static_assert in
// src/IboosterBrake.cpp); frames in include/IboosterProto.h. Bench figures: Arduino/iBooster-TEST
// README «Що виміряно на стенді» (22–23.11.2026, one dry unit).
#define IB_SLOT_MS                 10      // ms - our 0x38B / 0x38C / 0x38D period (unit releases ~130-180 ms after frames stop under a request)
#define IB_SILENT_MS               500     // ms - ignition OFF + no unit frame this long = ASLEEP, frames stop (nobody may ACK)
#define IB_STATUS_STALE_MS         250     // ms - 0x39D older than this = not fresh -> LOST (six 40 ms frames)
#define IB_ROD_HOLD_MS             100     // ms - rod sample older than this: flow 0 (hold), never P on an old rod
#define IB_START_TIMEOUT_MS        20000   // ms - STARTING this long = start_timeout (bench: reboot -> ready ~12 s)
#define IB_NO_UNIT_MS              20000   // ms - LOST this long = no_unit
#define IB_FAULT_PERSIST_MS        20000   // ms - FAULT this long = fault_latched (longer than the ~12 s self-reboot)
#define IB_ACCEPT_TIMEOUT_MS       1000    // ms - request set, internal state != 3 this long = unit_drop (bench 260-290 ms)
#define IB_CRANK_GRACE_MS          3000    // ms - LOST / FAULT starting within this after CRANKING: W crank=1
#define IB_CMD_STALE_MS            500     // ms - loop command older than this = stale (target held, flagged)
#define IB_GAP_WARN_MS             50      // ms - gap between two sent slots above this = tx_gap (50 / 100 ms harmless on the bench)
#define IB_STATUSTEXT_MIN_MS       5000    // ms - at most one brake STATUSTEXT per 5 s (latest state wins)
#define IB_ROD_KP                  250     // flow units per mm of rod error (bench P, ~1.95 ml/s per mm, no overshoot)
#define IB_ROD_DEADBAND_MM         0.05f   // mm - |error| inside -> flow 0 (bench deadband 3 raw = 0.047 mm)
#define IB_REACHED_TOL_MM          0.2f    // mm - "reached" tolerance (park-brake hand-over)
#define IB_STALL_MM                0.05f   // mm - "reached" by stall: less progress than this ...
#define IB_STALL_MS                300     // ms - ... over this long with a positive flow (pressure stops the rod)
#define IB_RELEASE_HANDOFF_MM      1.0f    // mm - RELEASING clears the request here (unit returns 1 mm at ~4.7 mm/s itself)
#define IB_RELEASE_TIMEOUT_MS      3000    // ms - release timeout FLOOR; the timeout is 1 s + 2 x the nominal return from the entry rod at the release rate
#define IB_RELEASE_MAX_MS          30000   // ms - release hard cap; past the timeout the request is cleared only if the rod stopped coming down (0.1 mm / 1 s)
#define IB_ARM_MM                  0.3f    // mm - stall / pRunout "reached" only after the rod moved this far in the BRAKING episode (the ~2 mm take-up moves only the actuator)
#define IB_NO_MOVE_MS              3000    // ms - accepted, pushing, rod never moved IB_ARM_MM: no_move (take-up at 1 ml/s ~1 s)
#define IB_ROD_CEIL_MM             16.0f   // mm - hard rod-target ceiling (stroke stop 16.62-16.64 mm, dry unit)
#define IB_RX_TRUST_MS             25      // ms - a frame drained more than this after the last slot may have waited in the chip (stall): not used as fresh
// A checksum-valid 0x39D rod outside -1..40 mm (IboosterLaw.h ibRodPlausible) is discarded and counted as bad.

// Settings (Calibration card "🛑 Гальмо (iBooster)", NVS "brake", owned by IboosterBrake).
// Defaults: owner decision 2026-11-23 (16 mm = the full external-request stroke, 8 ml/s each way).
#define BRAKE_NVS_NAMESPACE        "brake"
#define BRAKE_MAX_MM10_NVS_KEY     "max_mm10"      // uint8, 0.1 mm
#define BRAKE_APPLY_NVS_KEY        "apply_mlps"    // uint8, ml/s
#define BRAKE_RELEASE_NVS_KEY      "release_mlps"  // uint8, ml/s
#define BRAKE_MAX_MM10_MIN         20      // 2.0 mm
#define BRAKE_MAX_MM10_MAX         160     // 16.0 mm (= IB_ROD_CEIL_MM)
#define BRAKE_MAX_MM10_DEFAULT     160     // 16.0 mm
#define BRAKE_RATE_MIN_MLPS        1       // ml/s
#define BRAKE_RATE_MAX_MLPS        40      // ml/s = the unit's usable flow 0x9200 / 0x6A00 (~80 mm/s)
#define BRAKE_RATE_DEFAULT_MLPS    8       // ml/s (~15-16 mm/s)
// Keys of the removed X7 actuator (travel time / hold drive): removed once at boot, never read
#define BRAKE_OLD_TRAVEL_NVS_KEY   "travel_ms"
#define BRAKE_OLD_HOLD_NVS_KEY     "hold_pwm"

// ============================================================================
// PARKING BRAKE (aztec, X7) — change add-aztec-parking-brake
// ============================================================================
// Timed runs at full duty; law in include/ParkBrakeLaw.h (keep its literals in sync — checked by
// static_assert in src/ParkBrakeController.cpp). Owned by ParkBrakeController; the speed interlock,
// the drive-away release and the throttle hold are VehicleController's policy.
#define PARK_BRAKE_DRIVE_DUTY             255     // PWM (0-255) during a run — full drive, no hold afterwards
#define PARK_BRAKE_TRAVEL_MS_DEFAULT      2000    // ms — owner's estimate, replace with the bench measurement
#define PARK_BRAKE_TRAVEL_MS_MIN          1000    // ms
#define PARK_BRAKE_TRAVEL_MS_MAX          5000    // ms
#define PARK_BRAKE_TRAVEL_MARGIN_MS       500     // ms added to every run (the limit switch cuts the motor at the end)
#define PARK_BRAKE_REVERSE_DWELL_MS       200     // ms at zero duty before a reversal
// Throttle release point: during a RELEASING run the operator throttle in gear is held at idle for
// this share of travel_ms (from the start of the release drive), then passes through the slew.
#define PARK_BRAKE_THR_PASS_PCT_DEFAULT   50      // %
#define PARK_BRAKE_THR_PASS_PCT_MIN       20      // % (below is not offered: owner rejected "no hold")
#define PARK_BRAKE_THR_PASS_PCT_MAX       100     // % (100 = hold until the run ends, margin included)
#define PARK_BRAKE_APPLY_MAX_SPEED_MS     0.833f  // m/s (3 km/h) — APPLY refused above this (hall sensor)
#define PARK_BRAKE_DRIVE_AWAY_THROTTLE_PCT 10.0f  // % — a rising operator demand above this releases (L/H/R, ignition on)
#define PARK_BRAKE_NVS_NAMESPACE          "pbrake"
#define PARK_BRAKE_STATE_NVS_KEY          "state"      // uint8: 0 unknown, 1 released, 2 applied, 3 applying, 4 releasing
#define PARK_BRAKE_TRAVEL_NVS_KEY         "travel_ms"  // uint16, ms
#define PARK_BRAKE_THR_PASS_NVS_KEY       "thr_pass"   // uint8, % of travel_ms
#define PARK_BRAKE_INVERT_NVS_KEY         "invert"     // uint8 0/1

// ============================================================================
// VEHICLE SPEED SENSOR (12V toothed-ring pickup, PCNT on PIN_SPEED_SENSOR)
// ============================================================================

// Sampling / signal conditioning
#define SPEED_SAMPLE_INTERVAL_MS      200    // ms between PCNT samples (5 Hz, matches telemetry)
// No edges for this long => the reported speed decays to 0 m/s. With the measured
// calibration one pulse at ~1 km/h takes only ~0.10 s (28.8 mm/pulse ÷ 278 mm/s), so
// 2 s keeps a wide margin: it only trips on a genuinely stopped or disconnected sensor,
// never on a crawling vehicle.
#define SPEED_STALE_TIMEOUT_MS        2000   // ms
// PCNT hardware glitch filter. Highest expected pulse rate with the measured calibration
// is ≈960 Hz at 100 km/h (period ~1.04 ms), so a 1 µs filter rejects harness noise while
// consuming <0.2% of the shortest half-period. Hardware ceiling is ~12.7 µs (1023 APB cycles).
#define SPEED_GLITCH_FILTER_NS        1000   // ns
// PCNT counter limits. The hardware zeroes the counter at these watch points and the
// unit accumulates the overflow itself (accum_count), so update() polls a running total.
#define SPEED_PCNT_HIGH_LIMIT         10000
#define SPEED_PCNT_LOW_LIMIT          (-1)
#define SPEED_MAX_PULSES_PER_SAMPLE   20000  // pulses per sample above which the reading is a counter glitch, not motion

// Odometer / trip persistence interval (NVS namespace "speed", keys "odo_mm" / "trip_mm").
// The counters are flushed every kilometre of odometer growth, plus once on every ignition-OFF
// transition. That bounds the loss from a power cut to one kilometre while keeping the write
// budget negligible: NVS is wear-levelled and log-structured, so ~63 writes of the two uint64
// keys fill a 4096-byte page and cost one erase — ≈160 erases over 10 000 km, ≈0.16 % of the
// flash's ~100 000-cycle endurance.
#define ODO_NVS_WRITE_INTERVAL_MM     1000000ULL  // mm (1 km) of ODO growth between NVS writes

// Calibration defaults (NVS namespace "speed", keys "ppr" / "circ_mm"): the aztec's
// calibration as supplied by the owner, both settable at runtime from the web UI
// (speed_cal_ppr / speed_cal_circ) — no reflash needed to change them. The same namespace also
// holds the speed-limiter floor `thr_floor` (SPEED_LIMIT_FLOOR_NVS_KEY), owned and written by
// VehicleController, not SpeedSensor — never clear() the namespace.
// (The quad bike's were 70 pulses/rev on a 70-tooth ring and 1990 mm, i.e. 28.4 mm/pulse;
// the aztec's are 138 mm/pulse, ≈4.9× coarser.)
#define SPEED_DEFAULT_PULSES_PER_REV       15      // pulses per wheel revolution (aztec, owner-supplied)
#define SPEED_DEFAULT_WHEEL_CIRCUMFERENCE_MM 2070.0f  // mm wheel circumference (aztec, owner-supplied)

// Accepted calibration ranges (web command validation)
#define SPEED_PPR_MIN                 1
#define SPEED_PPR_MAX                 1000
#define SPEED_CIRC_MIN_MM             100.0f
#define SPEED_CIRC_MAX_MM             10000.0f

// Health heuristic: the fingerprint of a mid-motion wire fault is pulses ceasing
// faster than the vehicle could physically have stopped. If the last observed speed
// would need more than the stale timeout to bleed off at this deceleration, the
// silence is implausible and the reading is latched suspicious (isValid() false)
// until pulses resume. A normal stop decelerates through the samples instead.
#define SPEED_MAX_PLAUSIBLE_DECEL_MS2    2.2f   // m/s² (≈8 km/h per second)

// Maximum-speed throttle limiter. The operator-set ceiling has exactly ONE source: the autopilot's
// SPEED_MAX parameter (m/s), held in RAM only. There is no local ceiling, no ceiling NVS key and no
// master switch (the persisted floor below shapes HOW the limit is enforced, it never imposes one).
// On top of it sits the FIXED per-gear ceiling below (buggy, since 1.5.32): the effective limit is
// min(usable SPEED_MAX, ceiling of the expected gear), a zero / absent side contributing nothing
// (include/SpeedLimiterLaw.h speedLimitEffective()). The limiter is always armed; "no usable
// SPEED_MAX" (link down, stale, never received) or SPEED_MAX = 0 means no OPERATOR limit, exactly
// as ArduPilot itself reads a zero, and only N / UNKNOWN with no usable SPEED_MAX means NO LIMITING.
#define SPEED_LIMIT_WARN_MS           5000   // ms between "limiter armed but speed invalid" warnings
                                             // (only while the effective limit's source is SPEED_MAX)

// Fixed per-gear maximum-speed ceiling (change add-gear-speed-ceiling, decisions D1–D8). Firmware
// constants only: no web field, no NVS key, no MAVLink parameter — the operator cannot switch them
// off. L tops out at ≈57 km/h at full engine RPM, H is faster. The gear is the transmission's
// EXPECTED (target) gear, the same one the N/UNKNOWN throttle clip trusts. N and UNKNOWN have no
// ceiling (the throttle there is already clipped to TRANS_UNKNOWN_GEAR_THROTTLE_MAX). Enforced by
// the existing limiter law, so with no valid wheel-speed reading it does not act (fail open).
#define GEAR_SPEED_CEILING_LOW_MS      (45.0f / MS_TO_KMH)  // m/s - L: 45 km/h = 12.5 m/s
#define GEAR_SPEED_CEILING_HIGH_MS     (75.0f / MS_TO_KMH)  // m/s - H: 75 km/h ≈ 20.83 m/s
#define GEAR_SPEED_CEILING_REVERSE_MS  (20.0f / MS_TO_KMH)  // m/s - R: 20 km/h ≈ 5.56 m/s

// Proportional taper + integral trim. Authority is withdrawn GRADUALLY as the limit is approached
// rather than in one step at the limit: a step lurches a heavy vehicle, invites hunting around the
// threshold, and does both exactly where it hurts most — mid-corner. The pure law lives in
// include/SpeedLimiterLaw.h (host-tested by test/test_speed_limiter).
//  - The taper band is proportional to the limit: band = clamp(0.20 × L, 0.5, 1.4) m/s, so a low
//    limit withdraws authority close to the limit, not from half of it.
//  - The ceiling is taper + an integral trim, clamped to [floor, 100]: above the limit the trim
//    keeps closing the throttle; below it, while the limiter binds, the trim gives back exactly the
//    authority that holds the limit — no proportional droop, whatever the engine, CVT or grade.
//  - The floor defaults to 0 % = the CALIBRATED IDLE position (ThrottleController::percentToUs(0)),
//    persisted per vehicle (0–20 %). That is not a hard cut: the ceiling only reaches the floor
//    through the taper, the trim and the ceiling slew, never as a step.
//  - The ceiling slew (both directions) is also persisted per vehicle (10–200 %/s, default 80 %/s:
//    100 → 0 takes ≥ 1.25 s); lower = gentler closing and return of the throttle. It caps the
//    trim's fall as well (inside the law), so a gentler slew also slows how fast it can close.
#define SPEED_LIMIT_TAPER_FRACTION     0.20f  // band = 0.20 × limit — the limiter takes the last fifth
#define SPEED_LIMIT_TAPER_MIN_MS       0.5f   // m/s - ≈3.5 speed quanta (0.142 m/s); narrower hunts
#define SPEED_LIMIT_TAPER_MAX_MS       1.4f   // m/s (≈5 km/h) - the old fixed band, proven at road limits
#define SPEED_LIMIT_FLOOR_DEFAULT_PCT  0.0f   // % - default floor = calibrated idle; below any holding throttle
#define SPEED_LIMIT_FLOOR_MIN_PCT      0.0f   // % - accepted floor range (web command / NVS validation)
#define SPEED_LIMIT_FLOOR_MAX_PCT      20.0f  // % - above this the floor itself becomes a hidden speed floor
#define SPEED_LIMIT_FLOOR_NVS_KEY      "thr_floor"  // NVS "speed" namespace, float % (owned by VehicleController)
#define SPEED_LIMIT_SLEW_DEFAULT_PCT_S 80.0f  // %/s - default max ceiling movement (both directions) — no servo snap.
                                              // Applied to the CEILING, not the demand: the driver's own
                                              // stick moves are never slowed by the limiter.
#define SPEED_LIMIT_SLEW_MIN_PCT_S     10.0f  // %/s - accepted slew range (web command / NVS validation)
#define SPEED_LIMIT_SLEW_MAX_PCT_S     200.0f // %/s - 100 → 0 in 0.5 s; faster is a step in all but name
#define SPEED_LIMIT_SLEW_NVS_KEY       "thr_slew"   // NVS "speed" namespace, float %/s (owned by VehicleController)
#define SPEED_LIMIT_TRIM_KI_PCT_S_PER_MS 30.0f // %/s per m/s - 1.4 m/s over takes the trim 100 → 0 in ≈2.4 s
#define SPEED_LIMIT_TRIM_RISE_PCT_S    10.0f  // %/s - trim recovery cap; far below the slew, never a surge
#define SPEED_LIMIT_BIND_MARGIN_PCT    1.0f   // % - demand within this of the ceiling = limiter binding
                                              // (the trim only rises while binding: anti-windup)
// Saturation indicator (web console only — no serial log line, no MAVLink message): the ceiling is
// at the floor yet the vehicle stays above the limit, i.e. the floor is too high or it is downhill.
#define SPEED_LIMIT_SAT_MARGIN_MS      0.3f   // m/s (≈1 km/h, ~2 speed quanta) above the limit to count
#define SPEED_LIMIT_SAT_HOLD_MS        2000   // ms the condition must hold before speed_limit_sat (entry debounce)
#define SPEED_LIMIT_SAT_UI_HOLD_MS     10000  // ms speed_limit_sat_held stays true after it clears (display hold)
#define SPEED_LIMIT_LOG_MIN_MS         1000   // ms hold-off between "speed limit" logs
#define SPEED_LIMIT_LOG_EPSILON_MS     0.015f // m/s (≈0.05 km/h) - smaller ceiling moves are not worth a log

// Speed governor (change add-speed-governor; switch default ON on both vehicles since 1.6.11 —
// buggy: change enable-aztec-speed-governor-by-default, quad bike: update-quad-speed-governor-defaults
// on master). With the switch ON and an
// effective speed limit L (the limiter's: SPEED_MAX here) the throttle input — RC channel 2 above
// centre or the web throttle — is a SPEED SETPOINT: stick 5..100 % → vMin..L (stick ≤ 5 % = stop,
// idle at once). A PI loop on the wheel-speed error computes the throttle; pure law in
// include/SpeedGovernorLaw.h (host-tested by test/test_speed_governor). Units: m/s, m/s², % per m/s
// (Kp), %/s per m/s (Ki), throttle 0–100 % (0 = calibrated idle). The governor never brakes, and
// while it is active the ceiling limiter stands down (no double limiting). Switch OFF, or no
// limit, = the throttle path exactly as before.
//  FAIL-OPEN RISK: an invalid speed reading (also from boot until the first wheel pulse) makes the
//  stick a direct throttle again — full stick = FULL THROTTLE, reached at thr_slew (≤ 1.25 s), with
//  a web banner and a GCS STATUSTEXT warning only. Accepted by the owner (decision 4, A10 variant A).
// Defaults (add-speed-governor design D13): the quad bike's plant is assumed K ≈ 0.46 m/s per % at
// 10 km/h, θ ≈ 0.6 s dead time, τ ≈ 3 s → Ku ≈ 18 % per m/s; its defaults (master / old-board)
// are Kp 3.0 / Ki 1.0 / acc 1.0 / dec 2.5 / take-over limit 10 % and are NOT changed here.
// aztec (buggy, 800 cc): the values below are the pilot's FIELD tuning, the only set validated on
// the Aztec (0 → 20 km/h in ≈ 2.5 s, holds 19–22 km/h at a 20 km/h limit, gear L), adopted as
// defaults by change add-governor-low-speed-direct-zone (design D12). They are not model-derived:
// the archived buggy plant model (K ≈ 1.4–2.8 m/s per %, Ku ≈ 3–6 % per m/s) predicts hunting at
// Kp 7.0, which the field does not show (re-fitting the model is a follow-up). Caveat: Kp 7.0,
// acc 3.0 and 40 % were tuned partly to compensate for the slow governed launch that the direct
// zone removes; Kp 7.0 turns one 0.69 m/s speed quantum into ≈ 4.8 % throttle, and acc / dec /
// take-over limit sit on a range end (valid: the ranges are inclusive). Re-tuning is a follow-up.
// The same values at every limit (no scheduling, D14). A default applies only while its NVS key is
// absent or invalid; a stored value is never replaced.
// Vehicle defaults: since 1.6.11 the switch is ON by default on BOTH vehicles (owner 2026-12-20),
// but each vehicle keeps its OWN gains (Kp / Ki / acc / dec / take-over limit). A master → aztec
// merge (forced through this block by the D12 guard below) must keep the buggy's gains here and
// take only what the two vehicles share — never the quad bike's numbers.
#define GOV_DEFAULTS_VEHICLE         2      // aztec (was 1 on the quad): the GOV_*_DEFAULT values below are the buggy's
#define GOV_ENABLED_DEFAULT          true   // absent key → governor ON (buggy since 1.6.11, as on the quad bike); a stored gov_en is kept
#define GOV_KP_DEFAULT               7.0f   // aztec field tuning (quad: 3.0); % per m/s
#define GOV_KP_MIN                   0.2f
#define GOV_KP_MAX                   10.0f
#define GOV_KI_DEFAULT               2.0f   // aztec field tuning (quad: 1.0); %/s per m/s (τI = Kp / Ki = 3.5 s)
#define GOV_KI_MIN                   0.0f
#define GOV_KI_MAX                   5.0f
#define GOV_ACC_DEFAULT_MS2          3.0f   // aztec field tuning (quad: 1.0); m/s² setpoint acceleration (10.8 km/h per s), range max
#define GOV_ACC_MIN_MS2              0.3f
#define GOV_ACC_MAX_MS2              3.0f
#define GOV_DEC_DEFAULT_MS2          0.5f   // aztec field tuning (quad: 2.5); m/s² setpoint deceleration (1.8 km/h per s), range min
#define GOV_DEC_MIN_MS2              0.5f
#define GOV_DEC_MAX_MS2              5.0f
#define GOV_LAUNCH_DEFAULT_PCT       40.0f  // aztec field tuning (quad: 10), range max; % take-over throttle limit
                                            // (formerly start throttle limit; NVS key gov_launch unchanged): the cap
                                            // on the integrator inherited at a take-over, and uMax while the wheels
                                            // do not turn
#define GOV_LAUNCH_MIN_PCT           1.0f
#define GOV_LAUNCH_MAX_PCT           40.0f
#define GOV_STICK_DEADBAND_PCT       5.0f   // % stick at or below = stop (above the RC 2 % dead-band)
#define GOV_MIN_SETPOINT_MS          1.4f   // m/s (≈5 km/h) lowest setpoint above the dead-band, ≤ 0.5 × L
#define GOV_STANDSTILL_MS            0.05f  // m/s reading below = wheels not turning → take-over throttle limit as uMax
#define GOV_MAX_GAP_MS               300    // ms without an evaluation → the next one re-primes (bumpless)
#define GOV_NOSPEED_WARN_DELAY_MS    2000   // ms stick above the dead-band in NOSPEED before the GCS warning
#define GOV_NOSPEED_WARN_REPEAT_MS   10000  // ms between repeats of the GCS no-speed warning
// Low-speed direct zone (change add-governor-low-speed-direct-zone, design D2–D5). In the governed
// conditions the stick is a DIRECT throttle (limiter path, capped at gov_dz_max) below the engage
// speed and the governor is ACTIVE at and above it. Thresholds as readings, in speed-sensor pulses
// per SPEED_SAMPLE_INTERVAL_MS window: with SPEED_DEFAULT_PULSES_PER_REV 15 and
// SPEED_DEFAULT_WHEEL_CIRCUMFERENCE_MM 2070 one pulse is 138 mm, so q = 0.69 m/s per pulse per
// 200 ms window, and a k-pulse reading is at most k × q (a longer, jittered window reads less).
//  engage 1.8 m/s : the first window with ≥ 3 pulses (2.07 nominal, ≥ 1.8 up to a 230 ms window);
//                   2 pulses read ≤ 1.38 and never engage.
//  release 1.0 m/s: windows with ≤ 1 pulse (≤ 0.69); 2 pulses read ≥ 1.0 up to a 276 ms window.
// Both sit BETWEEN quanta on purpose (design D3). They are fixed m/s values, not derived from the
// calibration: a changed SPEED_DEFAULT_* (or a web-set ppr / circumference) moves the quanta, and
// the web hint shows each threshold in pulses per 200 ms so the operator can check. The calibration
// enters only through the use-time clamp releaseEff ≤ engageEff − q (SpeedGovernorLaw.h
// govZoneThresholds(): engageEff = min(eng, 0.75 × L), releaseEff = max(0, min(rel, 0.75 × vMin,
// engageEff − q))). Engage 0 switches the zone off (the governor exactly as before the zone).
#define GOV_DZ_ENG_DEFAULT_MS        1.8f   // aztec; m/s (6.5 km/h) direct → governor
#define GOV_DZ_ENG_MIN_MS            0.5f   // m/s, accepted range 0 (zone off) or 0.5–4.0
#define GOV_DZ_ENG_MAX_MS            4.0f
#define GOV_DZ_REL_DEFAULT_MS        1.0f   // aztec; m/s (3.6 km/h) governor → direct (after the hold)
#define GOV_DZ_REL_MIN_MS            0.0f
#define GOV_DZ_REL_MAX_MS            3.0f
#define GOV_DZ_MAX_DEFAULT_PCT       100.0f // % direct-zone throttle ceiling (100 = the stick passes through)
#define GOV_DZ_MAX_MIN_PCT           5.0f
#define GOV_DZ_MAX_MAX_PCT           100.0f
#define GOV_DZ_RELEASE_HOLD_MS       600    // ms below releaseEff before ACTIVE → LOWSPEED (3 sample windows)
#define GOV_DZ_ENGAGE_MAX_FRAC       0.75f  // engageEff ≤ this × L (the governor keeps a band below the limit)
#define GOV_DZ_RELEASE_MAX_FRAC      0.75f  // releaseEff ≤ this × vMin (below the governor's lowest setpoint)
// NVS namespace "speed" (shared with SpeedSensor and the limiter — never clear()), owned by
// VehicleController.
#define GOV_ENABLED_NVS_KEY          "gov_en"      // bool
#define GOV_KP_NVS_KEY               "gov_kp"      // float, % per m/s
#define GOV_KI_NVS_KEY               "gov_ki"      // float, %/s per m/s
#define GOV_ACC_NVS_KEY              "gov_acc"     // float, m/s²
#define GOV_DEC_NVS_KEY              "gov_dec"     // float, m/s²
#define GOV_LAUNCH_NVS_KEY           "gov_launch"  // float, % (take-over throttle limit, formerly start throttle limit)
#define GOV_DZ_ENG_NVS_KEY           "gov_dz_eng"  // float, m/s (0 = zone off)
#define GOV_DZ_REL_NVS_KEY           "gov_dz_rel"  // float, m/s
#define GOV_DZ_MAX_NVS_KEY           "gov_dz_max"  // float, %

// Steering speed scaling. ArduPilot's own formula, scale = min(1, base / speed), moved to the
// ESP32 because the autopilot's speed silently falls back to raw GPS ground speed whenever EKF3
// has no velocity estimate — which on this vehicle is exactly when the ESP32's hall sensor has
// failed (observed 2026-09-24: parked, GPS 56 m/s, steering scaled to 0.018). Applies to the
// AUTOPILOT steering path only, in MANUAL only, and ANY fault resolves to scale = 1: no hold, no
// substitute speed, no minimum floor. A vehicle with full steering authority is the known-good
// state, so every one of those would be a way for a sensor fault to leave the driver unable to
// turn. Requires MANUAL_OPTIONS = 0 on the autopilot (an operator step — see MAVLINK_SETUP.md).
#define STEER_SCALE_SLEW_PER_S        2.0f   // scale units/s, both directions — a full 0 → 1 sweep in
                                             // 0.5 s: fast enough not to feel laggy, slow enough not
                                             // to snap the wheel. Applied to the SCALE, never to the
                                             // steering command (the driver's own moves pass at full rate)
#define STEER_SCALE_BASE_MAX_MS       10.0f  // m/s — matches MOT_SPD_SCA_BASE's range so a local value
                                             // and an autopilot value are interchangeable
#define STEER_SCALE_LOG_MIN_MS        1000   // ms hold-off between "steer scale" logs
#define STEER_SCALE_LOG_EPSILON       0.02f  // smaller scale moves are not worth a log
#define STEER_SCALE_WARN_MS           10000  // ms between "no base" / "speed invalid" warnings,
                                             // modelled on SPEED_LIMIT_WARN_MS
#define STEER_SCALE_TEST_SPEED_MS     60000  // ms before a bench set_test_speed override clears itself —
                                             // a fuse, so a bench setting can never become a driving one
#define STEER_SCALE_TEST_SPEED_MAX_MS 30.0f  // m/s — accepted range for the bench override
#define ROVER_CUSTOM_MODE_MANUAL      0      // ArduPilot Rover HEARTBEAT.custom_mode for MANUAL —
                                             // the ONLY mode in which the ESP32 scales steering

// NVS key for the locally stored speed-scaling base (m/s). It lives in the EXISTING "steering"
// namespace alongside the steering calibration (cal_ver / fc_raw / cc_raw / fl_pos / cl_raw /
// fr_pos / cr_raw — never clear() the namespace), because it is a property
// of the steering axis, not of the speed sensor. 0 or absent = "not set" → fall back to the
// autopilot's MOT_SPD_SCA_BASE, and to no scaling at all when that is unavailable too.
#define STEER_SCALE_BASE_NVS_KEY      "steer_sca_base"

// PRESENTATION ONLY. Every speed inside the firmware is m/s; this exists solely for the web JSON
// and human-readable debug strings, and must never appear in a control-path computation.
#define MS_TO_KMH                      3.6f
// (Also used, at compile time only, to write the fixed gear ceilings above in km/h.)

// Fixed gear ceilings (above): positive, and within the range a SPEED_MAX could take, so
// min(SPEED_MAX, ceiling) never meets a value the rest of the limiter has not been sized for.
static_assert(GEAR_SPEED_CEILING_LOW_MS > 0.0f && GEAR_SPEED_CEILING_LOW_MS <= MAVLINK_PARAM_SPEED_MAX_MS,
              "GEAR_SPEED_CEILING_LOW_MS must be > 0 and <= MAVLINK_PARAM_SPEED_MAX_MS");
static_assert(GEAR_SPEED_CEILING_HIGH_MS > 0.0f && GEAR_SPEED_CEILING_HIGH_MS <= MAVLINK_PARAM_SPEED_MAX_MS,
              "GEAR_SPEED_CEILING_HIGH_MS must be > 0 and <= MAVLINK_PARAM_SPEED_MAX_MS");
static_assert(GEAR_SPEED_CEILING_REVERSE_MS > 0.0f && GEAR_SPEED_CEILING_REVERSE_MS <= MAVLINK_PARAM_SPEED_MAX_MS,
              "GEAR_SPEED_CEILING_REVERSE_MS must be > 0 and <= MAVLINK_PARAM_SPEED_MAX_MS");

// ============================================================================
// SERIAL DEBUG
// ============================================================================

// The console is the ESP32-S3 native USB CDC device on the board's USB-C connector
// (build flag ARDUINO_USB_CDC_ON_BOOT=1). UART0 (GPIO43/44) is RESERVED (Prog header
// X1; R63/R64 to the CH9121T removed on the aztec board) and must never be reclaimed for a console.
// Baud is irrelevant for CDC but harmless; the firmware never waits for a host.
#define SERIAL_BAUD_RATE      115200 // Serial monitor baud rate (ignored by USB-CDC)
#define DEBUG_ENABLED         true   // Default debug output state (runtime-toggleable via Debug utility or web portal)

// Feature-specific debug flags (code-only control, persisted to NVS)
// Two-tier logging: Master debug (DEBUG_ENABLED) AND feature flag must both be ON
// Features: TRANSMISSION, CAN, MAVLINK, SERVO, BRAKE, RELAY, WEB, VEHICLE, TELEMETRY
// Enable programmatically: Debug::setFeatureEnabled(DebugFeature::TRANSMISSION, true)
// Or via NVS: preferences.putBool("feat_trans", true) in "debug" namespace
#define DEBUG_FEATURE_DEFAULT_STATE  false  // All features default to OFF

// ============================================================================
// WiFi ACCESS POINT CONFIGURATION
// ============================================================================

#define WIFI_AP_SSID          "QuadBike-Control"  // WiFi AP SSID base; "-XXXX" chip suffix (eFuse MAC) appended at boot
#define WIFI_AP_PASSWORD      ""                  // No password (open network)
#define WIFI_AP_CHANNEL       1                   // WiFi channel (1-13)
#define WIFI_AP_MAX_CLIENTS   5                   // Maximum simultaneous clients
#define WIFI_AP_IP            IPAddress(192, 168, 10, 1)    // ESP32 IP address
#define WIFI_AP_GATEWAY       IPAddress(192, 168, 10, 1)    // Gateway IP
#define WIFI_AP_SUBNET        IPAddress(255, 255, 255, 0)   // Subnet mask

// ============================================================================
// WEB SERVER CONFIGURATION
// ============================================================================

#define WEB_SERVER_PORT       80                  // HTTP server port
#define WEBSOCKET_PATH        "/ws"               // WebSocket endpoint path
#define TELEMETRY_INTERVAL    200                 // ms - telemetry broadcast interval (5 Hz)
#define WEB_COMMAND_TIMEOUT   10000               // ms - web control session timeout

// ============================================================================
// OTA UPDATE CONFIGURATION
// ============================================================================

#define OTA_HOSTNAME          "quadbike-control"  // OTA hostname base; "-xxxx" chip suffix appended at boot
#define OTA_PASSWORD          ""                  // OTA password (empty = no password)
// Web OTA, LittleFS upload, ArduinoOTA and the journal clear are refused while a service brake is
// commanded (target > 0) or its request is active, or the wheel speed is valid and above this; a
// web upload already running is aborted then (a flash erase stalls the CAN task
// that keeps the brake applied; change replace-aztec-brake-with-ibooster D9). Invalid = standing.
#define OTA_MAX_SPEED_KMH     1.0f

// ============================================================================
// INPUT SOURCE PRIORITY
// ============================================================================

// Input source priority: MAVLINK > WEB > FAILSAFE
enum class InputSource {
    MAVLINK,    // MAVLink command stream active (highest priority)
    WEB,        // Web portal control active
    FAILSAFE    // No control source active (safe state)
};

// Input source names for telemetry/debugging
#define INPUT_SOURCE_NAME_MAVLINK   "MAVLINK"
#define INPUT_SOURCE_NAME_WEB       "WEB"
#define INPUT_SOURCE_NAME_FAILSAFE  "FAILSAFE"

// ============================================================================
// CAN CONTROLLER CONFIGURATION
// ============================================================================

// CAN Polling Intervals
#define CAN_POLL_INTERVAL_RPM           500   // ms - RPM polling rate (normal)
#define CAN_POLL_INTERVAL_RPM_BOOST     50    // ms - RPM polling rate during gear change
#define CAN_POLL_INTERVAL_TEMP          2000  // ms - Temperature polling rate

// CAN Timeouts
#define CAN_RESPONSE_TIMEOUT      200   // ms - OBD-II response timeout (non-blocking, healthy ECU responds in ~50ms)
#define CAN_DATA_STALE_TIMEOUT    5000  // ms - Mark data invalid if not updated
#define CAN_RETRY_ATTEMPTS        3     // Number of retry attempts on error

// CAN Diagnostics / Recovery (bring-up aids, all non-blocking)
#define CAN_RX_LOG_INTERVAL          1000  // ms - rate limit for unmatched-RX-frame logging
#define CAN_HEALTH_LOG_INTERVAL      5000  // ms - rate limit for TEC/REC/EFLG health logging
#define CAN_OVERFLOW_LOG_INTERVAL    5000  // ms - rate limit for RXnOVR overflow logging
#define CAN_REINIT_NO_DATA_MS        15000 // ms - full chip re-init when polling but no valid OBD response for this long (heals a wedged TX / latched ABAT once the ECU powers up); only while the ignition is ACC/IGNITION, window restarts at switch-on (CanWatchdogLaw.h)
#define CAN_REINIT_MIN_INTERVAL_MS   15000 // ms - minimum spacing between forced re-inits
// LWS silence watchdog (change add-event-journal-and-link-recovery D10). Runs only while the
// ignition is ACC or IGNITION (the LWS is fed from the ACC line) and arms on the first 0x305
// frame since the ignition was switched on. Fixed spacing, no back-off.
#define CAN_LWS_SILENT_MS            1000  // ms - no 0x305 frame for this long = LWS path silent
#define CAN_LWS_WD_OBD_ALIVE_MS      2000  // ms - an OBD reply within this window proves the bus works
#define CAN_LWS_REINIT_MIN_MS        5000  // ms - min spacing from the last re-init of any kind
#define CAN_REINIT_MAX_ATTEMPTS      3     // re-init attempts per trigger (retried on later update() calls)
#define CAN_REINIT_RETRY_MS          100   // ms - spacing between the attempts of one trigger
#define CAN_FIRST_FRAME_WAIT_MS      10000 // ms - give up waiting for the first LWS/OBD frame after a re-init
#define CAN_WD_REPEAT_LOG_MS         600000 // ms - journal a still-silent watchdog episode again after this long (with a count)

// CAN task `can_io`: the only code that touches the MCP2515 (change move-can-rx-to-interrupt).
// loop() talks to it through the RX / TX / event rings and a command slot (design D1-D9).
#define CAN_TASK_PRIORITY            12    // above async_tcp (10, web / OTA handlers), below lwIP 18 / esp_timer 22 / WiFi 23 / IPC 24 (D2)
#define CAN_TASK_CONFIG_PRIORITY     1     // init / re-init / filter switch run at the loop's priority: library mode waits are time-sliced, never starve the loop (D6)
#define CAN_TASK_CORE                1     // the loop's core: only pre-emption between task and loop, WiFi stays on core 0 (D2)
#define CAN_TASK_STACK               4096  // bytes - mcp_can -> SPIClass call depth, no formatting in the task; high-water mark journaled at boot (D2)
#define CAN_POLL_MS                  2     // ms - task wakes at least this often without INT: polling fallback, LWS RXB1 holds one 10 ms frame (D2)
#define CAN_RX_DRAIN_CAP             16    // frames read per wake: bounds one cycle (~0.7 ms of SPI), the next wake continues (D2)
#define CAN_RX_RING                  64    // frames task -> loop: > 600 ms of today's traffic, > 200 ms at ~300 fps; full = drop the oldest (D3)
#define CAN_TX_RING                  8     // frames loop -> task: today <= 1 frame in flight; full = reject the newest (D4)
#define CAN_TX_TIMEOUT_MS            20    // ms - TXB0 frame not sent by then is aborted alone (8-byte frame ~0.25 ms; OBD reply timeout 200 ms) (D4)
#define CAN_TX_RESULT_WAIT_MS        1000  // ms - zero-set backstop for a TX result the task always gives (sent / aborted ~20 ms / failed at once); only a lost event or ~0.6 s of config work reaches it; the frame is then cancelled (D4)
#define CAN_EFLG_POLL_MS             10    // ms - EFLG / TEC / REC read in every mode: RXnOVR counted, TXBO reported (D2)
#define CAN_INIT_RETRY_MS            5000  // ms - boot init failed: the task retries the init this often, gate first (~6 ms without a chip) (D7)
#define CAN_BOOT_INIT_WAIT_MS        1000  // ms - begin() waits this long for the first init result (healthy ~11 ms, worst ~0.6 s) (D7)
#define CAN_INT_WINDOW_MS            5000  // ms - INT state window: frames read with no INT wake = INT dead (D9)

// MCP2515 hardware acceptance filtering (standard 11-bit IDs only), two paths on ONE bus.
// The ECU floods the bus with broadcast frames (Delphi MT05 sends 0x301 etc.) which
// overrun the two RX buffers faster than the loop can drain them, so only these are
// accepted:
//   RXB0: MASK0 0x7F8, RXF0/RXF1 0x7E8      -> OBD-II responses 0x7E8-0x7EF
//   RXB1: MASK1 0x7FF, RXF2 0x305           -> Bosch LWS steering angle (100 Hz)
//                      RXF3 0x38E, RXF4 0x38F, RXF5 0x39D -> Bosch iBooster status (~175 fps),
//                      consumed in the CAN task (replace-aztec-brake-with-ibooster D3)
// so the 100 Hz angle stream and the OBD replies never evict each other. RXB1 carries
// ~275 frames/s: it relies on the INT wake (a 2 ms poll alone can lose some to RX1OVR, counted).
// BUKT (RXB0 -> RXB1 rollover, set by the library) stays on: an OBD reply arriving while RXB0
// is full lands in RXB1; the only loss is one RXB1 frame on RX1OVR, which is tolerated.
// The coryjfowler MCP_CAN library expects standard mask/filter IDs shifted left by 16
// (mcp2515_write_mf() takes bits 26:16 as the 11-bit ID when ext == 0).
#define CAN_RX_OBD_MASK           0x7F8   // 11-bit acceptance mask (care bits 10:3)
#define CAN_RX_OBD_FILTER         0x7E8   // 11-bit acceptance filter (OBD-II ECU responses)
#define CAN_RX_OBD_MASK_REG   (((uint32_t)CAN_RX_OBD_MASK) << 16)    // 0x07F80000
#define CAN_RX_OBD_FILTER_REG (((uint32_t)CAN_RX_OBD_FILTER) << 16)  // 0x07E80000
#define CAN_RX_LWS_MASK           0x7FF   // 11-bit mask: exact match
#define STEER_LWS_CAN_ID          0x305   // Bosch LWS steering-angle frame (standard ID)
#define STEER_LWS_CFG_ID          0x7C0   // LWS configuration frame — sent ONLY by the zero-set sequence
                                          // in CANController, with ONLY [05 00] / [53 30] (never [03 00])
#define CAN_RX_LWS_MASK_REG   (((uint32_t)CAN_RX_LWS_MASK) << 16)    // 0x07FF0000
#define CAN_RX_LWS_FILTER_REG (((uint32_t)STEER_LWS_CAN_ID) << 16)   // 0x03050000
#define CAN_RX_IB_EXT_STATUS_REG (((uint32_t)IB_ID_EXT_STATUS) << 16) // 0x038E0000 (RXF3)
#define CAN_RX_IB_RUNOUT_REG     (((uint32_t)IB_ID_RUNOUT) << 16)     // 0x038F0000 (RXF4)
#define CAN_RX_IB_STATUS_REG     (((uint32_t)IB_ID_STATUS) << 16)     // 0x039D0000 (RXF5)

// The "ECU/module voltage" low threshold (ECU_VOLTAGE_LOW_V) is gone: ecu_voltage_low now
// comes from the X10 battery sense with hysteresis (BAT12_LOW_V / BAT12_LOW_CLEAR_V).

// ECU Capability Probe (on-demand diagnostic sweep)
#define CAN_PROBE_RETRY_ATTEMPTS  1     // Retries per probe request (keeps worst-case sweep duration bounded)
#define PROBE_RESULT_TTL          8000  // ms - window during which completed probe results are embedded in telemetry

// CAN bus sniffer (on-demand, standstill diagnostic: all IDs accepted for a fixed window)
#define CAN_SNIFF_WINDOW_MS        10000 // ms - window used by the web "CAN sniffer (10 s)" button
#define CAN_SNIFF_MAX_WINDOW_MS    60000 // ms - upper clamp for startSniff()
#define CAN_SNIFF_MAX_IDS          32    // distinct IDs kept in the results table
#define SNIFF_RESULT_TTL           30000 // ms - completed sniffer results stay in telemetry this long

// Transmission Safety (CAN-based)
#define TRANS_SPEED_INTERLOCK_THRESHOLD_MS  1.4f  // m/s (≈5 km/h) - Block gear changes above this speed
#define TRANS_CAN_TIMEOUT                5000  // ms - Allow gear change if CAN fails this long

// PID-Controlled RPM Boost During Gear Changes
#define TRANS_GEAR_BOOST_TARGET_RPM      2100  // RPM target to hold during gear change
#define TRANS_GEAR_BOOST_MAX_PCT         27.0f // % - max throttle PID can command (safety cap)
#define TRANS_GEAR_BOOST_TIMEOUT         5000  // ms - max boost duration (safety escape)
#define TRANS_GEAR_BOOST_PID_KP          0.015f // proportional gain (tunable)
#define TRANS_GEAR_BOOST_PID_KI          0.01f // integral gain (tunable)
#define TRANS_GEAR_BOOST_PID_KD          0.0f  // derivative gain (0 = disabled; noisy on RPM signal)
#define TRANS_GEAR_BOOST_SLEW_RATE_US    16    // µs per CAN update
#define BOOST_ENABLED_NVS_KEY            "enabled" // NVS "boost" namespace, bool — gear-change RPM boost on/off
#define BOOST_ENABLED_DEFAULT            true  // absent key → boost on (quad behaviour); off → idle hold during the shift

// ============================================================================
// EVENT JOURNAL (LittleFS /events.log + /events.1, change add-event-journal-and-link-recovery)
// ============================================================================

#define JOURNAL_FILE_MAX_BYTES     131072  // bytes per journal file (active + one rotated)
#define JOURNAL_LINE_MAX           120     // bytes per line incl. '\n'; longer lines end with '~'
#define JOURNAL_RAM_BUF_BYTES      4096    // unflushed lines held in RAM
#define JOURNAL_FLUSH_MS           1000    // ms — at most one flash flush per interval
#define JOURNAL_FLUSH_DEFER_MAX_MS 10000   // ms — max flush deferral while the steering motor drives or a brake request is active
#define JOURNAL_DEDUPE_MS          2000    // ms — same (source, event) written at most once per window
#define JOURNAL_SNAP_MS            60000   // ms — SNAP line period
#define JOURNAL_RTC_RING           16      // unflushed lines kept in RTC memory across a reset
#define JOURNAL_LOOP_OVERRUN_MS    50      // ms — loop iteration longer than this is journaled
#define JOURNAL_HEAP_WARN_BYTES    40960   // bytes — free heap below this = heap_low (40 KB)
#define JOURNAL_HEAP_HYST_BYTES    8192    // bytes — heap_ok once free heap is this far above the threshold

// ============================================================================
// FIRMWARE VERSION
// ============================================================================

// Firmware version string (semantic versioning: MAJOR.MINOR.PATCH)
// Update this constant when releasing new firmware versions, and add a matching
// entry to include/Changelog.h — the web UI shows both.
#define FIRMWARE_VERSION "1.6.11"

// Hardware this build targets. One value per hardware branch ("Control_v0" on
// master, "DevKitC-1" on old-board). Reported next to the version in telemetry
// so the web UI can tell which board the running firmware was built for.
#define BOARD_NAME "Control_v0"

// Hardware version reported by the GCS hardware-version query (change add-gcs-vehicle-commands):
// bits 0-7 board revision (0 = Control_v0), bits 8-15 vehicle type (1 quad bike = master,
// 2 buggy = aztec), bits 16-23 the relay board detected at boot (RelayBoardKind).
#define BOARD_REVISION_CODE 0
#define VEHICLE_TYPE_CODE   2

// The speed-governor defaults above must be this vehicle's (design D12): the governor block is new,
// so a plain master → aztec merge would carry the quad bike's numbers onto the buggy silently. The
// merge must set the buggy's GOV_*_DEFAULT values and GOV_DEFAULTS_VEHICLE 2 — never change
// VEHICLE_TYPE_CODE or delete this check to make it pass.
static_assert(GOV_DEFAULTS_VEHICLE == VEHICLE_TYPE_CODE,
              "speed governor defaults belong to another vehicle: set this branch's GOV_*_DEFAULT values");

#endif // CONSTANTS_H
