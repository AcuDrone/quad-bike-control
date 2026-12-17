#include <Arduino.h>
#include "Constants.h"
#include "Debug.h"
#include "ServoController.h"
#include "ThrottleController.h"
#include "SteeringController.h"
#include "BTS7960Controller.h"
#include "VescMotorDriver.h"
#include "TransmissionController.h"
#include "WebPortal.h"
#include "VehicleController.h"
#include "TelemetryManager.h"
#include "MavlinkInterface.h"
#include "RelayController.h"
#include "BoardInputs.h"
#include "SpeedSensor.h"
#include "SteerDiag.h"
#include "IboosterBrake.h"
#include "EventJournal.h"
#include "I2cBusRecovery.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp32-hal-uart.h"
#include <Wire.h>

// ============================================================================
// ACTUATOR INSTANCES
// ============================================================================

// Steering Actuator (Flipsky 75200 VESC over VESC_UART_NUM — UART2 / X6, as on the quad —
// + Bosch LWS steering-angle sensor on the shared MCP2515 CAN
// bus — absolute multi-turn angle, frame 0x305).
// The VESC driver MUST be constructed before the steering controller that
// references it (global init order is top-to-bottom within this file). The LWS is
// attached to the CAN controller in setup() (vehicleController.initCAN()).
VescMotorDriver steeringVesc(VESC_UART_NUM);
SteeringController steeringActuator(steeringVesc);

// Throttle Servo
ThrottleController throttle;

// Transmission servo (PWM servo-based gear selector)
TransmissionController transmissionActuator;
// Service brake: Bosch iBooster Gen2 on the shared CAN bus (aztec; change
// replace-aztec-brake-with-ibooster). No GPIO, no LEDC: its frames and rod loop run in the CAN
// task, attached in setup() (vehicleController.initCAN()).
IboosterBrake serviceBrake;
// Parking-brake actuator (BTS7960 on X7, aztec only — on master X7 is the quad's service brake)
BTS7960Controller parkBrakeActuator;

// MAVLink interface to Pixhawk (TELEM2)
MavlinkInterface mavlinkInterface;

// ── I2C TOPOLOGY (scan-verified; overrides the schematic's port names) ───────
//   I2C2 (Wire1, GPIO48/47) : on-board PCA9557s — opto inputs U10 @0x1A,
//                             CD4051 mux U2 @0x1C — + ONE relay board on X15:
//                             PCA9557 relay board @0x1F, XL9535-K8V5 @0x20..0x27 or
//                             Relay_v2 TCA9554 @0x20..0x27 (as built 0x27)
//   I2C1 (Wire,  GPIO1/2)   : external header X14 only — no device fitted, NOT started
// Expected boot scan: I2C2 = 0x1A 0x1C + 0x1F or one of 0x20..0x27 (the relay board is
// selected once in RelayController::begin(), NVS "relay"/"board", default auto; the XL9535
// and the TCA9554 share 0x20..0x27 and are told apart by a read-only kind probe).
// Wire1 runs with a I2C_TIMEOUT_MS (20 ms) transaction timeout. Only the main-owned
// I2cBusRecovery routine restarts Wire1 after setup() (SDA/SCL unlock + Wire1.end()/begin(),
// on bus evidence only, at most once per I2C_RECOVER_MIN_MS); no driver ever does.
// Fallback if X15 ever goes silent: the relay board also works on X14 → I2C1
// (change the RelayController argument below from Wire1 to Wire, and start Wire on
// PIN_I2C1_SDA/PIN_I2C1_SCL in setup()).

// Opto-isolated board inputs (3-bit gear code on port bits 0/1/6; X17 spare) on I2C2
BoardInputs boardInputs(Wire1);

// Relay Controller for ignition, starter, front light and the lock (aztec: Relay_4+5+6) — I2C2 via X15,
// PCA9557 relay board @0x1F, XL9535 or TCA9554 (Relay_v2) relay board @0x20..0x27
// (detected in begin())
RelayController relayController(Wire1);

// Driveline speed sensor (12V hall via the X2 opto input, PCNT on GPIO8)
SpeedSensor speedSensor;

// Vehicle Controller (coordinates all actuators and input sources)
VehicleController vehicleController(steeringActuator, throttle, transmissionActuator, serviceBrake,
                                     parkBrakeActuator, mavlinkInterface, relayController, boardInputs, speedSensor);

// Web Portal for telemetry and manual control
WebPortal webPortal;

// Telemetry Manager (collects and broadcasts telemetry data)
TelemetryManager telemetryManager(vehicleController, webPortal, mavlinkInterface);

// Steering diagnostics console on the USB-CDC Serial (tools/steer_diag.py). Never UART0/UART2.
SteerDiag steerDiag(steeringActuator, steeringVesc, speedSensor);

// ============================================================================
// BRING-UP HELPERS
// ============================================================================

// Probe the 7-bit address range 0x08-0x77 on one bus and print a single summary
// line. Master-gated only (no feature flag) so a plain `debug on` shows it.
static void scanI2CBus(TwoWire& bus, const char* label) {
    String found;
    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        bus.beginTransmission(addr);
        if (bus.endTransmission() == 0) {
            char hex[8];
            snprintf(hex, sizeof(hex), " 0x%02X", addr);
            found += hex;
        }
    }
    Debug::println("[I2C] " + String(label) + " devices:" + (found.isEmpty() ? " none" : found));
}

// Event journal snapshot fields (EventJournal SNAP lines, every JOURNAL_SNAP_MS): VESC input
// voltage / FET temperature, LWS frame rate, VESC good / dropped packets in the window, and the
// session totals of VESC resyncs, CAN re-inits and I2C2 unlocks.
static void journalSnapFields(char* a, size_t capA, char* b, size_t capB) {
    static uint32_t lastGood = 0;
    static uint32_t lastDrop = 0;
    const SteeringController& steering = vehicleController.getSteering();
    const IMotorDriver::LinkStats ls = steeringVesc.linkStats();
    const uint32_t drop = ls.dropCrc + ls.dropStop;
    snprintf(a, capA, "vin=%.1f fet=%.1f", (double)steering.getInputVoltage(), (double)steering.getFetTemp());
    snprintf(b, capB, "lws_fps=%u vesc_good=%lu drop=%lu resync=%lu can_reinit=%lu i2c_unlock=%lu",
             (unsigned)steering.lwsSensor().fps(), (unsigned long)(ls.good - lastGood),
             (unsigned long)(drop - lastDrop), (unsigned long)ls.resync,
             (unsigned long)vehicleController.getCanReinitCount(), (unsigned long)I2cBusRecovery::count());
    lastGood = ls.good;
    lastDrop = drop;
}

// ============================================================================
// SETUP
// ============================================================================

// ESP-IDF log sink that keeps UART0 silent: UART0 (GPIO43/44, Prog header X1) is
// RESERVED — no console, no UART and no log output on it. The IDF console
// is UART0 (primary) + USB-Serial-JTAG (secondary) in the prebuilt sdkconfig, so
// component ESP_LOGx output (wifi, nvs, ...) would otherwise be written onto that
// link. Route it to the USB-CDC console only.
static int usbOnlyLogVprintf(const char* fmt, va_list args) {
    char buf[256];
    int n = vsnprintf(buf, sizeof(buf), fmt, args);
    if (n > 0) {
        Serial.write(reinterpret_cast<const uint8_t*>(buf),
                     (size_t)(n < (int)sizeof(buf) ? n : (int)sizeof(buf) - 1));
    }
    return n;
}

void setup() {
    // GPIO46 = X10 pin 1 (boost enable on master). aztec has NO Buck-Boost board — X10 pin 3
    // is the 12 V battery sense — but the line is still driven HIGH exactly as on master
    // (harmless with nothing fitted). GPIO46 has a 100K pulldown (R7).
    pinMode(PIN_BOOST_EN, OUTPUT);
    digitalWrite(PIN_BOOST_EN, HIGH);

    // Console is USB-CDC (ARDUINO_USB_CDC_ON_BOOT=1). Never wait for a host —
    // the vehicle must boot with no laptop attached; early output may be lost.
    Serial.begin(SERIAL_BAUD_RATE);

    // UART0 (GPIO43/44) is RESERVED — never put a console or log output on it: keep
    // every runtime log path off it before anything can log. ets_printf / ROM putc ->
    // nowhere; ESP-IDF esp_log -> USB-CDC only. (The ROM bootloader still prints at
    // reset; nothing is connected to UART0.)
    uartSetDebug(NULL);
    esp_log_set_vprintf(usbOnlyLogVprintf);

    Serial.println("[INIT] GPIO46 (X10 boost enable) HIGH - no boost board on aztec");

    // Initialize NVS first (required by Debug utility)
    Serial.println("[INIT] Initializing NVS...");
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        Serial.println("[INIT] NVS needs erase, erasing...");
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }

    if (err == ESP_OK) {
        Serial.println("[INIT] NVS initialized successfully");
    } else {
        Serial.printf("[INIT] ERROR: NVS init failed with error: %d\n", err);
    }
    ESP_ERROR_CHECK(err);

    // Initialize debug utility (load state from NVS)
    Serial.println("[INIT] Initializing Debug utility...");
    Debug::begin();
    Serial.println("[INIT] Debug utility initialized");

    // Feature debug flags — MUST be set after Debug::begin(), which overwrites
    // the in-memory flags with the NVS-stored state. Uncomment one to trace it.
    // Debug::setFeatureEnabled(DebugFeature::CAN, true);           // MCP2515 health, unmatched RX, overflow
    // Debug::setFeatureEnabled(DebugFeature::RELAY, true);         // relay/ignition switching
    // Debug::setFeatureEnabled(DebugFeature::BRAKE, true);         // service brake (iBooster) + park brake
    // Debug::setFeatureEnabled(DebugFeature::VEHICLE, true);       // speed sensor + vehicle state
    // Debug::setFeatureEnabled(DebugFeature::TRANSMISSION, true);
    // Debug::setFeatureEnabled(DebugFeature::MAVLINK, true);       // diagnose command-stream / fail-safe flapping
    Debug::setFeatureEnabled(DebugFeature::SERVO, false);

    // Ungated state dump so a disabled master switch is visible on the monitor
    Serial.printf("[INIT] Debug: master=%s SERVO=%s\n",
                  Debug::isEnabled() ? "ON" : "OFF",
                  Debug::isFeatureEnabled(DebugFeature::SERVO) ? "ON" : "OFF");

    Debug::println("\n=== ESP32-S3 Quad Bike Control (Control_v0) ===");

    // Event journal: boot counter (NVS "journal"/"boot"), RTC replay, boot header + line. Lines
    // stay in RAM until LittleFS is mounted (WebPortal::begin() -> EventJournal::attachFs()).
    EventJournal::begin();
    EventJournal::setSnapProvider(journalSnapFields);

    // 12 V battery sense on X10 / GPIO9 (ADC setup + calibration factor from NVS)
    vehicleController.initBatterySense();

    // ── I2C bus (map at the top of this file) ────────────────────────────────
    // main.cpp is the single owner of the bus: it is opened here, before any
    // consumer, so no driver depends on another driver's initialization succeeding.
    // I2C1 (Wire, X14) has no device fitted and is not started.
    // Wire1.begin() + Wire1.setTimeOut(I2C_TIMEOUT_MS): a dead bus can no longer hold one
    // transaction for the core's 50 ms default.
    if (!I2cBusRecovery::beginBus()) {
        Debug::println("[INIT] ERROR: I2C2 (Wire1) init failed");
    }

    // Enumerate the bus before any driver claims it, so a missing or mis-strapped
    // expander is obvious from the boot log alone (expected: 0x1A 0x1C + the relay board,
    // 0x1F for the PCA9557 board or one of 0x20..0x27 for the XL9535-K8V5 or the Relay_v2
    // TCA9554 board).
    if (Debug::isEnabled()) {
        scanI2CBus(Wire1, "I2C2 (Wire1, expect 0x1A 0x1C + 0x1F PCA9557 or one of 0x20..0x27 XL9535/TCA9554)");
    }

    // Opto-isolated inputs (gear code lines)
    if (!boardInputs.begin()) {
        Debug::println("[INIT] ERROR: Board input expander failed — gear will report UNKNOWN");
    }

    // Initialize throttle servo (loads calibration from NVS, moves to calibrated idle)
    if (!throttle.begin(PIN_THROTTLE_PWM, LEDC_CH_THROTTLE)) {
        Debug::printlnFeature(DebugFeature::SERVO, "ERROR: Throttle servo failed");
    }

    // Initialize the steering VESC UART (structural success even if the VESC is
    // silent; the controller stays driver-down until the first valid reply).
    steeringVesc.begin(PIN_VESC_RX, PIN_VESC_TX, VESC_UART_BAUD);

    // Initialize steering actuator (VESC driver + Bosch LWS on CAN — no homing: the
    // angle is absolute). begin() loads the limits (migrating older NVS layouts); the
    // sensor is attached to the CAN controller in initCAN() below.
    steeringActuator.begin();
    // Boot centering whenever calibrated. The LWS, the ECU and the VESC come up on the
    // ignition key and may start after the ESP32 boots, so the move is deferred to
    // update(): issued once the sensor is healthy and the VESC link is up, dropped
    // after STEER_BOOT_CENTER_TIMEOUT_MS ("[STEER] Moving to center" is logged when
    // the move is actually issued).
    if (steeringActuator.isCalibrated()) {
        Debug::printlnFeature(DebugFeature::SERVO, "[STEER] Boot centering requested (waiting for sensor + VESC link)");
        steeringActuator.requestBootCenter();
    } else {
        Debug::printlnFeature(DebugFeature::SERVO, "[STEER] Not calibrated — holding position");
    }

    // Initialize transmission servo
    if (transmissionActuator.begin()) {
        transmissionActuator.initGearSensors(boardInputs);
        transmissionActuator.loadDefaultPositions();
        transmissionActuator.loadGearOvershoots();
    } else {
        Debug::printlnFeature(DebugFeature::TRANSMISSION, "ERROR: Transmission servo failed");
    }

    // Parking brake on X7 (aztec): the only BTS7960 — its begin() configures the shared motor
    // timer (LEDC_TIMER_1, 10 kHz, 8-bit) and leaves both outputs at zero duty; nothing is driven
    // at boot — the stored state is only restored (vehicleController.initParkBrake() below).
    if (!parkBrakeActuator.begin(PIN_PARK_BRAKE_RPWM, PIN_PARK_BRAKE_LPWM,
                                 LEDC_CH_PARK_BRAKE_RPWM, LEDC_CH_PARK_BRAKE_LPWM)) {
        Debug::printlnFeature(DebugFeature::BRAKE, "ERROR: Park brake actuator (X7) failed — park brake commands refused");
    }
    parkBrakeActuator.stop();
    vehicleController.initParkBrake();

    // Initialize MAVLink interface (Pixhawk TELEM2)
    if (!mavlinkInterface.begin()) {
        Debug::printlnFeature(DebugFeature::MAVLINK, "ERROR: MAVLink interface failed");
    }

    // Relay board detection + hardware-safe all-off init. Runs before anything else
    // writes a relay (VehicleController / MAVLink only command relays from loop()).
    if (!relayController.begin()) {
        Debug::printlnFeature(DebugFeature::RELAY, "ERROR: Relay controller failed");
    }

    // Initialize the driveline speed sensor (loads calibration from NVS, starts PCNT)
    if (!speedSensor.begin()) {
        Debug::println("[INIT] ERROR: Speed sensor PCNT init failed — speed stays invalid");
    }

    // ECU tacho input on GPIO14 (ppr from NVS "tacho", RISING-edge ISR) — engine RPM on aztec
    vehicleController.initTacho();

    // Restore the engine hour meter from NVS (must run after NVS is up, so not in a ctor)
    vehicleController.initEngineHourMeter();

    // Service brake settings (NVS "brake"; the old X7 keys travel_ms / hold_pwm are removed once)
    // — before the CAN bus starts, with the brake idle.
    serviceBrake.begin();

    // Initialize CAN controller (engine ECU + steering-angle sensor + iBooster on one bus). It
    // attaches the steering controller's LWS decoder as the 0x305 frame sink and the iBooster as
    // the CAN task's periodic client (10 ms frames, rod loop).
    if (!vehicleController.initCAN(&serviceBrake)) {
        Debug::printlnFeature(DebugFeature::CAN, "WARNING: CAN controller failed (will continue without vehicle data)");
    }

    // GCS vehicle commands (MAV_CMD_USER_2): the vehicle layer executes them. The hardware version
    // and capability bits 0-5 are fixed at boot (the relay board is detected once, above); bit6
    // follows the headlight-washer fitted switch at runtime (handed over in loop(), below).
    mavlinkInterface.setVehicleCommandSink(
        &vehicleController, vehicleController.getVehicleCapsMask(),
        hardwareVersionCode(BOARD_REVISION_CODE, VEHICLE_TYPE_CODE,
                            (uint8_t)relayController.getBoardKind()));

    // Initialize web portal
    if (!webPortal.begin()) {
        Debug::printlnFeature(DebugFeature::WEB, "ERROR: Web portal failed");
    }

    Debug::println("\n✓ Ready");
    Serial.printf("I,steer_diag,ready,fw=%s\n", FIRMWARE_VERSION);   // banner for tools/steer_diag.py (may be lost before the host enumerates)
}

// ============================================================================
// MAIN LOOP
// ============================================================================

// Loop timing (event journal): micros() stamps between the phases; the slowest phase of an
// iteration longer than JOURNAL_LOOP_OVERRUN_MS is journaled (never for the journal flush itself).
namespace {
enum LoopPhase : uint8_t { PH_INPUTS, PH_SPEED, PH_MAVLINK, PH_WEB, PH_SOURCE, PH_VEHICLE, PH_DIAG,
                           PH_REPORT, PH_TELEMETRY, PH_JOURNAL, PH_COUNT };
const char* const kPhaseNames[PH_COUNT] = { "inputs", "speed", "mavlink", "web", "source", "vehicle",
                                            "diag", "report", "telemetry", "journal" };
struct LoopTimer {
    uint32_t start = 0, last = 0, worstUs = 0;
    uint8_t worst = 0;
    void begin() { start = last = micros(); worstUs = 0; worst = 0; }
    void mark(uint8_t phase) {
        const uint32_t t = micros();
        const uint32_t d = t - last;
        last = t;
        if (d > worstUs) { worstUs = d; worst = phase; }
    }
    uint32_t total() const { return last - start; }
};
LoopTimer loopTimer;
}  // namespace

void loop() {
    loopTimer.begin();

    // Poll the opto-input expander (rate-limited internally) before any consumer
    // reads the snapshot this iteration.
    boardInputs.update();
    loopTimer.mark(PH_INPUTS);

    // Sample the hall speed counter (rate-limited internally) before the control
    // logic and telemetry read the speed this iteration.
    speedSensor.update();
    loopTimer.mark(PH_SPEED);

    // Update MAVLink interface (parse inbound, request command stream)
    mavlinkInterface.update();
    loopTimer.mark(PH_MAVLINK);

    // Update web portal (handles OTA, WebSocket cleanup, etc.). OTA, LittleFS upload and the
    // journal clear are refused while a brake request is active or the buggy moves (the previous
    // loop's state; change replace-aztec-brake-with-ibooster D9).
    webPortal.setOtaBlocked(vehicleController.isOtaRefused());
    webPortal.update();
    loopTimer.mark(PH_WEB);

    // Determine current input source (MAVLINK > WEB > FAILSAFE)
    InputSource currentSource = telemetryManager.determineInputSource();
    vehicleController.setInputSource(currentSource);

    // Process web commands if web control is active
    WebPortal::WebCommand cmd = webPortal.getCommand();
    if (cmd.hasCommand) {
        vehicleController.processWebCommand(cmd, webPortal);
        webPortal.clearCommand();
    }
    loopTimer.mark(PH_SOURCE);

    // Update vehicle controller (failsafe, actuators, etc.)
    vehicleController.update();
    loopTimer.mark(PH_VEHICLE);

    // USB steering diagnostics: command lines, experiment step + safety checks. After
    // vehicleController.update() so it sees this iteration's LWS frame and VESC telemetry.
    steerDiag.update();
    loopTimer.mark(PH_DIAG);

    // Capability bit6 (headlight washer) follows the persisted fitted switch: a toggle reaches the
    // GCS link here (no-op while unchanged; QB_CAPS then goes out on the next report).
    mavlinkInterface.setVehicleCapsMask(vehicleController.getVehicleCapsMask());

    // Report vehicle state back to the MAVLink network (rate-limited internally)
    CANController::VehicleData vd = vehicleController.getVehicleData();
    String gearToStr   = vehicleController.getTargetGearString();  // current step / assumed gear
    String gearFromStr = vehicleController.getFromGearString();    // gear the step is leaving
    // Named local, NOT a temporary: StateReport stores a const char* into this String, so it
    // must outlive the report() call below (same lifetime pattern as the two gear strings above).
    String gearPhysStr = vehicleController.getCurrentGearString();  // physically sensed ("?" = unknown)
    MavlinkInterface::StateReport report;
    report.canValid     = vd.dataValid;
    report.engineRpm    = vehicleController.getEngineRpm();     // EFFECTIVE RPM (tacho / CAN)
    report.rpmValid     = vehicleController.isEngineRpmValid(); // false only for source NONE
    report.coolantTemp  = vd.coolantTemp;
    report.gearFrom     = gearFromStr.c_str();
    report.gearTo       = gearToStr.c_str();
    report.gearMoving   = vehicleController.getTransmission().isGearChangeActive();
    report.ignition     = getRelayIgnitionStateName(vehicleController.getIgnitionState());
    report.failsafe     = (vehicleController.getInputSource() == InputSource::FAILSAFE);
    // bit0 = the lock (aztec: Relay_4+5+6 energized), from the relay controller's commanded state.
    // bit2 = parking brake APPLIED, bit3 = parking brake APPLYING / RELEASING / UNKNOWN (both 0 = RELEASED).
    // bit4 = headlight washer pulse running.
    {
        const ParkBrakeState pb = vehicleController.getParkBrakeState();
        report.digitalFlags = (vehicleController.getWheelLock()  ? EFI_DIGITAL_FLAG_WHEEL_LOCK  : 0)
                            | (vehicleController.getFrontLight() ? EFI_DIGITAL_FLAG_FRONT_LIGHT : 0)
                            | (pb == ParkBrakeState::APPLIED ? EFI_DIGITAL_FLAG_PARK_BRAKE : 0)
                            | ((pb == ParkBrakeState::APPLYING || pb == ParkBrakeState::RELEASING ||
                                pb == ParkBrakeState::UNKNOWN) ? EFI_DIGITAL_FLAG_PARK_BRAKE_UNSETTLED : 0)
                            | (vehicleController.isWasherOn() ? EFI_DIGITAL_FLAG_WASHER : 0);
    }
    report.speedValid   = vehicleController.isVehicleSpeedValid();
    report.speedMs      = vehicleController.getVehicleSpeedMs();
    report.intakeTemp   = vd.intakeTemp;
    report.batteryValid = vehicleController.isBatteryValid();     // X10 battery sense
    report.batteryV     = vehicleController.getBatteryV();        // calibrated 12 V battery
    report.throttlePosition = vd.throttlePosition;              // measured (ECU)
    report.throttleCmdPct   = vehicleController.getThrottlePercent();  // commanded (arbitrated)
    report.gearPhysical     = gearPhysStr.c_str();               // measured (opto switches)
    report.mapKpa           = vd.mapKpa;
    report.engineLoad       = vd.engineLoad;
    report.travelDirection  = vehicleController.getTravelDirection();  // PHYSICAL gear sign
    report.odoKm            = vehicleController.getOdoKm();       // total, never resettable
    report.tripKm           = vehicleController.getTripKm();      // resettable from the GCS
    report.engineHours      = vehicleController.getEngineHours(); // total, no reset on any interface
    report.engineTripHours  = vehicleController.getEngineTripHours(); // zeroed by the TRIP reset
    // Steering VESC telemetry (STEER_A / VESC_V / VESC_TEMP / VESC_OK named floats).
    // Gate: the DRIVER's own link health.
    const SteeringController& steering = vehicleController.getSteering();
    report.steerDriverOk      = steering.isDriverOk();
    report.steerMotorCurrentA = steering.getMotorCurrent();        // MOTOR current, not input
    report.steerFetTempC      = steering.getFetTemp();
    report.steerInputVoltageV = steering.getInputVoltage();        // 24 V VESC supply (7s LiFePO4 on aztec)
    // Steering POSITION from the same controller but a DIFFERENT gate: the CAN steering-angle
    // sensor's (healthy + both limits stored), not the VESC's. Filled unconditionally — the gating is applied where the message is packed, so
    // this stays a plain snapshot.
    report.steerPercent     = steering.getSteeringPercent();       // -100 left .. 0 .. +100 right
    report.steerSensorOk    = steering.isSensorOk();
    report.steerCalibrated  = steering.isCalibrated();
    // The applied steering speed-scale (STEER_SCA). Always finite, 1.0 = not scaling — there is
    // no "unknown" state, so this is never gated and never NaN.
    report.steerScale       = vehicleController.getSteerScale();
    // Steering control mode (STEER_MODE NAMED_VALUE_INT): 0 position, 1 rate, 2 blocked.
    report.steerMode        = (uint8_t)vehicleController.getSteerMode();
    // Applied ignition state (IGN_STATE NAMED_VALUE_INT): 0 OFF, 1 ACC, 2 ON, 3 CRANKING.
    report.ignState         = vehicleController.getIgnStateCode();
    // Speed governor no-speed warning / recovery (STATUSTEXT only, change add-speed-governor).
    report.govNoSpeed       = vehicleController.isGovNoSpeedWarn();
    report.govSpeedOk       = (vehicleController.getGovMode() == GovMode::ACTIVE ||
                               vehicleController.getGovMode() == GovMode::LOWSPEED);
    // Service brake availability (STATUSTEXT only: LOST / FAULT / OK, change
    // replace-aztec-brake-with-ibooster D10). IServiceBrake state, cast to its uint8_t code.
    report.brakeState       = (uint8_t)serviceBrake.state();
    mavlinkInterface.report(report);
    loopTimer.mark(PH_REPORT);

    // Broadcast telemetry to web clients
    telemetryManager.update();
    loopTimer.mark(PH_TELEMETRY);

    // Event journal: SNAP, heap watch, and the flash flush (≤ 1/s, only with data) — the last
    // step of the iteration, deferred while the steering motor is driven or a service-brake
    // request is active (≤ 10 s).
    EventJournal::service(steeringActuator.isDriving() || serviceBrake.requestActive());
    loopTimer.mark(PH_JOURNAL);
    EventJournal::noteLoop(loopTimer.total(), kPhaseNames[loopTimer.worst], loopTimer.worstUs);
}