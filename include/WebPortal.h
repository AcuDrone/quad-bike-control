#ifndef WEBPORTAL_H
#define WEBPORTAL_H

#include <Arduino.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <DNSServer.h>
#include <FS.h>
#include <LittleFS.h>
#include <ArduinoJson.h>
#include "Constants.h"
#include "CANController.h"

#define FILESYSTEM LittleFS

// Forward declarations for vehicle controllers
class ServoController;
class BTS7960Controller;
class TransmissionController;

/**
 * WebPortal class - Manages WiFi AP, web server, WebSocket telemetry, and OTA updates
 *
 * This class provides a web-based interface for:
 * - Real-time telemetry display (gear, sensors, actuators)
 * - Manual control when the MAVLink command stream is inactive
 * - Over-the-air firmware updates
 */
class WebPortal {
public:
    /**
     * Web command structure for JSON parsing
     */
    struct WebCommand {
        String cmd;        // Command type: "set_gear", "set_steering", "set_throttle", "set_ignition", "set_light"
        String strValue;   // String value (for gear: "R", "N", "L", "H"; ignition: "OFF", "ACC", "IGNITION", "START")
        float floatValue;  // Float value (for steering: -100 to +100, throttle: 0 to 100, brake: 0 to 100)
        bool boolValue;    // Bool value (for light: true/false)
        int32_t relay;     // Relay number for set_relay_test (JSON "relay", 1..8); 0 if absent
        int32_t ms;        // Time for brake_test (JSON "ms", whole ms); 0 if absent
        bool hasCommand;   // True if valid command received
    };

    /**
     * Vehicle telemetry structure
     */
    struct Telemetry {
        uint32_t timestamp;       // System time in milliseconds
        String gear;              // Current gear: "R", "N", "L", "H"
        float hall_position;      // Transmission servo position (0.0–100.0 %)
        float brake_pct;          // Brake position ESTIMATE (open loop, 0-100 %)
        uint16_t brake_travel_ms; // Brake full travel time in use (ms)
        uint8_t brake_hold_pwm;   // Brake hold drive in use (0-100 PWM, 0 = no push)
        bool brake_released;      // Released endstop (In5) asserted in a valid expander snapshot
        int16_t brake_is_mv;      // Brake motor current: latest sample, node mV (-1 = sense invalid)
        int16_t brake_is_pk;      // Highest sample since the previous frame, mV (-1 = sense invalid)
        bool brake_is_ok;         // Current sense valid (mux expander U2 configured and verified)
        uint8_t brake_rec;        // Stroke recorder: 0 idle, 1 armed, 2 recording, 3 ready
        uint16_t throttle_us;         // Throttle servo pulse width (µs)
        uint16_t throttle_idle_us;    // Calibrated idle endpoint (µs)
        uint16_t throttle_full_us;    // Calibrated full-throttle endpoint (µs)
        bool throttle_calibrating;    // True while a throttle calibration session is active
        int steering_pct;         // Steering percentage (-100 to +100)
        // Steering angle (Bosch LWS on CAN). Degrees, firmware sign (+ = right), relative to
        // the sensor's stored zero. Every "_valid"/"_set"/"_seen" false is serialised as JSON
        // null — never NaN, never a sentinel number.
        float steer_angle;        // Current angle, deg (1 decimal), valid only if steer_angle_valid
        bool steer_angle_valid;   // Fresh accepted frame with a valid angle
        float steer_rate;         // Signed rotation rate, deg/s (+ = turning right), valid only if steer_rate_valid
        bool steer_rate_valid;
        float steer_left;         // Stored left limit, deg, valid only if steer_left_set
        bool steer_left_set;
        float steer_right;        // Stored right limit, deg, valid only if steer_right_set
        bool steer_right_set;
        bool steer_lws_seen;      // A frame has been accepted since boot (else the four below are null)
        bool steer_lws_ok;        // Last accepted frame: sensor OK bit
        bool steer_lws_cal;       // Last accepted frame: calibrated bit
        bool steer_lws_adj;       // Last accepted frame: adjusted bit
        uint8_t steer_lws_fault_code; // Last accepted frame: fault code 0-15 (9 = range latch)
        const char* steer_sensor_fault; // none | zeroing | can_down | timeout | range_latched | sensor_fault | not_calibrated | angle_invalid
        const char* steer_mode;   // position | rate | blocked (static token, SteerRate.h)
        bool steer_sensor_ok;     // Sensor healthy (token none for STEER_LWS_RECOVER_FRAMES frames)
        bool steer_calibrated;    // True when both limits are stored and valid
        bool steer_range_warning; // Either stored limit beyond ±STEER_LWS_SAFE_RANGE (near the ~600° latch)
        bool steer_sensor_inv;    // Sensor-direction flag: true = sensor mounted mirrored (inferred at limit capture)
        uint16_t steer_lws_fps;   // Accepted frames in the last second (~100 when healthy)
        uint32_t steer_lws_crc_err; // Cumulative checksum errors since boot
        uint32_t steer_lws_cnt_err; // Cumulative repeated-counter errors since boot
        uint32_t steer_lws_miss;    // Cumulative missed frames (counter jumps) since boot
        const char* steer_zero_state; // idle | running | ok | failed
        const char* steer_zero_error; // Reason token when failed, nullptr = null

        // Steering VESC driver telemetry
        float steer_motor_current; // Steering motor current (A) from the VESC
        float steer_fet_temp;      // VESC FET temperature (°C)
        uint8_t steer_vesc_fault;  // VESC fault code (0 = no fault)
        bool steer_driver_ok;      // True if the VESC telemetry link is healthy
        float steer_vin;           // VESC input voltage (V) — meaningless while !steer_driver_ok
        bool steer_vin_low;        // steer_driver_ok && steer_vin < STEER_VIN_LOW_V (warning only)
        // Steering park correction (settings + last result, RAM only — SteeringController)
        bool steer_park_enabled;
        uint8_t steer_park_d[3];   // rung duty, rungs 1..3
        uint16_t steer_park_t[3];  // rung length (ms), rungs 1..3
        float steer_park_tol;      // done tolerance (deg) — 1 decimal in JSON
        uint8_t steer_park_max;    // max pulses per parking
        const char* steer_park_last_outcome; // none | done | gave_up | cancelled (static token)
        uint8_t steer_park_last_pulses;
        float steer_park_last_residual;      // deg, signed (target − position) — null for "none"
        uint8_t steer_park_last_duty;        // last pulse duty × ms
        uint16_t steer_park_last_ms;
        String input_source;      // Current input source: "MAVLINK", "WEB", "FAILSAFE"
        bool mav_active;          // True if MAVLink command stream is valid
        bool web_control;         // True if latched web-control override is engaged

        // Hall speed sensor — emitted independently of CAN health (not part of the
        // CAN-gated block below), because it is a wholly separate physical source.
        float vehicle_speed_ms;   // Vehicle speed (m/s) from the hall sensor — serialised as km/h
        bool speed_valid;         // Sensor health: false = reading unknown, NOT "stopped"
        uint16_t speed_ppr;       // Calibration: pulses per revolution
        uint32_t speed_pulse_total; // Running pulse total since boot (web ppr measurement; counts up either way)
        float speed_circ_mm;      // Calibration: wheel circumference (mm)
        float speed_limit_ms;     // Enforced ceiling (m/s) from SPEED_MAX, 0 = no limit — km/h in JSON
        float speed_limit_ceil;   // Throttle ceiling the limiter is applying (taper + trim, %, 100 = inactive)
        float speed_limit_floor;  // Limiter throttle floor in use (%, 0 = calibrated idle)
        float speed_limit_slew;   // Limiter ceiling slew in use (%/s, both directions)
        uint16_t throttle_open_slew; // Throttle opening rate limit in use (%/s, 0 = off)
        bool speed_limit_sat;     // Limiter saturated: ceiling at the floor, speed still above the limit
        bool speed_limit_sat_held; // speed_limit_sat, or within SPEED_LIMIT_SAT_UI_HOLD_MS after it cleared
        // Speed governor (change add-speed-governor)
        bool gov_en;              // governor switch (NVS "speed"/gov_en)
        const char* gov_state;    // static token: off / nolimit / bypass / nospeed / active
        float gov_sp_ms;          // ramped setpoint (m/s), 0 when not active — km/h in JSON
        float gov_out;            // governor output (%), 0 when not active
        bool gov_sat;             // at-idle saturation, with the display hold
        float gov_kp;             // Kp in use, % per m/s
        float gov_ki;             // Ki in use, %/s per m/s
        float gov_acc;            // setpoint acceleration in use, m/s²
        float gov_dec;            // setpoint deceleration in use, m/s²
        float gov_launch;         // start throttle limit in use, %
        // Steering speed scaling — so "the steering feels weak" is diagnosable from the portal.
        float steer_scale;        // Applied scale after rate limiting, 0..1 (1 = not scaling)
        float steer_sca_base_ms;  // Base in use (m/s), 0 = none — serialised in m/s, not km/h
        uint8_t steer_sca_src;    // Base source: 0 = none, 1 = local NVS, 2 = MOT_SPD_SCA_BASE
        float steer_test_speed_ms; // Live bench override (m/s), 0 = none in force
        float odo_km;             // Total odometer (km) — always valid, NOT gated on speed_valid
        float trip_km;            // Resettable trip distance (km) — reset is a GCS action only
        float engine_hours;       // Engine hour meter (h) — always valid, NOT gated on can_status
        float engine_trip_hours;  // Trip engine hours (h) — same, zeroed by the GCS trip reset

        // CAN bus vehicle data
        uint16_t engine_rpm;      // Engine RPM (0-16383)
        int8_t coolant_temp;      // Coolant temperature °C (-40 to +215)
        int8_t oil_temp;          // Oil temperature °C (-40 to +215)
        uint8_t throttle_position; // Throttle position % (0-100)
        uint8_t fuel_level;       // Fuel tank level % (0-100)
        uint8_t map_kpa;          // Manifold absolute pressure, kPa (0-255)
        uint16_t module_voltage_mv; // Control module supply voltage, mV
        int8_t intake_temp;       // Intake air temperature °C (-40 to +215)
        uint8_t engine_load;      // Calculated engine load % (0-100)
        bool ecu_voltage_low;     // module voltage < ECU_VOLTAGE_LOW_V (only meaningful when connected)
        String can_status;        // CAN status: "connected", "disconnected"

        // MAVLink command channel + link data
        uint16_t mav_channels[16]; // Decoded command channel values in microseconds
        float mav_cmd_rate;        // SERVO_OUTPUT_RAW command rate in Hz
        uint32_t mav_link_age;     // Time since last command frame (ms)
        uint32_t mav_heartbeat_age; // Time since last autopilot heartbeat (ms)

        // Remote-control input state (RC_CHANNELS, change add-rc-channels-remote-buttons) —
        // read-only status, no setting
        uint8_t rc_remote;        // active remote: 0 none, 1 pulse (DS-650), 2 level (TX12)
        uint8_t rc_chancount;     // last accepted RC_CHANNELS.chancount (0 = never)
        bool rc_fresh;            // RC_CHANNELS accepted within RC_CHANNELS_TIMEOUT_MS
        float rc_rate;            // measured RC_CHANNELS rate, Hz
        uint32_t rc_age;          // ms since the last accepted RC_CHANNELS (RC_CHANNELS_TIMEOUT_MS if never)
        int8_t ap_armed;          // autopilot armed: 1 armed, 0 disarmed, -1 unknown
        // Raw RC_CHANNELS µs, order CH3 CH4 CH5 CH6 (DS-650 buttons) CH9 CH10 CH11 CH12 (TX12
        // switches; CH11 display only), 0 = absent — card "MAVLink Command Channels" (1.6.5)
        uint16_t rc_ch[RC_TELEMETRY_CHANNEL_COUNT];

        // Gear transition state
        bool gear_switching;      // True if gear change in progress

        // Ignition and lighting state
        String ignition_state;    // Ignition state: "OFF", "ACC", "IGNITION", "CRANKING"
        bool is_cranking;         // True if starter motor is cranking
        uint16_t crank_dwell_ms;  // Pre-crank dwell in use (ms, 1000-8000; NVS "crank"/dwell_ms)
        uint16_t crank_max_ms;    // Starter time limit in use (ms, 2000-10000; NVS "crank"/max_ms)
        bool front_light_on;      // True if front light is on
        bool wheel_lock_on;       // True if front-wheel lock is engaged (always false when not fitted)
        bool wheel_lock_fitted;   // False on aztec: no relay behind the wheel-lock function
        uint8_t relay_test;       // Web relay test bits, bit0 = Relay_1 … bit7 = Relay_8
        bool washer_fitted;       // Headlight washer fitted switch (NVS "washer"/fitted, default off)
        bool washer_on;           // A headlight-washer pulse is running (Relay_8)
        uint32_t washer_left_ms;  // Remaining pulse time, ms (0 when none runs)
        uint16_t washer_pulse_ms; // Pulse length for the next wash (ms, 2000-20000; NVS "washer"/pulse_ms)

        // 24V boost rail (Control_v0)
        float rail_24v;           // Measured rail voltage (V, 200K/24K divider)
        bool boost_on;            // Commanded state of the boost enable line
        bool rail_low;            // Rail below RAIL_24V_LOW_THRESHOLD (warning only)

        // Board I/O expander health
        bool io_input_fault;      // Opto-input expander U10 (0x1A, I2C2) unreachable/stale
        uint8_t io_raw;           // Raw U10 input port byte of the last good read
        bool io_relay_fault;      // Relay board (I2C2 via X15) not detected / unreachable / unverified
        // Relay board selection (all static strings, stored by pointer)
        const char* relay_board;       // active board "pca9557" / "xl9535" / "tca9554" / "none"
        uint8_t relay_board_addr;      // active board 7-bit address; 0 → JSON null (relay_board "none")
        const char* relay_board_cfg;   // stored setting "auto" / "pca9557" / "xl9535" / "tca9554"
        bool relay_board_reboot;       // stored setting differs from the one used at boot
        const char* relay_board_error; // nullptr (JSON null) or both_found / none_found /
                                       // multiple_xl9535 (≥2 devices in 0x20..0x27) / cfg_mismatch /
                                       // init_failed / kind_unknown (1.6.9: XL9535 vs TCA9554 probe
                                       // inconclusive under auto)

        // Link recovery session totals + event journal size (change add-event-journal-and-link-recovery)
        uint32_t vesc_resync;     // VESC UART parser resyncs since boot
        uint32_t can_reinit;      // verified MCP2515 re-initializations of any cause since boot

        // CAN task driver health (change move-can-rx-to-interrupt), session values; emitted only
        // while the CAN task exists (can_int != nullptr), independently of can_status
        const char* can_int;      // "ok" / "dead" / "none" (static token), nullptr = no CAN task
        uint32_t can_rx_drop;     // frames dropped from the full receive queue
        uint32_t can_rx_ovr;      // MCP2515 RX0OVR / RX1OVR flags counted
        uint32_t can_rx_hwm;      // receive-queue high-water mark (frames)
        uint32_t can_tx_fail;     // frames not sent (TXB0 timeout abort, chip down)
        uint32_t can_busy_max_us; // longest CAN task RX / TX service pass, µs (commands excluded)
        uint32_t i2c_unlock;      // I2C2 bus recoveries (Wire1 restarts) since boot
        int32_t journal_bytes;    // writes on: both journal files + unflushed bytes (-1 = cannot
                                  // write to flash); writes off: RAM tail bytes
        bool journal_fs;          // journal flash-write switch (NVS journal/fs, default off)

        // Firmware information
        String firmware_version;  // Firmware version string (e.g., "1.0.0")
        String board;             // Target board name (BOARD_NAME, e.g. "Control_v0")
        const char* wifi_ssid;    // broadcast SSID WIFI_AP_SSID-XXXX (static string, stored by pointer)
        char wifi_ip[16];         // WIFI_AP_IP as a dotted string, e.g. "192.168.10.1"

        // Gear default positions (user-configurable NVS values, 0.0–100.0 %)
        float gear_default_r;     // Default servo % for REVERSE
        float gear_default_n;     // Default servo % for NEUTRAL
        float gear_default_l;     // Default servo % for LOW
        float gear_default_h;     // Default servo % for HIGH

        // Boost PID configuration
        int32_t boost_target_rpm; // RPM target for gear boost PID
        bool boost_enabled;       // Gear-change RPM boost switch in use (NVS "boost"/enabled)

        // ECU capability probe results (emitted transiently while fresh)
        bool probe_present;                 // true when the probe object should be serialized
        CANController::ProbeResults probe;  // latest probe snapshot

        // CAN sniffer results: points into the CAN controller (which outlives the broadcast)
        // while running or fresh, nullptr otherwise. A pointer, not a copy: the table is
        // ~800 bytes and this struct lives on the loop stack.
        const CANController::SniffResults* sniff;
    };

    WebPortal();
    ~WebPortal();

    /**
     * Initialize WiFi AP, web server, WebSocket, and OTA
     * @return true if initialization successful, false otherwise
     */
    bool begin();

    /**
     * Update loop - must be called periodically (e.g., in main loop)
     * Handles OTA updates and checks timeouts
     */
    void update();

    /**
     * Get the most recent web command (if any)
     * @return WebCommand structure (hasCommand = false if no command)
     */
    WebCommand getCommand();

    /**
     * Clear the current web command (after processing)
     */
    void clearCommand();

    /**
     * Broadcast telemetry data to all connected WebSocket clients
     * @param telemetry Telemetry structure with current vehicle state
     */
    void broadcastTelemetry(const Telemetry& telemetry);

    /**
     * Send response back to web client
     * @param success True if command succeeded, false if error
     * @param message Response message
     */
    void sendResponse(bool success, const String& message);

    /**
     * Get number of connected WebSocket clients
     * @return Number of active clients
     */
    uint8_t getClientCount();

    /**
     * Get WiFi AP IP address
     * @return IP address as string
     */
    String getAPIP();

    /**
     * Broadcast AP SSID with the chip suffix (WIFI_AP_SSID-XXXX). Static storage, filled
     * once in begin(); valid for the program's lifetime (empty before begin()).
     */
    static const char* getApSsid() { return apSsid_; }

private:
    static char apSsid_[33];         // WIFI_AP_SSID-XXXX (DeviceId::NAME_CAP)
    static char otaHostname_[33];    // OTA_HOSTNAME-xxxx

    AsyncWebServer server;           // Async HTTP web server
    AsyncWebSocket ws;               // WebSocket for real-time communication
    DNSServer dnsServer;             // DNS server for captive portal

    WebCommand currentCommand;       // Most recent web command
    uint32_t lastCommandTime;        // Time of last web command (for timeout)
    uint32_t lastTelemetryTime;      // Time of last telemetry broadcast

    bool otaInProgress;              // True during OTA update
    int otaUpdateType;               // Current OTA update type (U_FLASH or U_SPIFFS)
    uint32_t lastActivityTime;       // Last client activity timestamp

    /**
     * Setup WiFi Access Point
     * @return true if AP started successfully
     */
    bool setupWiFiAP();

    /**
     * Setup DNS server for captive portal
     */
    void setupDNS();

    /**
     * Setup web server routes and handlers
     */
    void setupWebServer();

    /**
     * Setup WebSocket endpoint and event handlers
     */
    void setupWebSocket();

    /**
     * Setup OTA (Over-The-Air) update handlers
     */
    void setupOTA();

    /**
     * Mount LittleFS filesystem
     * @return true if filesystem mounted successfully
     */
    bool mountFilesystem();

    /**
     * WebSocket event handler
     * @param server WebSocket server instance
     * @param client WebSocket client instance
     * @param type Event type
     * @param arg Event argument
     * @param data Event data
     * @param len Data length
     */
    void onWebSocketEvent(AsyncWebSocket* server, AsyncWebSocketClient* client,
                          AwsEventType type, void* arg, uint8_t* data, size_t len);

    /**
     * Parse JSON command from WebSocket message
     * @param data Message data
     * @param len Message length
     * @return true if command parsed successfully
     */
    bool parseWebCommand(uint8_t* data, size_t len);

    /**
     * Create JSON telemetry message
     * @param telemetry Telemetry data
     * @return JSON string
     */
    String createTelemetryJSON(const Telemetry& telemetry);

    /**
     * Create JSON response message
     * @param success Success flag
     * @param message Response message
     * @return JSON string
     */
    String createResponseJSON(bool success, const String& message);
};

#endif // WEBPORTAL_H
