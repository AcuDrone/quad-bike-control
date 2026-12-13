#ifndef MAVLINKINTERFACE_H
#define MAVLINKINTERFACE_H

#include <Arduino.h>
#include "Constants.h"
#include "TransmissionController.h"
#include "VehicleCommandLaw.h"
#include "IboosterLaw.h"
#include "AutopilotCommandLaw.h"

/**
 * @brief MAVLink 2 vehicle interface to a Pixhawk autopilot (TELEM2).
 *
 * Replaces the former S-bus transport. Decodes per-channel actuator commands
 * from the MAVLink SERVO_OUTPUT_RAW message (servo PWM microseconds) and exposes
 * the typed command API the vehicle layer consumes (steering / throttle / brake only).
 *
 * Two inbound STREAMS are requested from the learned autopilot (change
 * add-rc-channels-remote-buttons): SERVO_OUTPUT_RAW is the COMMAND stream (steering,
 * throttle/brake, isSignalValid(), the input source, the fail-safe), RC_CHANNELS (#65) feeds
 * only the remote buttons and switches (gear / ignition / arm / headlight) and is stored RAW,
 * with its own freshness that never touches the command stream. The vehicle layer decodes the
 * remote inputs (include/RcRemoteLaw.h); this transport only stores them. It also sends ONE
 * outbound command, MAV_CMD_COMPONENT_ARM_DISARM to the autopilot on the vehicle layer's
 * request, tracked through COMMAND_ACK (include/AutopilotCommandLaw.h).
 *
 * Also reports vehicle state back
 * to the MAVLink network: HEARTBEAT plus a single EFI_STATUS from this component,
 * a VFR_HUD carrying hall-sensor ground speed, the steering VESC's telemetry plus the
 * applied steering speed-scale as exactly six NAMED_VALUE_FLOAT values (STEER_POS,
 * STEER_A, VESC_V at 5 Hz; VESC_TEMP, VESC_OK, STEER_SCA at 1 Hz), the steering control
 * mode as one NAMED_VALUE_INT (STEER_MODE, 1 Hz + on change), the GCS vehicle-command
 * capabilities (QB_CAPS, every 10 s) and the applied ignition state (IGN_STATE, 1 Hz + on
 * change) as two more NAMED_VALUE_INT, plus STATUSTEXT for state
 * transitions (gear / ignition / fail-safe, and steering mode changes).
 *
 * Those six names are the project's ONE scoped exception to the "everything in the
 * field that names it, in a single EFI_STATUS" rule: the two standard ESC telemetry
 * messages (ids 290 and 291) are absent from the dialect Mission Planner decodes
 * with, so that pair never reached a consumer at all. They carry the MEASURED
 * steering position in percent of the calibrated lock-to-lock range, the VESC's
 * MOTOR current, its input voltage (the 24 V VESC supply — 7s LiFePO4 on aztec —
 * distinct from EFI_STATUS.ignition_voltage, the 12 V battery) and its FET temperature, each
 * NaN while its own source is unhealthy, plus
 * VESC_OK (1.0/0.0, never NaN) as the link flag. All five keep being sent while the
 * VESC is silent, so "VESC down" stays distinguishable from "peripheral down".
 * STEER_SCA joins them under the same exception: the steering speed-scale actually
 * applied by the vehicle layer, 0..1 and never NaN (1.0 = not scaling). See the .cpp.
 *
 * EFI_STATUS carries every value in the field that NAMES it (RPM, coolant, intake
 * air temp, manifold pressure, ECU load, measured TPS, commanded throttle, module
 * voltage), with documented exceptions in the permanently-free fields: the fuel
 * pair carries the two GEAR values — fuel_consumed = ASSUMED (commanded) gear,
 * fuel_flow = PHYSICAL (opto-sensed) gear, NaN while unknown — pt_compensation
 * carries the digital-output bitmask, and barometric_pressure / fuel_pressure carry
 * the total ODOMETER / TRIP distance in km. See the field-mapping block in the .cpp.
 *
 * Accepts exactly two inbound commands, each answered with a COMMAND_ACK: a TRIP RESET as
 * COMMAND_LONG / MAV_CMD_USER_1 with a magic param1 (the reset itself is performed by the
 * vehicle layer, which owns the counters), and the GCS VEHICLE COMMANDS as MAV_CMD_USER_2
 * (gear / ignition / headlight / diff lock / handbrake / queries — decoded here, executed by
 * the registered VehicleCommandSink, see include/VehicleCommandLaw.h). Addressing is strict
 * (this component shares the autopilot's system id).
 *
 * Also feeds the hall wheel speed to the autopilot's EKF3 as body-frame wheel
 * odometry (VISION_POSITION_DELTA). That message carries a BODY-FRAME distance
 * increment, so no heading is needed and nothing inbound is subscribed — EKF3
 * rotates it with its own attitude. The interface stays silent whenever the speed
 * validity or the direction sign is in doubt (a wrong measurement is worse than no
 * measurement).
 *
 * Subscribes READ-ONLY to two autopilot parameters through ONE shared mechanism:
 * `SPEED_MAX` (m/s) — the ONLY source of the vehicle layer's max-speed throttle
 * limiter ceiling — and `MOT_SPD_SCA_BASE` (m/s), the FALLBACK source of the steering
 * speed-scaling base. Both are polled with PARAM_REQUEST_READ and also accepted
 * unsolicited; neither is ever written back (no PARAM_SET), and both are held in RAM only.
 *
 * Also decodes the learned autopilot's HEARTBEAT flight mode (base_mode / custom_mode)
 * and exposes it, so behaviour that is only correct in MANUAL can be gated on it. The
 * mode is OBSERVED only — never commanded, requested or changed.
 *
 * The MAVLink C library headers are included only in the .cpp to keep this
 * header lightweight.
 */
class MavlinkInterface {
public:
    /**
     * @brief MAVLink link quality / liveness metrics.
     */
    struct LinkQuality {
        float    commandRate;     // Command frame rate (Hz, rolling)
        uint32_t signalAge;       // ms since last command frame
        uint32_t heartbeatAge;    // ms since last autopilot HEARTBEAT
    };

    /**
     * @brief Plain snapshot of vehicle state to report back over MAVLink.
     * Kept dependency-free so MavlinkInterface need not include CAN/relay headers.
     */
    struct StateReport {
        bool        canValid;       // CAN data fresh/valid
        uint16_t    engineRpm;      // EFFECTIVE engine RPM (tacho when fitted, CAN otherwise)
        bool        rpmValid;       // effective RPM source is TACHO or CAN (independent of canValid)
        int8_t      coolantTemp;    // °C
        const char* gearFrom;       // gear the current step is leaving "R"/"N"/"L"/"H"
        const char* gearTo;         // current step / assumed gear "R"/"N"/"L"/"H"
        bool        gearMoving;     // true while the servo is actively moving (a phase is active)
        const char* ignition;       // "OFF"/"ACC"/"IGNITION"/"CRANKING"
        bool        failsafe;       // true when in fail-safe
        uint8_t     digitalFlags;   // digital output bitmask (EFI_DIGITAL_FLAG_* in Constants.h)
        bool        speedValid;     // hall speed sensor health (independent of canValid)
        float       speedMs;        // hall-sensor ground speed, m/s (reported as VFR_HUD groundspeed)
        int8_t      intakeTemp;     // intake air temperature °C (ECU PID 0x0F)
        bool        batteryValid;   // X10 battery sense sees a battery (raw > BAT12_PRESENT_MIN_V)
        float       batteryV;       // calibrated 12 V battery voltage, V (X10 / GPIO9) —
                                    // EFI_STATUS.ignition_voltage; independent of canValid
        uint8_t     throttlePosition; // MEASURED throttle position, % (ECU PID 0x11)
        uint8_t     throttleCmdPct;   // COMMANDED (arbitrated) throttle, % 0-100 — servo output
        const char* gearPhysical;     // PHYSICALLY sensed gear "R"/"N"/"L"/"H" (opto switches),
                                      // "?" = UNKNOWN (mid-shift / ambiguous / expander fault)
        uint8_t     mapKpa;           // manifold absolute pressure, kPa (ECU PID 0x0B)
        uint8_t     engineLoad;       // ECU calculated engine load, % (ECU PID 0x04)
        int8_t      travelDirection;  // +1 forward gear, -1 reverse, 0 neutral/unknown — signs the
                                      // (unsigned) wheel speed for VISION_POSITION_DELTA. The sign
                                      // policy lives in the vehicle layer; this stays a transport.
        float       odoKm;            // TOTAL odometer, km — ALWAYS valid, never NaN: distance
                                      // already driven depends on neither CAN health nor the
                                      // current speed reading's validity
        float       tripKm;           // resettable TRIP distance, km — always valid, never NaN
        float       engineHours;      // total ENGINE HOUR METER, h — ALWAYS valid, never NaN:
                                      // accumulated running time is history. While CAN is invalid
                                      // it STOPS GROWING rather than going unknown.
        float       engineTripHours;  // resettable TRIP engine hours, h — always valid, never NaN;
                                      // 0 is a GENUINE zero after a trip reset, not "unknown"

        // --- Steering VESC driver telemetry (STEER_A / VESC_V / VESC_TEMP / VESC_OK) ----
        // Gated by the STEERING DRIVER's own link health (steerDriverOk), which is entirely
        // independent of canValid: a silent VESC does not make CAN data stale, and vice versa.
        bool        steerDriverOk;        // a valid VESC reply arrived within STEER_VESC_COMM_TIMEOUT_MS
        float       steerMotorCurrentA;   // VESC average MOTOR current, A (load/stall diagnostic —
                                          // NOT the input current drawn from the rail)
        float       steerFetTempC;        // VESC power-stage (FET) temperature, °C
        float       steerInputVoltageV;   // VESC-measured input voltage, V — the 24 V VESC supply
                                          // (7s LiFePO4 on aztec) at the load. NOT the 12 V
                                          // battery in EFI_STATUS.ignition_voltage (X10 sense)

        // --- Steering POSITION (Bosch LWS steering-angle sensor on CAN) -------------------
        // A DIFFERENT validity gate from the driver fields above: this is the shaft sensor's,
        // not the VESC's. A dead VESC does not blind the angle sensor, and an uncalibrated
        // steering does not make the VESC's electrical readings stale.
        float       steerPercent;         // MEASURED steering position: -100 (left limit) .. 0
                                          // (centre = sensor zero) .. +100 (right limit), percent
                                          // of the CALIBRATED lock-to-lock range — NOT degrees
        bool        steerSensorOk;        // CAN steering-angle sensor healthy (fault token none;
                                          // false on timeout, range_latched, zeroing, ...)
        bool        steerCalibrated;      // both limits stored — steerPercent is meaningful
                                          // only while BOTH flags are true

        // --- Steering speed scaling (STEER_SCA) -----------------------------------------
        // The scale the VEHICLE layer is actually applying to autopilot steering commands
        // after rate limiting, 0..1. NEVER NaN: 1.0 is the definite answer "not scaling",
        // and a ground station must plot it as a flat line at one, not as a gap.
        float       steerScale;

        // --- Steering control mode (STEER_MODE NAMED_VALUE_INT) ---------------------------
        // SteerMode as selected by the vehicle layer this iteration: 0 = position, 1 = rate
        // (no sensor, stick = rotation rate), 2 = blocked. Reporting only, never a control input.
        uint8_t     steerMode;

        // --- Applied ignition state (IGN_STATE NAMED_VALUE_INT) ---------------------------
        // 0 OFF, 1 ACC, 2 ON, 3 CRANKING (incl. the pre-crank dwell) — ignStateCode() of the
        // relay state. Reporting only.
        uint8_t     ignState;

        // --- Speed governor (change add-speed-governor, STATUSTEXT only) -----------------
        // govNoSpeed: the governor should act but cannot — switch on, limit present, speed
        // invalid, stick above the dead-band for GOV_NOSPEED_WARN_DELAY_MS (vehicle layer).
        // govSpeedOk: the governor is in a speed-valid governed mode this iteration — ACTIVE or
        // the low-speed direct zone LOWSPEED (add-governor-low-speed-direct-zone D10; the
        // recovery INFO needs it, and after the first pulse the mode is normally LOWSPEED).
        bool        govNoSpeed;
        bool        govSpeedOk;

        // --- Service brake (aztec iBooster, change replace-aztec-brake-with-ibooster D10) ----
        // BrakeState / IbState code (0 ASLEEP, 1 STARTING, 2 READY, 3 BRAKING, 4 RELEASING,
        // 5 LOST, 6 FAULT). STATUSTEXT only: "Brake: LOST (no iBooster)" / "Brake: FAULT
        // (iBooster)" WARNING, "Brake: OK" INFO after an announced one; at most one per 5 s.
        uint8_t     brakeState;
        // Note: oil temperature is not available from the ECU and is not reported.
        // Ground speed is NOT carried in EFI_STATUS — it comes from the hall speed
        // sensor and is reported separately via VFR_HUD.
    };

    MavlinkInterface();

    /**
     * @brief Initialize the MAVLink UART link.
     * @return true if initialization succeeds
     */
    bool begin(uint8_t rxPin = PIN_MAVLINK_RX, uint8_t txPin = PIN_MAVLINK_TX,
               uint8_t uartNum = MAVLINK_UART_NUM, uint32_t baud = MAVLINK_BAUD_RATE);

    /**
     * @brief Parse inbound bytes, refresh link timers, request the command and RC_CHANNELS
     * streams, retry / time out the outstanding autopilot command.
     * Call every loop iteration. Non-blocking.
     */
    void update();

    /**
     * @brief Send scheduled outbound telemetry (rate-limited internally).
     * @param state Current vehicle state snapshot
     */
    void report(const StateReport& state);

    // ---- Raw channel access -------------------------------------------------

    /** @brief Channel value in microseconds (1-16), 0 if invalid. */
    uint16_t getChannel(uint8_t channel) const;

    /** @brief Copy all 16 decoded channel values (µs) into a size-16 array. */
    void getRawChannels(uint16_t* channels) const;

    // ---- Mapped vehicle commands -------------------------------------------

    // Steering and throttle/brake only. Gear / ignition / light are NOT servo outputs since
    // 1.6.4: they come from the RC_CHANNELS remote inputs below and from the GCS commands.
    float getSteering() const;                       // -100..+100 (0 = center)
    float getThrottle() const;                        // 0..100 (0 = idle)
    float getBrake() const;                           // 0..100 (0 = released)

    // ---- RC_CHANNELS remote inputs (raw, never clamped) ----------------------
    //
    // Accepted from the learned autopilot only. A value outside RC_CHANNEL_VALID_MIN_US ..
    // _MAX_US (incl. 0 and UINT16_MAX) is ABSENT for every consumer. The freshness of this stream
    // never affects isSignalValid(), the input source or the fail-safe.

    /** @brief Raw chanN_raw (1-18) of the last accepted RC_CHANNELS, 0 if never / out of range. */
    uint16_t getRcChannel(uint8_t channel) const;

    /** @brief chancount of the last accepted RC_CHANNELS (0 when never received). */
    uint8_t getRcChancount() const { return rcChancount_; }

    /** @brief Monotonic count of accepted RC_CHANNELS messages (a change = a fresh sample). */
    uint32_t getRcSampleCount() const { return rcSampleCount_; }

    /** @brief True while an RC_CHANNELS was accepted within RC_CHANNELS_TIMEOUT_MS. */
    bool isRcChannelsFresh() const;

    /** @brief Measured RC_CHANNELS rate (Hz, 1 s window). */
    float getRcRate() const { return rcRate_; }

    /** @brief ms since the last accepted RC_CHANNELS (RC_CHANNELS_TIMEOUT_MS if never). */
    uint32_t getRcAgeMs() const;

    // ---- Autopilot arm / disarm (outbound COMMAND_LONG 400) ------------------

    /**
     * @brief Armed state from the learned autopilot's HEARTBEAT base_mode
     * (MAV_MODE_FLAG_SAFETY_ARMED). `known` = hasAutopilotMode(); false → unknown.
     */
    bool isAutopilotArmed(bool& known) const;

    /**
     * @brief Send MAV_CMD_COMPONENT_ARM_DISARM (param1 1 arm / 0 disarm, never the force magic)
     * to the learned autopilot and track its COMMAND_ACK (retries on no ACK, none on a rejection).
     * @return false (nothing sent) while a command is outstanding, or with no autopilot learned /
     *         link down
     */
    bool requestArmDisarm(bool arm);

    /** @brief True while an arm / disarm request is outstanding. */
    bool isArmDisarmBusy() const { return apCmd_.busy(); }

    /**
     * @brief Take the end of the last arm / disarm request, once (for the vehicle layer's journal
     * line). token 1 = arm, 0 = disarm.
     */
    bool consumeArmResult(ApCmdOutcome& out);

    // ---- Link monitoring ----------------------------------------------------

    /** @brief True if a command frame arrived within MAVLINK_CMD_TIMEOUT_MS. */
    bool isSignalValid() const;

    /**
     * @brief Monotonic count of accepted SERVO_OUTPUT_RAW command frames since boot.
     * A changed value means a fresh command; an unchanged one means getSteering() etc.
     * only re-read the last decoded channels.
     */
    uint32_t getCommandCount() const { return totalCommands_; }

    /** @brief ms since the last command frame. */
    uint32_t getSignalAge() const;

    /** @brief True if an autopilot heartbeat arrived within the heartbeat timeout. */
    bool isLinkUp() const;

    /** @brief Aggregate link metrics. */
    LinkQuality getLinkQuality() const;

    // ---- External navigation odometry ---------------------------------------

    /** @brief Count of VISION_POSITION_DELTA messages actually sent (gates passed). */
    uint32_t getOdomTxCount() const { return odomTxCount_; }

    // ---- Autopilot flight mode (decoded HEARTBEAT) --------------------------
    //
    // OBSERVED ONLY. Nothing here commands, requests or changes the autopilot's mode; it exists
    // so behaviour that is only correct in MANUAL can be gated on the mode the autopilot is
    // actually in. Stored from the LEARNED autopilot alone — a ground station on the same wire
    // must not be able to make this vehicle believe it is in a different mode.

    /**
     * @brief True when the stored flight mode can be trusted right now.
     * A heartbeat carrying it has been received since begin() AND the link is up.
     */
    bool hasAutopilotMode() const;

    /**
     * @brief Last custom_mode from the learned autopilot (0 if never received).
     * For an ArduPilot Rover, 0 means MANUAL.
     */
    uint32_t getAutopilotCustomMode() const { return customMode_; }

    /** @brief Last base_mode from the learned autopilot (0 if never received). */
    uint8_t getAutopilotBaseMode() const { return baseMode_; }

    // ---- Autopilot parameter subscription (SPEED_MAX, MOT_SPD_SCA_BASE) -----
    //
    // READ-ONLY: this interface polls PARAM_REQUEST_READ and accepts PARAM_VALUE, and never
    // sends PARAM_SET. The values are RAM-only — the vehicle layer must not persist them.
    // Both parameters share ONE table, one poll and one set of value-hygiene rules; each keeps
    // its own value, receipt time, poll timestamp and upper bound.

    /**
     * @brief True when a SPEED_MAX value can be trusted right now.
     * Received AND greater than zero (0 means "no limit") AND the link is up
     * AND the reading is younger than MAVLINK_PARAM_STALE_MS. The two staleness gates are
     * deliberate: an unplugged cable falls back within the heartbeat timeout, an autopilot
     * that is alive but has stopped answering falls back within the parameter timeout.
     */
    bool hasSpeedMaxParam() const;

    /** @brief Last accepted SPEED_MAX in m/s (0 if never received). */
    float getSpeedMaxMs() const;

    /** @brief ms since the last accepted SPEED_MAX (MAVLINK_PARAM_STALE_MS if never received). */
    uint32_t getSpeedMaxAgeMs() const;

    /**
     * @brief True when a MOT_SPD_SCA_BASE value can be trusted right now.
     * Identical rules to hasSpeedMaxParam(): received AND greater than zero (a non-positive base
     * means "no scaling" both to ArduPilot and to this vehicle) AND the link is up AND the
     * reading is younger than MAVLINK_PARAM_STALE_MS.
     */
    bool hasSpdScaBaseParam() const;

    /** @brief Last accepted MOT_SPD_SCA_BASE in m/s (0 if never received). */
    float getSpdScaBaseMs() const;

    /** @brief ms since the last accepted MOT_SPD_SCA_BASE (MAVLINK_PARAM_STALE_MS if never received). */
    uint32_t getSpdScaBaseAgeMs() const;

    // ---- Inbound commands (COMMAND_LONG) ------------------------------------

    /**
     * @brief Take a pending trip-reset request, clearing it.
     *
     * The transport validates and acknowledges the COMMAND_LONG and latches the request here;
     * the VEHICLE layer consumes it and performs the reset, because this transport must not
     * hold a SpeedSensor& (see the layering rule in openspec/project.md).
     *
     * @return true exactly once per accepted MAV_CMD_USER_1 trip reset
     */
    bool consumeTripResetRequest();

    /**
     * @brief Register the executor of the GCS vehicle commands (MAV_CMD_USER_2).
     *
     * Call once after the vehicle layer is up. Without a sink every MAV_CMD_USER_2 is answered
     * UNSUPPORTED (the pre-1.5.30 behaviour) and no QB_CAPS is sent.
     * @param sink        executes validated function commands (param1 1-6)
     * @param capsMask    capability bitmask at boot (VCMD_CAP_*; bit6 may change later,
     *                    setVehicleCapsMask())
     * @param hwVersion   hardware version code (hardwareVersionCode())
     */
    void setVehicleCommandSink(VehicleCommandSink* sink, uint16_t capsMask, int32_t hwVersion);

    /**
     * @brief Hand over a capability mask that changed at runtime (bit6, the washer fitted
     * switch). On a change the caps query answers it at once and QB_CAPS is sent on the next
     * report(), the VCMD_CAPS_TX_MS period restarting from there. No-op when unchanged.
     */
    void setVehicleCapsMask(uint16_t capsMask);

private:
    HardwareSerial* serial_;

    // Decoded command channels (microseconds)
    uint16_t channels_[16];

    // Link tracking
    uint32_t lastCmdTime_;
    uint32_t totalCommands_;
    uint32_t lastHeartbeatTime_;
    bool      heartbeatSeen_;

    // Command-rate rolling estimate
    uint32_t rateWindowStart_;
    uint32_t rateWindowCount_;
    float    lastCmdRate_;

    // Body-frame wheel odometry (VISION_POSITION_DELTA)
    int64_t  lastOdomTimeUs_;      // esp_timer_get_time() of the last send; 0 = baseline invalid
    uint32_t lastOdomDtMs_;        // last transmitted integration interval (ms) — debug only
    uint32_t odomTxCount_;         // VISION_POSITION_DELTA messages sent

    // Autopilot addressing (learned from HEARTBEAT)
    uint8_t targetSystem_;
    uint8_t targetComponent_;
    bool     targetKnown_;
    uint32_t lastStreamRequestTime_;   // millis() of last SET_MESSAGE_INTERVAL request (0 = none)
    uint32_t targetLearnedMs_;         // millis() the autopilot was learned (0 = not yet)

    // Autopilot flight mode, from the LEARNED autopilot's HEARTBEAT only (RAM-only)
    uint8_t  baseMode_;                // last base_mode (0 = never received)
    uint32_t customMode_;              // last custom_mode (0 = never received; Rover 0 = MANUAL)
    bool     modeReceived_;            // a heartbeat carrying a mode has arrived since begin()
    uint32_t modeRxMs_;                // millis() of that heartbeat (0 = none)

    // Autopilot parameter subscription table (RAM-only, never persisted). TWO entries sharing
    // ONE poll, ONE PARAM_VALUE handler and ONE set of value-hygiene rules — a second copy of
    // those rules is exactly how one of them ends up missing the param_id termination fix.
    enum : uint8_t {
        PARAM_IDX_SPEED_MAX    = 0,    // SPEED_MAX (m/s) — the throttle limiter's only ceiling
        PARAM_IDX_SPD_SCA_BASE = 1,    // MOT_SPD_SCA_BASE (m/s) — steering scale base, fallback
        PARAM_COUNT            = 2
    };
    struct SubscribedParam {
        const char* id;                // exact param_id string to match and to request
        float       maxMs;             // upper bound, m/s; above this → rejected
        float       valueMs;           // last accepted value, m/s (NAN = never received)
        uint32_t    rxMs;              // millis() of the last accepted value (0 = none)
        uint32_t    lastRequestMs;     // millis() of the last PARAM_REQUEST_READ (0 = none)
    };
    SubscribedParam params_[PARAM_COUNT];

    // Outbound scheduling
    uint32_t lastHeartbeatTx_;
    uint32_t lastReportTx_;
    uint32_t lastSteerSlowTx_;         // VESC_TEMP / VESC_OK ride their own 1 Hz timer, not the
                                       // report tick
    uint32_t lastStatustextTx_;

    // Inbound trip reset, latched here and performed by the vehicle layer
    bool     tripResetPending_;        // set by an accepted MAV_CMD_USER_1, cleared on consumption

    // Steering control mode (STEER_MODE NAMED_VALUE_INT + mode STATUSTEXT)
    uint8_t  lastSteerModeTx_;         // value last sent as STEER_MODE (0xFF = none yet)
    uint8_t  lastSteerModeAnnounced_;  // mode last announced by STATUSTEXT (0xFF = baseline pending)

    // Speed governor no-speed STATUSTEXT (change add-speed-governor, design D11)
    bool     govWarnPrev_;             // govNoSpeed in the previous report
    bool     govWarnPending_;          // WARNING due (rising edge or repeat), held by the limiter
    bool     govInfoPending_;          // recovery INFO due, held by the limiter
    uint32_t govWarnLastTx_;           // millis() of the last WARNING sent (0 = none this episode)

    // Service brake STATUSTEXT decision (IboosterLaw.h ibStatustextStep(), design D10)
    IbTextState brakeText_;

    // GCS vehicle commands (MAV_CMD_USER_2) + QB_CAPS / IGN_STATE broadcasts
    VehicleCommandSink* vcmdSink_;     // nullptr = not registered → USER_2 answered UNSUPPORTED
    uint16_t vcmdCaps_;                // capability bitmask: bits 0-5 fixed at boot, bit6 runtime (washer fitted)
    int32_t  vcmdHwVersion_;           // hardware version code, fixed at boot
    uint32_t lastCapsTx_;              // millis() of the last QB_CAPS
    bool     capsSentOnce_;            // the first QB_CAPS goes out on the first report()
    uint8_t  lastIgnStateTx_;          // value last sent as IGN_STATE (0xFF = none yet)

    // RC_CHANNELS (#65) — remote buttons / switches, RAW, learned autopilot only
    uint16_t rcChannels_[18];          // chan1_raw..chan18_raw as received (0 = never)
    uint8_t  rcChancount_;             // chancount of the last accepted message (0 = never)
    uint32_t rcLastRxMs_;              // millis() of the last accepted message
    uint32_t rcSampleCount_;           // accepted messages since boot (0 = never)
    uint32_t rcRateWindowCount_;       // messages in the current 1 s rate window
    float    rcRate_;                  // measured rate, Hz

    // Outbound MAV_CMD_COMPONENT_ARM_DISARM with COMMAND_ACK tracking (one slot)
    ApCmdTracker apCmd_;
    bool     apArmResultPending_;      // apCmd_.outcome() not yet taken by consumeArmResult()

    // Change detection for STATUSTEXT
    char     lastGear_[4];
    char     lastIgnition_[12];
    bool     lastFailsafe_;
    bool     stateInitialized_;

    // Message handlers. handleHeartbeat takes DECODED scalars (the handleServoOutputRaw
    // pattern) so this header stays free of the mavlink C library headers.
    void handleHeartbeat(uint8_t sysid, uint8_t compid, uint8_t baseMode, uint32_t customMode);
    void handleServoOutputRaw(const uint16_t* servoUs);
    void handleRcChannels(uint8_t sysid, uint8_t compid, const uint16_t* chanUs, uint8_t chancount);
    void requestCommandStreams();
    void sendArmDisarm();               // (re)send the outstanding apCmd_ COMMAND_LONG
    void onApCmdDone();                 // log the end of apCmd_ once and latch it for the vehicle layer
    void sendStatusText(uint8_t severity, const char* text);

    // Send one NAMED_VALUE_FLOAT (251) from this component. `name` is a plain C string and is
    // ZERO-PADDED into a local 10-byte buffer before packing — the library's pack helper copies
    // exactly 10 bytes and a shorter literal would over-read. Takes DECODED scalars so this
    // header stays free of the mavlink C library headers.
    void sendNamedFloat(uint32_t nowMs, const char* name, float value);

    // Send one NAMED_VALUE_INT (252) from this component, same zero-padding rule as above.
    void sendNamedInt(uint32_t nowMs, const char* name, int32_t value);

    // Autopilot parameter subscription. Takes DECODED scalars (like handleServoOutputRaw) so
    // this header stays free of the mavlink C library headers. One handler for the whole table:
    // the incoming param_id is matched against every entry.
    void handleParamValue(uint8_t sysid, uint8_t compid, const char* paramId, float value);
    void requestParam(uint8_t index);

    // Shared accessors behind the per-parameter public ones above. Identical rules for every
    // table entry: received AND > 0 AND link up AND younger than MAVLINK_PARAM_STALE_MS.
    bool     hasParam(uint8_t index) const;
    float    getParamMs(uint8_t index) const;
    uint32_t getParamAgeMs(uint8_t index) const;

    // Inbound COMMAND_LONG. Takes DECODED scalars for the same reason as handleParamValue, so
    // this header stays free of the mavlink C library headers. Addressing is strict: this
    // component shares the autopilot's system id, so only an exact target_system/target_component
    // match is handled and a broadcast is ignored WITHOUT an ACK.
    void handleCommandLong(uint8_t sysid, uint8_t compid, uint8_t targetSys, uint8_t targetComp,
                           uint16_t command, float param1, float param2);

    // MAV_CMD_USER_2: decode, run the query or the sink, return the ACK fields.
    void handleVehicleCommand(uint8_t sysid, uint8_t compid, float param1, float param2,
                              uint8_t& result, uint8_t& progress, int32_t& resultParam2);

    // One COMMAND_ACK to the requester.
    void sendCommandAck(uint16_t command, uint8_t result, uint8_t progress, int32_t resultParam2,
                        uint8_t targetSys, uint8_t targetComp);

    // Wheel speed as an EKF-fusable body-frame distance increment (gated — see the .cpp)
    void sendVisionPositionDelta(const StateReport& state);

    // Map a gear name ("R"/"N"/"H"/"L") to its physical-sequence value [-1,0,1,2].
    // unknownValue is returned for a null or unrecognised name: the ASSUMED-gear path
    // keeps the 0.0f (NEUTRAL) default, the PHYSICAL-gear path passes NAN so "cannot
    // tell" is never reported as a real gear.
    static float encodeGear(const char* gear, float unknownValue = 0.0f);

    // Mapping helpers (identical math to the former S-bus path)
    uint16_t clampUs(uint16_t valueUs) const;
    float applyDeadband(float value, float center, float deadband) const;
    float mapToPercentage(uint16_t valueUs, uint16_t minUs, uint16_t maxUs) const;
    float mapToPercentageBidirectional(uint16_t valueUs, uint16_t minUs,
                                       uint16_t centerUs, uint16_t maxUs) const;
};

#endif // MAVLINKINTERFACE_H
