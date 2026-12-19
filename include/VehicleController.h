#ifndef VEHICLE_CONTROLLER_H
#define VEHICLE_CONTROLLER_H

#include <Arduino.h>
#include "Constants.h"
#include "ServoController.h"
#include "ThrottleController.h"
#include "SteeringController.h"
#include "BTS7960Controller.h"
#include "TransmissionController.h"
#include "WebPortal.h"
#include "MavlinkInterface.h"
#include "RelayController.h"
#include "BoardInputs.h"
#include "BrakeCurrentSense.h"
#include "CANController.h"
#include "SpeedSensor.h"
#include "EngineHourMeter.h"
#include "SpeedLimiterLaw.h"
#include "SpeedGovernorLaw.h"
#include "VehicleCommandLaw.h"
#include "RcRemoteLaw.h"
#include "CrankLaw.h"

/**
 * @brief Vehicle control coordination layer
 *
 * Handles input source priority (MAVLINK > WEB > FAILSAFE), processes commands,
 * and coordinates all vehicle actuators (steering, throttle, brake, transmission).
 */
class VehicleController : public VehicleCommandSink {
public:
    VehicleController(SteeringController& steering,
                      ThrottleController& throttle,
                      TransmissionController& transmission,
                      BTS7960Controller& brake,
                      MavlinkInterface& mavlink,
                      RelayController& relayController,
                      BoardInputs& boardInputs,
                      SpeedSensor& speedSensor,
                      BrakeCurrentSense& brakeSense);

    /**
     * @brief Record that the 24V boost rail was enabled in setup() and prepare the
     * rail ADC. `main.cpp` drives `PIN_BOOST_EN` HIGH as its first hardware action;
     * this starts the startup grace window and the sampling schedule.
     */
    void initBoostRail();

    /**
     * @brief Load the engine hour meter from NVS. Call once from setup().
     * Cannot live in the constructor: this controller is a global built before NVS is ready.
     */
    void initEngineHourMeter();

    /**
     * @brief Initialize CAN controller
     * @return true if initialization successful
     */
    bool initCAN();

    /**
     * @brief Update control loop - call every loop iteration
     */
    void update();

    /**
     * @brief Set current input source
     * @param source Input source (MAVLINK, WEB, or FAILSAFE)
     */
    void setInputSource(InputSource source);

    /**
     * @brief Get current input source
     * @return Current input source
     */
    InputSource getInputSource() const { return currentInputSource_; }

    /**
     * @brief Latched web-control override. When engaged, MAVLink commands are ignored and
     * all control comes from the web portal. Not persisted (boots false = MAVLink in charge).
     * Engaging snaps to a safe state (throttle idle, hold steering/gear/brake).
     */
    void setWebControl(bool on);
    bool isWebControl() const { return webControl_; }

    /**
     * @brief Process web command from web portal
     * @param cmd Web command structure
     * @param webPortal Reference to web portal for sending responses
     */
    void processWebCommand(const WebPortal::WebCommand& cmd, WebPortal& webPortal);

    /**
     * @brief Get current gear as string (R/N/L/H)
     * @return Gear string
     */
    String getCurrentGearString() const;

    /**
     * @brief Direction of travel implied by the gearbox: +1 forward, -1 reverse, 0 unknown.
     *
     * Signs the (unsigned) wheel-speed reading for the MAVLink external-navigation
     * velocity. Derived from the PHYSICAL gear (the opto switches), never from the
     * assumed/commanded one: the transmission command path is sensorless and time-based,
     * and an assumption must never sign a measurement the autopilot's EKF will fuse.
     * An ambiguous or faulted reading yields 0, which suppresses the sample.
     * @return +1 (LOW/HIGH), -1 (REVERSE) or 0 (NEUTRAL/UNKNOWN)
     */
    int8_t getTravelDirection() const;

    /**
     * @brief Get the current target/step gear as string (R/N/L/H).
     * During a multi-step sequence this is the gear currently being moved to.
     * @return Gear string
     */
    String getTargetGearString() const;

    /**
     * @brief Get the gear the current step is moving away from, as string (R/N/L/H).
     * @return Gear string
     */
    String getFromGearString() const;

    /**
     * @brief Get steering percentage
     * @return Steering percentage (-100 to +100)
     */
    float getSteeringPercent() const { return steering_.getSteeringPercent(); }

    /**
     * @brief Get steering controller reference
     */
    SteeringController& getSteering() { return steering_; }

    /**
     * @brief Steering controller (const access for telemetry)
     */
    const SteeringController& getSteering() const { return steering_; }

    /**
     * @brief Get current throttle servo pulse width (µs)
     */
    uint16_t getThrottleUs() const { return throttle_.getCurrentUs(); }

    /**
     * @brief Get the commanded throttle as a percent of the calibrated window (0-100).
     * Derived from the servo's live pulse width, so this is the ARBITRATED output —
     * whatever actually won among autopilot command, web command, gear-change boost
     * override, speed-limit cap and fail-safe idle — not any single input's demand.
     */
    uint8_t getThrottlePercent() const { return throttle_.usToPercent(throttle_.getCurrentUs()); }

    /**
     * @brief Get calibrated throttle idle/full endpoints (µs) and calibration state
     */
    uint16_t getThrottleIdleUs() const { return throttle_.getIdleUs(); }
    uint16_t getThrottleFullUs() const { return throttle_.getFullUs(); }
    bool isThrottleCalibrating() const { return throttle_.isCalibrating(); }

    /**
     * @brief Get transmission controller reference
     * @return Reference to transmission controller
     */
    TransmissionController& getTransmission() { return transmission_; }
    const TransmissionController& getTransmission() const { return transmission_; }

    /**
     * @brief Check the brake "fully released" endstop (opto input In5).
     *
     * Read from the `BoardInputs` snapshot — never a `digitalRead()` and never an
     * I2C transaction of its own. A stale snapshot returns false ("not confirmed
     * released"), so a retraction never stops early on a failed read; it stays bounded by
     * the retract time bound (BRAKE_RETRACT_LIMIT_FACTOR × travel_ms, since 1.6.10), exactly as
     * with a sensor that never asserts (In5 is broken on the quad).
     *
     * @return true only if the endstop is confirmed reached
     */
    bool isBrakeReleased() const {
        BoardInputs::Snapshot snap = boardInputs_.getSnapshot();
        return snap.valid && snap.brakeReleased;
    }

    /** @brief Current open-loop brake position estimate, 0–100 % (telemetry `brake_pct`) */
    float getBrakePositionPct() const { return currentBrakePosition_; }
    /** @brief Brake full travel time in use, ms (NVS "brake"/travel_ms, default BRAKE_FULL_TRAVEL_TIME) */
    uint16_t getBrakeTravelMs() const { return brakeTravelMs_; }
    /** @brief Brake hold drive in use, PWM 0–100 on the 0–255 scale, 0 = no push (NVS "brake"/hold_pwm) */
    uint8_t getBrakeHoldPwm() const { return brakeHoldPwm_; }
    /** @brief Brake motor current sense + stroke recorder (telemetry brake_is_* / brake_rec) */
    BrakeCurrentSense& brakeSense() { return brakeSense_; }
    /** @brief A bench test stroke is running (updateBrakeControl() bypassed) */
    bool isBrakeTestActive() const { return brakeTestActive_; }
    /** @brief Brake target in force, 0–100 % (the applyBrake() value) */
    float getBrakeTargetPct() const { return currentBrakeTarget_; }
    /** @brief Drive last sent to the brake BTS7960, −255…255 (+ = extend) */
    int16_t getBrakeDrive() const { return brake_.lastSpeed(); }
    /** @brief Why the last bench test stroke ended (static token, "" before the first) and how long it ran */
    const char* getBrakeTestEndReason() const { return brakeTestEndWhy_; }
    uint32_t getBrakeTestRanMs() const { return brakeTestRanMs_; }
    /** @brief ms left of the running test stroke (0 when none) */
    uint32_t getBrakeTestMsLeft() const {
        if (!brakeTestActive_) return 0;
        const uint32_t el = millis() - brakeTestStartMs_;
        return el >= brakeTestMs_ ? 0 : brakeTestMs_ - el;
    }

    /**
     * @brief USB brake bench console (src/BrakeDiag.cpp): start a bench test stroke. The caller
     * has already applied the USB gating (not MAVLink, no gear change, standstill) and the ranges
     * (dutyPct −100…100 non-zero, ms BRAKE_TEST_MS_MIN…MAX). Same stroke as the web brake_test:
     * recorder armed, updateBrakeControl() bypassed, estimate 100 % afterwards, aborted by
     * set_brake, a source change or fail-safe entry.
     */
    void startBrakeTestUsb(int32_t dutyPct, uint32_t ms);
    /** @brief Abort a running test stroke (USB console). @return true if one was running */
    bool abortBrakeTest(const char* why) { return endBrakeTest(why); }
    /**
     * @brief USB brake bench console: set the normal brake target through applyBrake() — the
     * path the web slider uses. A running test stroke is aborted first, as by the web set_brake.
     */
    void setBrakeTargetUsb(float pct);

    /**
     * @brief Set the brake full travel time / hold drive. Validated (BrakeLaw.h), persisted to
     * NVS "brake" FIRST, then applied; false (value in use unchanged) on an invalid value or a
     * failed NVS write. A new travel time changes the estimate's rate from the next
     * updateBrakeControl() without rescaling the estimate; a new hold applies at the next hold cycle.
     */
    bool setBrakeTravelMs(uint16_t ms);
    bool setBrakeHoldPwm(uint8_t pwm);

    /** @brief Pre-crank dwell in use, ms (NVS "crank"/dwell_ms, default ACC_PRECRANK_DWELL_MS) */
    uint16_t getCrankDwellMs() const { return crankDwellMs_; }

    /**
     * @brief Set the pre-crank dwell (time the ignition / ECU line is powered before the starter
     * engages on an auto-crank). Validated (CrankLaw.h, 1000–8000 ms), persisted to NVS "crank"
     * FIRST, then handed to RelayController::setPrecrankDwellMs(); false (value in use
     * unchanged) on an invalid value or a failed NVS write. Applies to an armed crank from the
     * next loop, without restarting the dwell clock.
     */
    bool setCrankDwellMs(uint16_t ms);

    /** @brief Starter time limit in use, ms (NVS "crank"/max_ms, default CRANKING_TIMEOUT) */
    uint16_t getCrankMaxMs() const { return crankMaxMs_; }

    /**
     * @brief Set the starter time limit per start attempt. Validated (CrankLaw.h,
     * 2000–10000 ms), persisted to NVS "crank" FIRST, then handed to
     * RelayController::setCrankMaxMs(); false (value in use unchanged) on an invalid value
     * or a failed NVS write. A running attempt keeps the limit it latched; the next attempt
     * uses the new value.
     */
    bool setCrankMaxMs(uint16_t ms);

    // ---- Headlight washer (Relay_8, change add-headlight-washer-relay) ----

    /** @brief Washer fitted switch (NVS "washer"/fitted, missing = false) */
    bool isWasherFitted() const { return relayController_.isWasherFitted(); }

    /**
     * @brief Set the washer fitted switch: persisted to NVS "washer" FIRST, then applied at once
     * (RelayController::setWasherFitted(); off ends a running pulse). The capability bit6 follows
     * through getVehicleCapsMask() (main.cpp hands it to MavlinkInterface every loop).
     * @return false (switch unchanged) on a failed NVS write
     */
    bool setWasherFitted(bool fitted);

    /** @brief Washer pulse length for the next wash, ms (NVS "washer"/pulse_ms, default 3000) */
    uint16_t getWasherPulseMs() const { return relayController_.getWasherPulseMs(); }

    /**
     * @brief Set the washer pulse length. Validated (WasherLaw.h, 2000–20000 ms), persisted to
     * NVS "washer" FIRST, then handed to RelayController::setWasherPulseMs(); applies from the
     * next wash. false (value in use unchanged) on an invalid value or a failed NVS write.
     */
    bool setWasherPulseMs(uint16_t ms);

    /** @brief True while a washer pulse runs */
    bool isWasherOn() const { return relayController_.isWasherOn(); }

    /** @brief Remaining time of the running washer pulse, ms (0 when none) */
    uint32_t getWasherRemainingMs() const { return relayController_.getWasherRemainingMs(); }

    /** @brief Latest averaged 24V rail voltage (V) */
    float getRail24V() const { return rail24V_; }

    /** @brief Commanded state of the 24V boost enable line */
    bool isBoostOn() const { return boostEnabled_; }

    /** @brief True when the rail is below RAIL_24V_LOW_THRESHOLD (warning only) */
    bool isRailLow() const { return railLow_; }

    /** @brief Opto-input expander fault state (telemetry `io_input_fault`) */
    bool isInputFault() const { return boardInputs_.isFaulted(); }

    /** @brief Raw opto-input port byte of the last good read (telemetry `io_raw`) */
    uint8_t getInputRaw() const { return boardInputs_.getRawInputs(); }

    /** @brief Relay expander fault state (telemetry `io_relay_fault`) */
    bool isRelayFault() const { return relayController_.isFaulted(); }

    /** @brief Active relay board token "pca9557" / "xl9535" / "tca9554" / "none" (telemetry `relay_board`) */
    const char* getRelayBoardToken() const { return relayBoardKindToken(relayController_.getBoardKind()); }

    /** @brief Active relay board 7-bit address; 0 when none (telemetry `relay_board_addr`, null then) */
    uint8_t getRelayBoardAddress() const { return relayController_.getBoardAddress(); }

    /** @brief Stored relay board setting "auto" / "pca9557" / "xl9535" / "tca9554" (telemetry `relay_board_cfg`) */
    const char* getRelayBoardCfgToken() const { return relayBoardSettingToken(relayController_.getStoredSetting()); }

    /** @brief Stored setting differs from the boot one (telemetry `relay_board_reboot`) */
    bool isRelayBoardRebootPending() const { return relayController_.isBoardRebootPending(); }

    /** @brief Relay board error token, nullptr when none (telemetry `relay_board_error`; kind_unknown since 1.6.9) */
    const char* getRelayBoardErrorToken() const { return relayBoardErrorToken(relayController_.getBoardError()); }

    /**
     * @brief Get vehicle data from CAN bus
     * @return VehicleData structure with engine RPM, speed, temperatures, etc.
     */
    CANController::VehicleData getVehicleData() const { return canController_.getVehicleData(); }

    /** @brief Completed MCP2515 re-initializations of any cause since boot (telemetry / journal) */
    uint32_t getCanReinitCount() const { return canController_.getReinitCount(); }

    /** @brief CAN task health: INT state and loss / load counters (telemetry, move-can-rx-to-interrupt) */
    CANController::DriverStats getCanDriverStats() const { return canController_.getDriverStats(); }

    /**
     * @brief Get the latest ECU capability probe snapshot (for telemetry)
     */
    CANController::ProbeResults getProbeResults() const { return canController_.getProbeResults(); }

    /**
     * @brief Latest CAN sniffer snapshot (reference into the CAN controller, for telemetry)
     */
    const CANController::SniffResults& getSniffResults() const { return canController_.getSniffResults(); }

    /**
     * @brief Hall-sensor vehicle speed (m/s) and its health flag.
     * Independent of CAN status — a CAN outage does not blank these.
     */
    float getVehicleSpeedMs() const { return speedSensor_.getSpeedMs(); }
    bool isVehicleSpeedValid() const { return speedSensor_.isValid(); }

    /** @brief Speed-sensor calibration (telemetry / web UI) */
    uint16_t getSpeedPulsesPerRev() const { return speedSensor_.getPulsesPerRev(); }
    /** @brief Running pulse total since boot, for the web ppr measurement; counts up in either rotation direction */
    uint32_t getSpeedPulseTotal() const { return speedSensor_.getPulseTotal(); }
    float getSpeedWheelCircumferenceMm() const { return speedSensor_.getWheelCircumferenceMm(); }

    /**
     * @brief Distance counters in km (telemetry / MAVLink). READ-ONLY.
     * Always valid — distance already driven depends on neither CAN health nor the current
     * speed reading's validity. The odometer is a vehicle-lifetime counter with no reset path;
     * the trip counter is cleared only by an acknowledged MAVLink trip-reset command.
     */
    float getOdoKm() const { return speedSensor_.getOdoKm(); }
    float getTripKm() const { return speedSensor_.getTripKm(); }

    /**
     * @brief Engine hour meter ("мотогодини"). READ-ONLY.
     * Always valid: the TOTAL only ever increases and has NO reset path on any interface
     * (no command, no web control, no constant — only an NVS erase); the TRIP total
     * ("мотогодини місії") counts in lockstep with it and is zeroed only by the SAME
     * latched trip reset that clears the trip DISTANCE. Both stop growing rather than going
     * unknown while CAN data is invalid.
     */
    uint64_t getEngineSeconds() const { return engineHours_.getEngineSeconds(); }
    float getEngineHours() const { return engineHours_.getEngineHours(); }
    uint64_t getEngineTripSeconds() const { return engineHours_.getTripSeconds(); }
    float getEngineTripHours() const { return engineHours_.getTripHours(); }

    /**
     * @brief The ceiling the limiter is enforcing, in m/s. 0 = NO LIMIT.
     *
     * There is exactly one source: the autopilot's `SPEED_MAX` parameter, held in RAM only
     * (never persisted — there is no local ceiling any more). When no usable value is
     * available — never received, zero, out of range, stale, or the link is down — this
     * returns 0 and the limiter does nothing, exactly as ArduPilot reads `SPEED_MAX = 0`.
     */
    float getSpeedLimitMs() const;

    /**
     * @brief Throttle ceiling the limiter is currently applying (%, 100 = inactive): the
     * proportional taper plus the integral trim, after the floor/100 clamps and the slew.
     */
    float getSpeedLimitCeilingPct() const { return limiter_.ceilPct; }

    /**
     * @brief Speed-limiter throttle floor in use (%, 0 = calibrated idle), NVS "speed"/thr_floor
     */
    float getSpeedLimitFloorPct() const { return limiterFloorPct_; }

    /**
     * @brief Speed-limiter ceiling slew in use (%/s, both directions), NVS "speed"/thr_slew
     */
    float getSpeedLimitSlewPctS() const { return limiterSlewPctS_; }

    /**
     * @brief Throttle opening rate limit in use (%/s, 0 = off), NVS "throttle"/open_slew
     */
    float getThrottleOpenSlewPctS() const { return throttle_.getOpenSlewPctS(); }

    /**
     * @brief Live saturation: ceiling at the floor while the speed stays more than
     * SPEED_LIMIT_SAT_MARGIN_MS above the limit, continuously for SPEED_LIMIT_SAT_HOLD_MS.
     */
    bool isSpeedLimitSaturated() const { return satActive_; }

    /**
     * @brief Saturation display hold: true while saturated and for SPEED_LIMIT_SAT_UI_HOLD_MS
     * after it last cleared. Evaluated from millis() at call time, so the hold expires on time
     * even while applySpeedLimit() is not being called.
     */
    bool isSpeedLimitSatHeld() const {
        return satActive_ ||
               (satClearedMs_ != 0 && (millis() - satClearedMs_) < SPEED_LIMIT_SAT_UI_HOLD_MS);
    }

    // ---- Speed governor (change add-speed-governor) — read-only, for telemetry / GCS ----
    bool  isGovEnabled() const { return govEnabled_; }
    GovMode getGovMode() const { return govMode_; }
    const char* getGovStateToken() const { return govModeToken(govMode_); }
    /** @brief Ramped setpoint (m/s), 0 when not ACTIVE */
    float getGovSetpointMs() const { return (govMode_ == GovMode::ACTIVE) ? gov_.spMs : 0.0f; }
    /** @brief Governor output (%), 0 when not ACTIVE */
    float getGovOutputPct() const { return (govMode_ == GovMode::ACTIVE) ? gov_.outPct : 0.0f; }
    float getGovKp() const { return govKp_; }
    float getGovKi() const { return govKi_; }
    float getGovAccMs2() const { return govAccMs2_; }
    float getGovDecMs2() const { return govDecMs2_; }
    float getGovLaunchPct() const { return govLaunchPct_; }
    /** @brief At-idle saturation display hold (design D6), the limiter's shape and constants */
    bool isGovSatHeld() const {
        return govSatActive_ ||
               (govSatClearedMs_ != 0 && (millis() - govSatClearedMs_) < SPEED_LIMIT_SAT_UI_HOLD_MS);
    }
    /** @brief GCS no-speed flag (design D11): NOSPEED with the stick above the dead-band ≥ 2 s */
    bool isGovNoSpeedWarn() const { return govNoSpeedWarn_; }

    /**
     * @brief Where the steering speed-scaling base in use came from.
     * Reported to the portal so "the steering feels weak" can be diagnosed without a console.
     */
    enum class SteerScaleSource : uint8_t {
        NONE = 0,       // no base at all — not scaling
        LOCAL = 1,      // the ESP32's own NVS value (steer_sca_base)
        AUTOPILOT = 2   // the autopilot's MOT_SPD_SCA_BASE
    };

    /**
     * @brief The steering speed-scaling base in use, m/s. 0 = none, i.e. no scaling.
     *
     * Local NVS value first, the autopilot's `MOT_SPD_SCA_BASE` second, nothing third. The
     * priority is fixed and one-directional: there is no arbitration and no compile-time
     * default, because a base nobody chose would silently restrict the steering of an
     * unconfigured vehicle.
     */
    float getSteerScaleBaseMs() const;

    /** @brief Source of the base returned by getSteerScaleBaseMs(). */
    SteerScaleSource getSteerScaleSource() const;

    /**
     * @brief The scale actually applied to autopilot steering commands after rate limiting,
     * 0..1. ALWAYS finite and never NaN — 1.0 is the definite answer "not scaling".
     */
    float getSteerScale() const { return steerScaleApplied_; }

    /**
     * @brief Steering control mode selected in the latest update() (SteerRate.h):
     * POSITION while the steering sensor is healthy; RATE while it is not, the source is
     * MAVLink and the autopilot is in MANUAL (or its mode is unknown/stale); BLOCKED otherwise.
     */
    SteerMode getSteerMode() const { return steerMode_; }

    /**
     * @brief Live bench test-speed override in m/s, 0 when none is in force.
     * RAM only, never persisted, and it reaches NOTHING but the steering-scale calculation.
     */
    float getSteerTestSpeedMs() const;

    /**
     * @brief Set ignition state with safety interlocks
     * @param state Ignition state string (OFF/ACC/IGNITION/START)
     * @param errorMsg Output parameter for error message if operation fails
     * @return true if ignition state changed successfully, false if rejected by safety interlock
     */
    bool setIgnitionState(const String& state, String& errorMsg);

    /**
     * @brief Get current ignition state
     * @return Current ignition state (OFF/ACC/IGNITION/CRANKING)
     */
    RelayController::IgnitionState getIgnitionState() const { return relayController_.getIgnitionState(); }

    /**
     * @brief Set front light state
     * @param on true to turn light on, false to turn off
     */
    void setFrontLight(bool on);

    /**
     * @brief Get current front light state
     * @return true if light is on, false if off
     */
    bool getFrontLight() const { return relayController_.getFrontLight(); }

    /**
     * @brief Set front-wheel lock state (NOT fitted on aztec — a LOCK is rejected)
     * @param locked true to engage the lock, false to release
     * @return false if the request could not be honoured
     */
    bool setWheelLock(bool locked);

    /**
     * @brief Get current front-wheel lock state
     * @return true if locked (always false on aztec)
     */
    bool getWheelLock() const { return relayController_.getWheelLock(); }

    /** @brief True if the front-wheel lock is fitted (false on aztec) */
    bool isWheelLockFitted() const { return RelayController::isWheelLockFitted(); }

    // ---- GCS vehicle commands (MAV_CMD_USER_2, change add-gcs-vehicle-commands) -------------

    /**
     * @brief Execute one validated GCS function command (param1 1-6) and report the outcome.
     * Called by MavlinkInterface inside its update(), i.e. before this loop's setInputSource();
     * "under MAVLink control" therefore also requires a valid command stream (design D4).
     */
    VehicleCmdOutcome executeVehicleCommand(VehicleCmdFunction fn, int32_t value) override;

    /**
     * @brief Active remote for telemetry / the journal: NONE while RC_CHANNELS is not fresh,
     * else classified from its chancount (rcRemoteKind()). Independent of the input source.
     */
    RcRemoteKind getRcRemoteKind() const {
        return mavlink_.isRcChannelsFresh() ? rcRemoteKind(mavlink_.getRcChancount()) : RcRemoteKind::NONE;
    }

    /** @brief Capability bitmask (VCMD_CAP_*): bits 0-5 fixed at boot, bit6 = washer fitted switch. */
    uint16_t getVehicleCapsMask() const;

    /** @brief IGN_STATE code of the applied relay state: 0 OFF, 1 ACC, 2 ON, 3 CRANKING. */
    uint8_t getIgnStateCode() const {
        return ignStateCode((uint8_t)relayController_.getIgnitionState(), relayController_.isCrankPending());
    }

    /**
     * @brief Web relay test state, relay-number order (bit0 = Relay_1 … bit7 = Relay_8),
     * from the relay output shadow. Published in telemetry as `relay_test`.
     */
    uint8_t getRelayTestBits() const { return relayController_.getRelayTestBits(); }

    /**
     * @brief Get current boost RPM target (NVS-backed, runtime-editable)
     */
    int32_t getBoostTargetRpm() const { return boostTargetRpm_; }

    /**
     * @brief Gear-change RPM boost switch in use (NVS "boost"/enabled, default true).
     * Off: a gear change holds the throttle at idle instead of running the PID.
     */
    bool isGearBoostEnabled() const { return boostGearEnabled_; }

    /**
     * @brief Check if engine is running based on CAN RPM data
     * @return true if CAN data is valid and RPM >= 1000
     */
    bool isEngineRunning() const {
        CANController::VehicleData d = canController_.getVehicleData();
        return d.dataValid && d.engineRPM >= ENGINE_RUNNING_RPM_THRESHOLD;
    }

private:
    // Actuator references
    SteeringController& steering_;
    ThrottleController& throttle_;
    TransmissionController& transmission_;
    BTS7960Controller& brake_;

    // Input and output references
    MavlinkInterface& mavlink_;
    RelayController& relayController_;
    BoardInputs& boardInputs_;     // opto inputs (one line per gear + brake endstop)
    SpeedSensor& speedSensor_;     // hall speed sensor (updated from main.cpp)
    BrakeCurrentSense& brakeSense_; // brake motor current (U2 mux + GPIO3), updated before the brake control
    EngineHourMeter engineHours_;  // OWNED by value: a counter, not a shared device
    CANController canController_;  // CAN bus controller (owned, not reference)

    // 24V boost rail state
    bool     boostEnabled_;        // commanded state of PIN_BOOST_EN
    uint32_t boostEnabledAtMs_;    // millis() of the last enable (startup grace)
    float    rail24V_;             // last averaged rail voltage (V)
    bool     railLow_;             // rail below threshold outside the grace window
    uint32_t lastRailSampleMs_;
    uint32_t lastRailWarnMs_;      // rate limit for the low-rail log

    // State tracking
    InputSource currentInputSource_;
    InputSource prevInputSource_;   // source before the last change (event journal: failsafe_enter from=)

    // Steering control mode (change add-aztec-steering-rate-mode)
    SteerMode steerMode_;           // re-derived every update() before the MAVLink commands
    uint32_t lastMavCmdCount_;      // MavlinkInterface::getCommandCount() seen last iteration
    bool failsafeApplied_;
    bool webControl_;   // latched web-control override (MAVLink ignored while true)

    // Brake actuator tracking
    float currentBrakeTarget_;          // Current brake percentage target (0-100)
    float currentBrakePosition_;        // Estimated brake position (0-100)
    uint32_t brakeMovementStartTime_;   // Time when brake started moving
    uint32_t lastBrakeUpdateTime_;      // Last position update timestamp
    uint32_t brakeSensorTriggerTime_;   // Time when brake sensor detected release (0 = not triggered)
    bool brakeIsMoving_;
    uint16_t brakeTravelMs_;            // full travel time in use, ms (NVS "brake"/travel_ms)
    uint8_t brakeHoldPwm_;              // hold drive in use, 0–100 PWM, 0 = coast (NVS "brake"/hold_pwm)

    // Retract time bound (change add-brake-current-contact-control, design D15, stage 1): every
    // retraction toward target 0 ends at the latest BRAKE_RETRACT_LIMIT_FACTOR × travel_ms after
    // it started, whatever In5 says (In5 is broken on the quad).
    uint32_t brakeRetractStartMs_;      // millis() when the running retraction toward 0 began
    bool brakeRetractRunning_;          // a retraction toward target 0 is being timed
    bool brakeRetractBounded_;          // stopped by the bound: nothing driven until a non-zero target
    bool brakeRetractSawIn5_;           // In5 asserted during the running retraction (no journal line then)
    bool brakeRetractJournaled_;        // `BRAKE I retract_bound` already written in this boot

    // Bench test stroke (design D20, stage 1): drives the BTS7960 directly, bypassing
    // updateBrakeControl() while it runs; WEB source only.
    bool brakeTestActive_;
    int16_t brakeTestDrive_;            // −255…255, + = extend
    uint32_t brakeTestStartMs_;
    uint32_t brakeTestMs_;
    const char* brakeTestEndWhy_;       // static token: why the last test stroke ended ("" = none yet)
    uint32_t brakeTestRanMs_;           // how long the last test stroke ran, ms

    // Pre-crank dwell and the ignition-OFF engine RPM clear (change add-precrank-dwell-setting)
    uint16_t crankDwellMs_;             // pre-crank dwell in use, ms (NVS "crank"/dwell_ms)
    uint16_t crankMaxMs_;               // starter time limit in use, ms (NVS "crank"/max_ms; add-crank-time-limit-setting)
    bool prevIgnitionOn_;               // applied relay ignition state was non-OFF on the previous update()

    // Gear boost configuration (NVS-backed, runtime-editable)
    int32_t boostTargetRpm_;            // RPM target for gear boost PID (default TRANS_GEAR_BOOST_TARGET_RPM)
    bool boostGearEnabled_;             // Gear-change boost switch (NVS "boost"/enabled, default BOOST_ENABLED_DEFAULT)

    // Gear boost PID state
    bool gearBoostActive_;              // True while PID is holding RPM during gear change
    bool boostManualActive_;            // True when boost is triggered manually via web for testing
    bool shiftIdleHold_;                // True while a gear change holds the throttle at idle (boost switched off)
    uint32_t gearBoostStartTime_;       // millis() when boost activated (for timeout)
    uint32_t pidLastUpdateTime_;        // millis() of last PID compute (for dt)
    uint32_t lastCanUpdateTime_;        // CAN lastUpdateTime seen on previous PID iteration
    float pidIntegral_;                 // Accumulated integral term
    float pidPrevError_;                // Previous error (for derivative)
    uint16_t lastPIDThrottleUs_;        // Last PID-computed throttle µs (held on CAN stale)

    // Remote buttons / switches from RC_CHANNELS (change add-rc-channels-remote-buttons,
    // include/RcRemoteLaw.h): the active remote, the pulse-remote buttons, the level-remote
    // switches and the pending level gear. One step per fresh RC_CHANNELS sample, under MAVLink
    // control only. Re-baselined (no action on the next sample) in every loop in which MAVLink is
    // not in control — fail-safe, web portal — and on a stale stream / a change of remote, so a
    // hand-over or a link loss never re-applies a switch or re-cranks.
    RcRemoteState remotes_;
    uint32_t lastRcSampleCount_;     // MavlinkInterface::getRcSampleCount() consumed last
    RcRemoteKind journalRcKind_;     // active remote last journaled (rc_remote line)

    uint32_t lastSpeedLimitWarnMs_; // rate limit for the "limiter armed, speed invalid" log

    // Limiter ceiling tracking (log on change only)
    float    lastSpeedLimitMs_;     // NAN sentinel = nothing logged yet
    uint32_t lastSpeedLimitLogMs_;

    // Limiter law state (include/SpeedLimiterLaw.h). The ceiling is what gets rate-limited,
    // never the demand.
    SpeedLimiterState limiter_;     // applied ceiling (%, 100 = inactive), integral trim, primed
    uint32_t limiterLastMs_;        // millis() of the last limiter evaluation (0 = first call)
    float    limiterFloorPct_;      // floor in use (%), from NVS "speed"/thr_floor or the default
    float    limiterSlewPctS_;      // ceiling slew in use (%/s), from NVS "speed"/thr_slew or the default

    // Saturation indicator (web console only — no log line, no MAVLink message)
    uint32_t satSinceMs_;           // millis() the raw condition started holding (0 = not holding)
    bool     satActive_;            // live flag: raw condition held for SPEED_LIMIT_SAT_HOLD_MS
    uint32_t satClearedMs_;         // millis() satActive_ last cleared (0 = never) — display hold

    // Speed governor (change add-speed-governor; law include/SpeedGovernorLaw.h). Settings are
    // persisted in NVS "speed" (gov_*), loaded in initCAN(); absent / invalid key = this build's
    // GOV_*_DEFAULT (never rewritten).
    SpeedGovernorState gov_;        // ramped setpoint, integrator, output, primed
    GovMode  govMode_;              // mode selected in the latest evaluation (telemetry gov_state)
    uint32_t govLastMs_;            // millis() of the last ACTIVE evaluation (0 = none → prime)
    bool     govEvaluated_;         // commandThrottlePct() ran since update() last checked
    bool     govBlendActive_;       // hand-over blend out of ACTIVE in progress (design D8)
    float    govBlendPct_;          // blend output (%)
    uint32_t govBlendLastMs_;       // millis() of the last blend step
    bool     govEnabled_;           // gov_en
    float    govKp_;                // gov_kp, % per m/s
    float    govKi_;                // gov_ki, %/s per m/s
    float    govAccMs2_;            // gov_acc, m/s²
    float    govDecMs2_;            // gov_dec, m/s²
    float    govLaunchPct_;         // gov_launch, % (start throttle limit)
    uint32_t govSatSinceMs_;        // at-idle saturation: raw condition start (0 = not holding)
    bool     govSatActive_;         // live flag
    uint32_t govSatClearedMs_;      // display hold start (0 = never)
    uint32_t govNoSpeedSinceMs_;    // NOSPEED with the stick above the dead-band since (0 = not)
    bool     govNoSpeedWarn_;       // GCS no-speed flag (design D11)

    // Steering speed scaling. `steerScaBaseMs_` is the LOCAL (NVS-backed) base in m/s; 0 means
    // "not set", which falls through to the autopilot's MOT_SPD_SCA_BASE and then to no scaling
    // at all. The applied scale is what gets rate-limited, never the steering command.
    float    steerScaBaseMs_;       // local base from NVS "steering"/steer_sca_base (0 = not set)
    float    steerScaleApplied_;    // scale actually applied, 0..1 (1 = not scaling) — never NaN
    uint32_t steerScaleLastMs_;     // millis() of the last slew evaluation (0 = first call)
    uint32_t lastSteerScaleWarnMs_; // rate limit for the "no base" / "speed invalid" warnings
    float    lastSteerScaleLogged_; // NAN sentinel = nothing logged yet
    uint32_t lastSteerScaleLogMs_;

    // Bench test-speed override. RAM ONLY, never persisted, cleared by a reboot and by its own
    // STEER_SCALE_TEST_SPEED_MS fuse. It substitutes a speed for the SCALING CALCULATION ONLY —
    // the odometry, VFR_HUD, the SPEED_MAX limiter, the transmission interlock and the odometer
    // all keep using the real measured speed, so a bench setting cannot become a driving one.
    float    steerTestSpeedMs_;     // 0 = no override in force
    uint32_t steerTestSpeedSetMs_;  // millis() the override was set (0 = none)

    // Standing web throttle demand (%), re-limited every loop so a vehicle accelerating past
    // the ceiling on an unchanged web command is still clamped. Reset to 0 on every path that
    // idles the throttle — a demand that outlives an idle command would reopen the throttle.
    float    webThrottleDemandPct_;

    // Portal waiting for the final result of a "Set sensor zero" (steer_lws_zero): the
    // command is answered once when it starts and again when the zero-set ends.
    WebPortal* steerZeroResponsePortal_;

    /**
     * @brief Apply fail-safe commands (center steering, idle throttle, stop actuators)
     */
    void applyFailsafe();

    /**
     * @brief Re-derive steerMode_ (steerModeSelect()) and apply the transition actions:
     * one serial line per change, stopRate() when leaving RATE, disarmRate() when entering it.
     * Called every update() before processMavlinkCommands().
     */
    void updateSteerMode();

    /**
     * @brief Process MAVLink commands from the autopilot
     */
    void processMavlinkCommands();

    /**
     * @brief Remote buttons / switches (RC_CHANNELS): fresh-sample gate, RcRemoteState::step(),
     * the pulse toggles and level actions, the pending level-gear retry. Called from
     * processMavlinkCommands() only (MAVLink in control, command stream valid).
     */
    void processRemoteInputs();
    void onPulsePress(uint8_t button);              // RC_BTN_* toggle action
    void onLevelChange(uint8_t level, int8_t pos);  // RC_LVL_* change action

    /**
     * @brief Every loop: journal a change of the active remote (rc_remote) and the end of an
     * arm / disarm request (ap_arm). Independent of the input source.
     */
    void journalRemoteEvents();

    /** @brief GCS / RC common actions (ignition OFF persists the counters on a transition). */
    void ignitionOffAndPersist();

    /** @brief True when the source is MAVLink AND its command stream is valid (design D4). */
    bool isUnderMavlinkControl() const {
        return currentInputSource_ == InputSource::MAVLINK && mavlink_.isSignalValid();
    }

    /** @brief Start timing a retraction toward target 0 unless one is already timed (retract bound) */
    void noteBrakeRetractDrive();

    /** @brief Bench test stroke step: drive until the time is up (called instead of updateBrakeControl()) */
    void updateBrakeTest(uint32_t nowMs);

    /**
     * @brief End or abort a running test stroke: stop, estimate 100 % (the next target 0 retracts
     * fully, as after boot, under the retract time bound). No-op when no test runs.
     * @return true if a test was running
     */
    bool endBrakeTest(const char* why);
    /** @brief Start a test stroke at drive (−255…255) for ms — shared by the web and USB paths */
    void beginBrakeTest(int16_t drive, uint32_t ms);

    /**
     * @brief Apply brake control with percentage (0-100%)
     * @param brakePct Brake percentage (0 = released, 100 = fully applied)
     */
    void applyBrake(float brakePct);

    /**
     * @brief Update brake actuator control and tracking
     */
    void updateBrakeControl();

    /**
     * @brief PID-controlled RPM hold during gear changes
     * Overrides MAVLink/web throttle while gear change is active.
     */
    void updateGearBoostPID();

    /**
     * @brief Throttle owned by the gear change: the boost PID is active or the idle hold is on.
     * MAVLink throttle, the web re-limit and the web `throttle` command stay clear while true.
     */
    bool isThrottleLockedForShift() const { return gearBoostActive_ || shiftIdleHold_; }

    /**
     * @brief Idle hold for a gear change while the boost switch is off: holds throttle_.idle()
     * as long as needsThrottleBoost() is true (no CAN/RPM precondition, poll rate untouched),
     * then releases with throttle_.idle() and the web demand zeroed.
     */
    void updateShiftIdleHold();

    /**
     * @brief Process gear change command
     * @param gearStr Gear string ("R", "N", "L", "H")
     * @param webPortal Reference to web portal for sending responses
     */
    void processGearCommand(const String& gearStr, WebPortal& webPortal);

    /**
     * @brief Process steering command
     * @param value Steering percentage (-100 to +100)
     * @param webPortal Reference to web portal for sending responses
     */
    void processSteeringCommand(float value, WebPortal& webPortal);

    /**
     * @brief Process exact steering angle command (steer_angle, web control only)
     * @param deg Target angle in degrees (+ = right), clamped to the captured limits
     * @param webPortal Reference to web portal for sending responses
     */
    void processSteerAngleCommand(float deg, WebPortal& webPortal);

    /**
     * @brief Process throttle command
     * @param value Throttle percentage (0 to 100)
     * @param webPortal Reference to web portal for sending responses
     */
    void processThrottleCommand(float value, WebPortal& webPortal);

    /**
     * @brief Throttle calibration commands (RC-independent; drive the servo directly).
     * Begin is refused while the engine is running.
     */
    void processThrottleCalBegin(WebPortal& webPortal);
    void processThrottleCalJog(bool isFull, uint16_t us, WebPortal& webPortal);
    void processThrottleCalSave(WebPortal& webPortal);
    void processThrottleCalCancel(WebPortal& webPortal);

    /**
     * @brief Process brake command
     * @param value Brake percentage (0 to 100, 0=released, 100=fully applied)
     * @param webPortal Reference to web portal for sending responses
     */
    void processBrakeCommand(float value, WebPortal& webPortal);

    /**
     * @brief Process ignition command
     * @param state Ignition state string (OFF/ACC/IGNITION/START)
     * @param webPortal Reference to web portal for sending responses
     */
    void processIgnitionCommand(const String& state, WebPortal& webPortal);

    /**
     * @brief Process light command
     * @param on true to turn light on, false to turn off
     * @param webPortal Reference to web portal for sending responses
     */
    void processLightCommand(bool on, WebPortal& webPortal);

    /**
     * @brief Process front-wheel lock command
     * @param locked true to engage the lock, false to release
     * @param webPortal Reference to web portal for sending responses
     */
    void processWheelLockCommand(bool locked, WebPortal& webPortal);

    /**
     * @brief Process the web relay test command (`set_relay_test`).
     * Toggles one relay (1..8) for a wiring check. Not gated by input source — the
     * gate is in RelayController: ON only with ignition OFF and no function relay on.
     * @param relayNumber relay 1..8 (anything else is rejected)
     * @param on true to energize, false to release
     * @param webPortal Reference to web portal for sending responses
     */
    void processRelayTestCommand(int32_t relayNumber, bool on, WebPortal& webPortal);

    /**
     * @brief Process `set_relay_board` (`value`: "auto" | "pca9557" | "xl9535" | "tca9554").
     * Persists first (NVS `relay`/`board`) and replies that the change takes effect after
     * reboot; the running relay board is untouched. Not gated by input source or ignition.
     * @param value     the requested setting token
     * @param webPortal Reference to web portal for sending responses
     */
    void processRelayBoardCommand(const String& value, WebPortal& webPortal);

    /**
     * @brief Process the 24V boost rail command (`set_boost`).
     * Enabling is always allowed and restarts the startup grace window; disabling
     * is refused unless ignition is OFF, because the rail powers the steering VESC.
     */
    void processBoostCommand(bool on, WebPortal& webPortal);

    /**
     * @brief Sample and average the 24V rail (non-blocking, every RAIL_SAMPLE_INTERVAL_MS)
     */
    void updateRailMonitor();

    /**
     * @brief Steering calibration commands (web-only, any input source).
     * steer_cal_left / steer_cal_right store the current angle as that limit and save it
     * at once (reply in degrees, with the refusal reason or the beyond-safe-range warning);
     * steer_cal_center is answered with a failure pointing to "Set sensor zero";
     * jog drives the actuator open-loop (momentary, sign = direction, |value| = duty);
     * nudge fires one short slow pulse for precise positioning. Jog and nudge work
     * without a healthy sensor.
     */
    void processSteerCalCommand(const String& which, WebPortal& webPortal);

    /**
     * @brief "Set sensor zero" (steer_lws_zero): start the LWS zero-set sequence with no
     * precondition. Answered when it starts (or is refused) and again with the final
     * result (zero confirmed / failed + reason) from update().
     */
    void processSteerZeroCommand(WebPortal& webPortal);
    void processSteerJogCommand(float value, WebPortal& webPortal);
    void processSteerNudgeCommand(int8_t direction, WebPortal& webPortal);

    /**
     * @brief Process web take/release control command (latched MAVLink override)
     */
    void processWebControlCommand(bool on, WebPortal& webPortal);

    /**
     * @brief Process set_gear_default command
     * @param gear Gear string ("R", "N", "L", "H")
     * @param positionPct Servo position 0.0–100.0 % to save as default
     * @param webPortal Reference to web portal for sending responses
     */
    void processSetGearDefaultCommand(const String& gear, float positionPct, WebPortal& webPortal);
    void processMoveToPositionCommand(float positionPct, WebPortal& webPortal);

    void processBoostTestCommand(bool enable, WebPortal& webPortal);
    void processSetBoostRpmCommand(int32_t rpm, WebPortal& webPortal);
    /** @brief Persist NVS "boost"/enabled, then apply; turning off mid-boost releases the PID into the idle hold. */
    void processSetBoostEnabledCommand(bool enabled, WebPortal& webPortal);

    /**
     * @brief Process can_probe command — trigger a one-shot ECU capability probe.
     * Deferred while a gear change is active; short-circuits with a no-ECU result when
     * CAN data is invalid.
     */
    void processCanProbeCommand(WebPortal& webPortal);

    /**
     * @brief Process can_sniff command — accept every CAN ID for CAN_SNIFF_WINDOW_MS and
     * record a per-ID table. Standstill diagnostic; refused while the ECU probe or the LWS
     * zero-set runs, or during a gear change.
     */
    void processCanSniffCommand(WebPortal& webPortal);

    /**
     * @brief Speed-sensor calibration commands (`speed_cal_ppr`, `speed_cal_circ`) and the
     * speed-limiter floor (`set_speed_limit_floor`) and throttle rate (`set_speed_limit_slew`).
     * Accepted regardless of the active input source, like the other calibration commands.
     * There is deliberately no limiter CEILING command: the ceiling is the autopilot's alone.
     * The floor and the throttle rate are the limiter settings: they shape how the limit is
     * enforced and never impose a limit by themselves.
     */
    void processSpeedCalPprCommand(float value, WebPortal& webPortal);
    void processSpeedCalCircCommand(float value, WebPortal& webPortal);
    /** @brief Validate (NaN, 0–20 %), persist to NVS "speed"/thr_floor, then apply in RAM. */
    void processSetSpeedLimitFloorCommand(float value, WebPortal& webPortal);
    /** @brief Validate (NaN, 10–200 %/s), persist to NVS "speed"/thr_slew, then apply in RAM. */
    void processSetSpeedLimitSlewCommand(float value, WebPortal& webPortal);
    /**
     * @brief `set_throttle_open_slew`: round to a whole %/s, validate (NaN, 0 or 30–100 %/s),
     * persist to NVS "throttle"/open_slew, then apply. Accepted from any input source.
     */
    void processSetThrottleOpenSlewCommand(float value, WebPortal& webPortal);

    /**
     * @brief Steering speed-scaling commands (`set_steer_sca_base`, `set_test_speed`).
     * Accepted regardless of the active input source, like the calibration commands above.
     * The base is persisted to NVS; the test speed is RAM-only and expires by itself.
     */
    void processSetSteerScaBaseCommand(float value, WebPortal& webPortal);
    void processSetTestSpeedCommand(float value, WebPortal& webPortal);

    /**
     * @brief Steering park correction settings (`set_steer_park_enabled` bool,
     * `set_steer_park_rung` value = rung 1–3 + strValue "D,T", `set_steer_park_tol` degrees,
     * `set_steer_park_max` count). Accepted from any input source; SteeringController validates,
     * persists to NVS "steering" first, then applies.
     */
    void processSetSteerParkEnabledCommand(bool on, WebPortal& webPortal);
    void processSetSteerParkRungCommand(float rung, const String& strValue, WebPortal& webPortal);
    void processSetSteerParkTolCommand(float deg, WebPortal& webPortal);
    void processSetSteerParkMaxCommand(float count, WebPortal& webPortal);

    /**
     * @brief Brake tuning (`set_brake_travel_ms` ms, `set_brake_hold_pwm` 0–100). Rounded to a
     * whole number, validated, persisted to NVS "brake" first, then applied. Accepted from any
     * input source (settings, not the brake command).
     */
    void processSetBrakeTravelMsCommand(float value, WebPortal& webPortal);
    void processSetBrakeHoldPwmCommand(float value, WebPortal& webPortal);

    /**
     * @brief Brake stroke recorder (`brake_rec_arm` / `brake_rec_stop`, any input source) and the
     * bench test stroke (`brake_test`, value = duty −100…100 %, `ms` 100–4000; WEB source only,
     * refused during a gear change). Change add-brake-current-contact-control, design D20.
     */
    void processBrakeRecArmCommand(WebPortal& webPortal);
    void processBrakeRecStopCommand(WebPortal& webPortal);
    void processBrakeTestCommand(float duty, int32_t ms, WebPortal& webPortal);

    /**
     * @brief Pre-crank dwell (`set_crank_dwell_ms` ms). Rounded to a whole ms, validated
     * 1000–8000 (NaN refused), persisted to NVS "crank" first, then applied. Accepted from any
     * input source (a setting, not an ignition command).
     */
    void processSetCrankDwellCommand(float value, WebPortal& webPortal);

    /**
     * @brief Starter time limit (`set_crank_max_ms` ms). Rounded to a whole ms, validated
     * 2000–10000 (NaN refused), persisted to NVS "crank" first, then applied from the next
     * start attempt. Accepted from any input source (a setting, not an ignition command).
     */
    void processSetCrankMaxCommand(float value, WebPortal& webPortal);

    /**
     * @brief Headlight washer pulse (`wash_headlights`, no value): RelayController wash request;
     * replies "Headlight washer ON for N.N s" / "... restarted for N.N s" / "Headlight washer
     * refused - <reason>", journal `RELAY washer_on src=web`. Not gated by the input source.
     */
    void processWashCommand(WebPortal& webPortal);

    /** @brief Washer fitted switch (`set_washer_fitted` bool); any input source, persisted first. */
    void processSetWasherFittedCommand(bool fitted, WebPortal& webPortal);

    /**
     * @brief Washer pulse length (`set_washer_pulse_ms` ms). Rounded to a whole ms, validated
     * 2000–20000 (NaN refused), persisted to NVS "washer" first, then applied from the next wash.
     * Accepted from any input source.
     */
    void processSetWasherPulseCommand(float value, WebPortal& webPortal);

    /**
     * @brief Speed-scale the AUTOPILOT steering command. ArduPilot's own formula,
     * `scale = min(1, base / speed)`, applied as `steeringPct *= scale` — the percentage is
     * already signed about a centre of zero, so this scales the DEVIATION FROM CENTRE and
     * leaves a centred command centred.
     *
     * ANY fault gives scale = 1 and an unmodified command: no base, an invalid speed reading,
     * or an autopilot mode that is known and is not Rover MANUAL. There is deliberately NO
     * hold, NO substitute speed and NO minimum floor — every one of those is a way for a sensor
     * fault to leave the driver with restricted steering, which is the failure this exists to
     * eliminate. An unknown or stale mode is treated as MANUAL: it is the mode this vehicle is
     * driven in, and being wrong only means the assist keeps working.
     *
     * The applied scale is slew-limited (STEER_SCALE_SLEW_PER_S, both directions); the rate
     * limit is on the SCALE, never on the command, so the driver's own steering movements are
     * never slowed by the assist.
     *
     * @return the steering percentage to command
     */
    float applySteeringScale(float steeringPct);

    /**
     * @brief Log a scale change once, then hold off.
     * Suppressed logs deliberately do NOT update the remembered state, so whatever the scale
     * settles on is logged on the next opportunity rather than being lost — the
     * logSpeedLimitChange() rule.
     */
    void logSteerScaleChange(float scale, float speedMs, bool speedIsTest,
                             float baseMs, SteerScaleSource source);

    /**
     * @brief Max-speed throttle limiter, applied to the arbitrated driver/MAVLink/web
     * throttle command only (the gear-boost PID owns throttle during a shift and is
     * never touched here). Fails OPEN: an invalid/stale speed reading does not clamp.
     *
     * The law (include/SpeedLimiterLaw.h, design D2/D3): a PROPORTIONAL taper over a band of
     * clamp(SPEED_LIMIT_TAPER_FRACTION × limit, SPEED_LIMIT_TAPER_MIN_MS, SPEED_LIMIT_TAPER_MAX_MS)
     * — 100 % at `limit - band`, linear down to the floor at the limit — plus an INTEGRAL TRIM.
     * The trim falls at SPEED_LIMIT_TRIM_KI_PCT_S_PER_MS × excess above the limit (step capped at
     * the slew), so the throttle keeps closing toward the floor; below the limit it rises at
     * Ki × deficit, capped at SPEED_LIMIT_TRIM_RISE_PCT_S, so the speed settles AT the limit
     * instead of drooping inside the band. The ceiling clamp(taper + trim, floor, 100) is then
     * slew-limited at the per-vehicle slew (limiterSlewPctS_, dt capped at 1 s), so it never steps —
     * it reaches the floor (default 0 % = calibrated idle) only gradually.
     *
     * Anti-windup: the trim is clamped to [0, 100 − floor]; it rises only while the limiter
     * binds (demand ≥ ceiling − SPEED_LIMIT_BIND_MARGIN_PCT) and is held otherwise; it is reset
     * below the band, on "no limit", on an invalid sensor and on the first evaluation.
     *
     * Fail-open: with no limit (0 m/s) or an invalid speed reading the state is reset (ceiling
     * 100 %, trim 0) and the demand passes through untouched.
     *
     * Also updates the saturation indicator (design D6) after each step.
     * @return the throttle percentage to command
     */
    float applySpeedLimit(float throttlePct);

    /**
     * @brief Log a limit change once, then hold off.
     * Suppressed logs deliberately do NOT update the remembered state, so the settled value
     * is logged on the next opportunity rather than being lost.
     */
    void logSpeedLimitChange(float limitMs);

    /** @brief End the live saturation (no-limit / fail-open paths); starts the display hold. */
    void clearSpeedLimitSaturation(uint32_t now);

    /**
     * @brief The one throttle function of the MAVLink and web paths (change add-speed-governor,
     * design D1): selects the governor mode (D3); ACTIVE runs the governor (D2) and stands the
     * ceiling limiter down (D7); every other mode runs applySpeedLimit() unchanged, passed through
     * the hand-over blend while one is pending (D8). With the switch OFF and no blend pending
     * this is exactly applySpeedLimit(demandPct).
     * @param demandPct throttle input after the call site's N / shift clip
     * @param bypass the call site's clip condition (shouldClipThrottle()) — BYPASS mode
     * @param brakeCommanded a brake target ≥ 5 % is in force (stop while ACTIVE, D9)
     * @return the throttle percentage to command
     */
    float commandThrottlePct(float demandPct, bool bypass, bool brakeCommanded);

    /** @brief update(): no throttle evaluation this loop (shift lock, calibration, fail-safe…). */
    void govNotEvaluated();
    /**
     * @brief Mode change bookkeeping: debug line, telemetry mode, governor reset; leaving ACTIVE
     * starts the hand-over blend when allowBlend (not into BYPASS / no evaluation, D8).
     */
    void govSetMode(GovMode mode, uint32_t now, bool allowBlend);
    /** @brief At-idle saturation timers (design D6). */
    void govUpdateSat(bool raw, uint32_t now);
    /** @brief Persist one float governor key to NVS "speed" (false on failure). */
    bool govPersistFloat(const char* key, float value);
    void processSetGovEnabledCommand(bool on, WebPortal& webPortal);
    void processSetGovKpCommand(float value, WebPortal& webPortal);
    void processSetGovKiCommand(float value, WebPortal& webPortal);
    void processSetGovAccCommand(float value, WebPortal& webPortal);
    void processSetGovDecCommand(float value, WebPortal& webPortal);
    void processSetGovLaunchCommand(float value, WebPortal& webPortal);

    // Returns true when throttle should be clamped to TRANS_UNKNOWN_GEAR_THROTTLE_MAX:
    // while a gear change is active, the expected gear is NEUTRAL, or the transmission is
    // not initialised (expected gear GEAR_UNKNOWN).
    bool shouldClipThrottle() const;
};

#endif // VEHICLE_CONTROLLER_H
