#include "VehicleController.h"
#include "Debug.h"
#include "EventJournal.h"
#include "BrakeLaw.h"
#include "BrakeDiagLaw.h"

// BrakeLaw.h cannot include Constants.h (native tests): keep its literals in sync.
static_assert(BRAKE_LAW_TRAVEL_MS_MIN == BRAKE_TRAVEL_MS_MIN, "BrakeLaw.h travel min out of sync");
static_assert(BRAKE_LAW_TRAVEL_MS_MAX == BRAKE_TRAVEL_MS_MAX, "BrakeLaw.h travel max out of sync");
static_assert(BRAKE_LAW_TRAVEL_MS_DEFAULT == BRAKE_FULL_TRAVEL_TIME, "BrakeLaw.h travel default out of sync");
static_assert(BRAKE_LAW_HOLD_PWM_MIN == BRAKE_HOLD_PWM_MIN, "BrakeLaw.h hold min out of sync");
static_assert(BRAKE_LAW_HOLD_PWM_MAX == BRAKE_HOLD_PWM_MAX, "BrakeLaw.h hold max out of sync");
static_assert(BRAKE_LAW_HOLD_PWM_DEFAULT == BRAKE_HOLD_SPEED, "BrakeLaw.h hold default out of sync");
static_assert(BRAKE_LAW_RETRACT_LIMIT_FACTOR == BRAKE_RETRACT_LIMIT_FACTOR, "BrakeLaw.h retract limit factor out of sync");
// SpeedGovernorLaw.h cannot include Constants.h (native tests): keep its range literals in sync.
static_assert(GOV_LAW_KP_MIN == GOV_KP_MIN && GOV_LAW_KP_MAX == GOV_KP_MAX, "SpeedGovernorLaw.h Kp range out of sync");
static_assert(GOV_LAW_KI_MIN == GOV_KI_MIN && GOV_LAW_KI_MAX == GOV_KI_MAX, "SpeedGovernorLaw.h Ki range out of sync");
static_assert(GOV_LAW_ACC_MIN == GOV_ACC_MIN_MS2 && GOV_LAW_ACC_MAX == GOV_ACC_MAX_MS2, "SpeedGovernorLaw.h acc range out of sync");
static_assert(GOV_LAW_DEC_MIN == GOV_DEC_MIN_MS2 && GOV_LAW_DEC_MAX == GOV_DEC_MAX_MS2, "SpeedGovernorLaw.h dec range out of sync");
static_assert(GOV_LAW_LAUNCH_MIN == GOV_LAUNCH_MIN_PCT && GOV_LAW_LAUNCH_MAX == GOV_LAUNCH_MAX_PCT, "SpeedGovernorLaw.h launch range out of sync");
#include <Preferences.h>

// Vehicle-command gear code (VehicleCommandLaw.h: R -1, N 0, H 1, L 2) → transmission gear.
static TransmissionController::Gear vcmdGearToTrans(int8_t code) {
    switch (code) {
        case VCMD_GEAR_R: return TransmissionController::Gear::GEAR_REVERSE;
        case VCMD_GEAR_N: return TransmissionController::Gear::GEAR_NEUTRAL;
        case VCMD_GEAR_H: return TransmissionController::Gear::GEAR_HIGH;
        case VCMD_GEAR_L: return TransmissionController::Gear::GEAR_LOW;
        default:          return TransmissionController::Gear::GEAR_UNKNOWN;
    }
}

// Transmission gear → vehicle-command gear code; GEAR_UNKNOWN → RC_LAW_GEAR_UNKNOWN (RcRemoteLaw.h).
static int8_t transToVcmdGear(TransmissionController::Gear gear) {
    switch (gear) {
        case TransmissionController::Gear::GEAR_REVERSE: return (int8_t)VCMD_GEAR_R;
        case TransmissionController::Gear::GEAR_NEUTRAL: return (int8_t)VCMD_GEAR_N;
        case TransmissionController::Gear::GEAR_HIGH:    return (int8_t)VCMD_GEAR_H;
        case TransmissionController::Gear::GEAR_LOW:     return (int8_t)VCMD_GEAR_L;
        default:                                         return RC_LAW_GEAR_UNKNOWN;
    }
}

VehicleController::VehicleController(SteeringController& steering,
                                     ThrottleController& throttle,
                                     TransmissionController& transmission,
                                     BTS7960Controller& brake,
                                     MavlinkInterface& mavlink,
                                     RelayController& relayController,
                                     BoardInputs& boardInputs,
                                     SpeedSensor& speedSensor,
                                     BrakeCurrentSense& brakeSense)
    : steering_(steering),
      throttle_(throttle),
      transmission_(transmission),
      brake_(brake),
      mavlink_(mavlink),
      relayController_(relayController),
      boardInputs_(boardInputs),
      speedSensor_(speedSensor),
      brakeSense_(brakeSense),
      boostEnabled_(true),
      boostEnabledAtMs_(0),
      rail24V_(0.0f),
      railLow_(false),
      lastRailSampleMs_(0),
      lastRailWarnMs_(0),
      currentInputSource_(InputSource::FAILSAFE),
      prevInputSource_(InputSource::FAILSAFE),
      steerMode_(SteerMode::BLOCKED),   // the sensor starts unhealthy (no frames yet)
      lastMavCmdCount_(0),
      failsafeApplied_(false),
      webControl_(false),
      currentBrakeTarget_(0.0f),
      currentBrakePosition_(100.0f),
      brakeMovementStartTime_(0),
      lastBrakeUpdateTime_(0),
      brakeSensorTriggerTime_(0),
      brakeIsMoving_(false),
      brakeTravelMs_(BRAKE_FULL_TRAVEL_TIME),
      brakeHoldPwm_(BRAKE_HOLD_SPEED),
      brakeRetractStartMs_(0),
      brakeRetractRunning_(false),
      brakeRetractBounded_(false),
      brakeRetractSawIn5_(false),
      brakeRetractJournaled_(false),
      brakeTestActive_(false),
      brakeTestDrive_(0),
      brakeTestStartMs_(0),
      brakeTestMs_(0),
      brakeTestEndWhy_(""),
      brakeTestRanMs_(0),
      crankDwellMs_(ACC_PRECRANK_DWELL_MS),
      crankMaxMs_(CRANKING_TIMEOUT),
      prevIgnitionOn_(false),
      boostTargetRpm_(TRANS_GEAR_BOOST_TARGET_RPM),
      boostGearEnabled_(BOOST_ENABLED_DEFAULT),
      gearBoostActive_(false),
      boostManualActive_(false),
      shiftIdleHold_(false),
      gearBoostStartTime_(0),
      pidLastUpdateTime_(0),
      lastCanUpdateTime_(0),
      pidIntegral_(0.0f),
      pidPrevError_(0.0f),
      lastPIDThrottleUs_(THROTTLE_DEFAULT_IDLE_US),
      remotes_(),
      lastRcSampleCount_(0),
      journalRcKind_(RcRemoteKind::NONE),
      lastSpeedLimitWarnMs_(0),
      lastSpeedLimitMs_(NAN),
      lastSpeedLimitLogMs_(0),
      limiter_(),
      limiterLastMs_(0),
      limiterFloorPct_(SPEED_LIMIT_FLOOR_DEFAULT_PCT),
      limiterSlewPctS_(SPEED_LIMIT_SLEW_DEFAULT_PCT_S),
      satSinceMs_(0),
      satActive_(false),
      satClearedMs_(0),
      gov_(),
      govMode_(GovMode::OFF),
      govLastMs_(0),
      govEvaluated_(false),
      govBlendActive_(false),
      govBlendPct_(0.0f),
      govBlendLastMs_(0),
      govEnabled_(GOV_ENABLED_DEFAULT),
      govKp_(GOV_KP_DEFAULT),
      govKi_(GOV_KI_DEFAULT),
      govAccMs2_(GOV_ACC_DEFAULT_MS2),
      govDecMs2_(GOV_DEC_DEFAULT_MS2),
      govLaunchPct_(GOV_LAUNCH_DEFAULT_PCT),
      govSatSinceMs_(0),
      govSatActive_(false),
      govSatClearedMs_(0),
      govNoSpeedSinceMs_(0),
      govNoSpeedWarn_(false),
      steerScaBaseMs_(0.0f),
      steerScaleApplied_(1.0f),
      steerScaleLastMs_(0),
      lastSteerScaleWarnMs_(0),
      lastSteerScaleLogged_(NAN),
      lastSteerScaleLogMs_(0),
      steerTestSpeedMs_(0.0f),
      steerTestSpeedSetMs_(0),
      webThrottleDemandPct_(0.0f),
      steerZeroResponsePortal_(nullptr) {
}

void VehicleController::initBoostRail() {
    // main.cpp already drove PIN_BOOST_EN HIGH as the first hardware action; this
    // records the enable so the low-rail warning is suppressed while the TL494 ramps.
    pinMode(PIN_BOOST_EN, OUTPUT);
    digitalWrite(PIN_BOOST_EN, HIGH);
    boostEnabled_ = true;
    boostEnabledAtMs_ = millis();
    railLow_ = false;
    lastRailSampleMs_ = 0;

    // GPIO9 is ADC1 (unaffected by WiFi). 24V through the 200K/24K divider is
    // ~2.57V, so the widest attenuation is required.
    //
    // Order matters: analogSetPinAttenuation() only RE-configures a channel that
    // is already attached to the ADC oneshot unit. Called on a fresh pin the core
    // logs "[E] __analogChannelConfig(): Pin is not configured as analog channel"
    // and the attenuation is silently not applied. One throwaway analogRead()
    // attaches the pin (via __analogInit) first; the per-pin attenuation then
    // takes effect, and the discarded first sample is never used for telemetry.
    (void)analogRead(PIN_ADC_24V);
    analogSetPinAttenuation(PIN_ADC_24V, ADC_11db);

    Debug::printfFeature(DebugFeature::VEHICLE,
        "[RAIL] 24V boost enabled (GPIO%d), monitoring GPIO%d every %d ms\n",
        (int)PIN_BOOST_EN, (int)PIN_ADC_24V, RAIL_SAMPLE_INTERVAL_MS);
}

void VehicleController::updateRailMonitor() {
    uint32_t now = millis();
    if (lastRailSampleMs_ != 0 && (now - lastRailSampleMs_) < RAIL_SAMPLE_INTERVAL_MS) {
        return;
    }
    lastRailSampleMs_ = now;

    // ADC1 on the S3 is noisy and the divider is high-impedance, so average a few
    // calibrated readings. Eight conversions are a few hundred microseconds — short
    // enough for the cooperative loop.
    uint32_t sumMv = 0;
    for (uint8_t i = 0; i < RAIL_ADC_SAMPLE_COUNT; i++) {
        sumMv += analogReadMilliVolts(PIN_ADC_24V);
    }
    float vAdc = (sumMv / (float)RAIL_ADC_SAMPLE_COUNT) / 1000.0f;
    rail24V_ = vAdc * RAIL_24V_DIVIDER_RATIO;

    bool inGrace = (now - boostEnabledAtMs_) < BOOST_STARTUP_GRACE_MS;
    bool low = boostEnabled_ && !inGrace && (rail24V_ < RAIL_24V_LOW_THRESHOLD);

    railLow_ = low;
    if (low && (lastRailWarnMs_ == 0 || (now - lastRailWarnMs_) >= 5000)) {
        lastRailWarnMs_ = now;
        Debug::printfFeature(DebugFeature::VEHICLE,
            "[RAIL] WARNING: 24V rail low (%.1f V < %.1f V) — steering VESC, Jetson and cameras are on this rail\n",
            rail24V_, RAIL_24V_LOW_THRESHOLD);
    } else if (!low) {
        lastRailWarnMs_ = 0;
    }
}

void VehicleController::initEngineHourMeter() {
    engineHours_.begin();
}

bool VehicleController::initCAN() {
    Preferences prefs;
    if (prefs.begin("boost", true)) {
        boostTargetRpm_ = prefs.getInt("target_rpm", TRANS_GEAR_BOOST_TARGET_RPM);
        boostGearEnabled_ = prefs.getBool(BOOST_ENABLED_NVS_KEY, BOOST_ENABLED_DEFAULT);
        prefs.end();
    }

    // The LOCAL steering speed-scaling base, from the SAME "steering" namespace as the steering
    // calibration. Read here rather than in the constructor: this controller is a global built
    // before NVS is ready. An absent key, a NaN, a negative value or anything above
    // STEER_SCALE_BASE_MAX_MS is treated as "not set" (0) — the autopilot's MOT_SPD_SCA_BASE
    // then supplies the base, and if it cannot, there is no scaling at all. A stored value is
    // never "repaired" into a plausible number: a base nobody chose must not restrict steering.
    if (prefs.begin("steering", true)) {
        float base = prefs.getFloat(STEER_SCALE_BASE_NVS_KEY, 0.0f);
        prefs.end();
        if (isnan(base) || base < 0.0f || base > STEER_SCALE_BASE_MAX_MS) {
            Debug::printfFeature(DebugFeature::VEHICLE,
                "[STEER] Stored speed-scaling base %.2f out of range (0-%.1f m/s) — ignored\n",
                base, STEER_SCALE_BASE_MAX_MS);
            base = 0.0f;
        }
        steerScaBaseMs_ = base;
    }
    Debug::printfFeature(DebugFeature::VEHICLE,
        "[STEER] Speed-scaling base (local): %.2f m/s%s\n",
        steerScaBaseMs_,
        (steerScaBaseMs_ > 0.0f) ? "" : " — not set, will use the autopilot's MOT_SPD_SCA_BASE");

    // The speed-limiter throttle floor, from the "speed" namespace (beside the speed-sensor
    // calibration, which SpeedSensor owns; this key is VehicleController's). An absent key reads as
    // the default; NaN or anything outside 0–20 % is ignored (and never rewritten).
    if (prefs.begin("speed", true)) {
        float floorPct = prefs.getFloat(SPEED_LIMIT_FLOOR_NVS_KEY, SPEED_LIMIT_FLOOR_DEFAULT_PCT);
        float slewPctS = prefs.getFloat(SPEED_LIMIT_SLEW_NVS_KEY, SPEED_LIMIT_SLEW_DEFAULT_PCT_S);
        prefs.end();
        if (isnan(floorPct) || floorPct < SPEED_LIMIT_FLOOR_MIN_PCT ||
            floorPct > SPEED_LIMIT_FLOOR_MAX_PCT) {
            Debug::printfFeature(DebugFeature::VEHICLE,
                "[SPEED] Stored limiter floor %.1f out of range (%.0f-%.0f %%) — ignored\n",
                floorPct, SPEED_LIMIT_FLOOR_MIN_PCT, SPEED_LIMIT_FLOOR_MAX_PCT);
            floorPct = SPEED_LIMIT_FLOOR_DEFAULT_PCT;
        }
        limiterFloorPct_ = floorPct;
        // The ceiling slew, same rules: absent = default, NaN or outside 10–200 %/s ignored.
        if (isnan(slewPctS) || slewPctS < SPEED_LIMIT_SLEW_MIN_PCT_S ||
            slewPctS > SPEED_LIMIT_SLEW_MAX_PCT_S) {
            Debug::printfFeature(DebugFeature::VEHICLE,
                "[SPEED] Stored limiter slew %.1f out of range (%.0f-%.0f %%/s) — ignored\n",
                slewPctS, SPEED_LIMIT_SLEW_MIN_PCT_S, SPEED_LIMIT_SLEW_MAX_PCT_S);
            slewPctS = SPEED_LIMIT_SLEW_DEFAULT_PCT_S;
        }
        limiterSlewPctS_ = slewPctS;
    }
    Debug::printfFeature(DebugFeature::VEHICLE, "[SPEED] Limiter floor: %.1f %%, slew: %.1f %%/s\n",
                         limiterFloorPct_, limiterSlewPctS_);

    // Speed governor settings, same namespace and rules (change add-speed-governor, design D5):
    // an absent key reads as this build's GOV_*_DEFAULT; NaN or out of range is logged and ignored
    // (default used, never rewritten); a valid stored value is always kept.
    if (prefs.begin("speed", true)) {
        govEnabled_ = prefs.getBool(GOV_ENABLED_NVS_KEY, GOV_ENABLED_DEFAULT);
        struct { const char* key; float* dst; bool (*valid)(float); float def; } rows[] = {
            {GOV_KP_NVS_KEY,     &govKp_,        govKpValid,     GOV_KP_DEFAULT},
            {GOV_KI_NVS_KEY,     &govKi_,        govKiValid,     GOV_KI_DEFAULT},
            {GOV_ACC_NVS_KEY,    &govAccMs2_,    govAccValid,    GOV_ACC_DEFAULT_MS2},
            {GOV_DEC_NVS_KEY,    &govDecMs2_,    govDecValid,    GOV_DEC_DEFAULT_MS2},
            {GOV_LAUNCH_NVS_KEY, &govLaunchPct_, govLaunchValid, GOV_LAUNCH_DEFAULT_PCT},
        };
        for (auto& r : rows) {
            const float v = prefs.getFloat(r.key, r.def);
            if (!r.valid(v)) {
                Debug::printfFeature(DebugFeature::VEHICLE,
                    "[GOV] Stored %s %.2f invalid or out of range — ignored, default %.2f\n",
                    r.key, v, r.def);
            }
            *r.dst = govOrDefault(v, r.valid, r.def);
        }
        prefs.end();
    }
    Debug::printfFeature(DebugFeature::VEHICLE,
        "[GOV] Speed governor %s, Kp %.2f, Ki %.2f, acc %.1f, dec %.1f, start limit %.1f %%\n",
        govEnabled_ ? "ON" : "OFF", govKp_, govKi_, govAccMs2_, govDecMs2_, govLaunchPct_);

    // Brake full travel time and hold drive, NVS "brake" (VehicleController owns the brake
    // estimate). A missing key reads as the default; an out-of-range stored value is logged and
    // ignored (default used, never rewritten).
    if (prefs.begin(BRAKE_NVS_NAMESPACE, true)) {
        int32_t travel = prefs.getUShort(BRAKE_TRAVEL_NVS_KEY, BRAKE_FULL_TRAVEL_TIME);
        int32_t hold = prefs.getUChar(BRAKE_HOLD_NVS_KEY, BRAKE_HOLD_SPEED);
        prefs.end();
        if (!brakeTravelMsValid(travel)) {
            Debug::printfFeature(DebugFeature::VEHICLE,
                "[BRAKE] Stored travel time %ld ms out of range (%d-%d ms) — ignored\n",
                (long)travel, BRAKE_TRAVEL_MS_MIN, BRAKE_TRAVEL_MS_MAX);
        }
        if (!brakeHoldPwmValid(hold)) {
            Debug::printfFeature(DebugFeature::VEHICLE,
                "[BRAKE] Stored hold drive %ld out of range (%d-%d) — ignored\n",
                (long)hold, BRAKE_HOLD_PWM_MIN, BRAKE_HOLD_PWM_MAX);
        }
        brakeTravelMs_ = (uint16_t)brakeTravelMsOrDefault(travel);
        brakeHoldPwm_ = (uint8_t)brakeHoldPwmOrDefault(hold);
    }
    Debug::printfFeature(DebugFeature::VEHICLE, "[BRAKE] Travel time: %u ms, hold drive: %u\n",
                         (unsigned)brakeTravelMs_, (unsigned)brakeHoldPwm_);

    // Pre-crank dwell and starter time limit, NVS "crank" (VehicleController owns them;
    // RelayController gets them RAM-only). A missing key reads as the default; an
    // out-of-range stored value is logged and ignored (default used, never rewritten).
    if (prefs.begin(CRANK_NVS_NAMESPACE, true)) {
        uint32_t dwell = prefs.getUShort(CRANK_DWELL_NVS_KEY, ACC_PRECRANK_DWELL_MS);
        uint32_t maxMs = prefs.getUShort(CRANK_MAX_NVS_KEY, CRANKING_TIMEOUT);
        prefs.end();
        if (!crankDwellMsValid(dwell)) {
            Debug::printfFeature(DebugFeature::VEHICLE,
                "[VEHICLE] Stored pre-crank delay %lu ms out of range (%d-%d ms) — ignored\n",
                (unsigned long)dwell, CRANK_DWELL_MS_MIN, CRANK_DWELL_MS_MAX);
        }
        if (!crankMaxMsValid(maxMs)) {
            Debug::printfFeature(DebugFeature::VEHICLE,
                "[VEHICLE] Stored starter time limit %lu ms out of range (%d-%d ms) — ignored\n",
                (unsigned long)maxMs, CRANK_MAX_MS_MIN, CRANK_MAX_MS_MAX);
        }
        crankDwellMs_ = crankDwellMsOrDefault(dwell);
        crankMaxMs_ = crankMaxMsOrDefault(maxMs);
    }
    relayController_.setPrecrankDwellMs(crankDwellMs_);
    relayController_.setCrankMaxMs(crankMaxMs_);
    Debug::printfFeature(DebugFeature::VEHICLE, "[VEHICLE] Pre-crank delay: %u ms, starter time limit: %u ms\n",
                         (unsigned)crankDwellMs_, (unsigned)crankMaxMs_);

    // Headlight washer, NVS "washer" (VehicleController owns it; RelayController gets it RAM-only).
    // fitted: missing = false (off after the update). pulse_ms: missing = the default; an
    // out-of-range stored value is logged and ignored (default used, never rewritten).
    {
        bool washerFitted = false;
        uint32_t washerPulse = WASHER_PULSE_MS_DEFAULT;
        if (prefs.begin(WASHER_NVS_NAMESPACE, true)) {
            washerFitted = prefs.getBool(WASHER_FITTED_NVS_KEY, false);
            washerPulse = prefs.getUShort(WASHER_PULSE_NVS_KEY, WASHER_PULSE_MS_DEFAULT);
            prefs.end();
        }
        if (!washerPulseMsValid(washerPulse)) {
            Debug::printfFeature(DebugFeature::VEHICLE,
                "[VEHICLE] Stored washer pulse %lu ms out of range (%d-%d ms) — ignored\n",
                (unsigned long)washerPulse, WASHER_PULSE_MS_MIN, WASHER_PULSE_MS_MAX);
        }
        relayController_.setWasherPulseMs(washerPulseMsOrDefault(washerPulse));
        relayController_.setWasherFitted(washerFitted);
        Debug::printfFeature(DebugFeature::VEHICLE, "[VEHICLE] Headlight washer: %s, pulse %u ms\n",
                             washerFitted ? "fitted" : "not fitted",
                             (unsigned)relayController_.getWasherPulseMs());
    }

    bool result = canController_.begin();
    canController_.setRPMPollInterval(CAN_POLL_INTERVAL_RPM);
    // The Bosch LWS steering-angle sensor shares this bus: every 0x305 frame goes to the
    // steering controller's decoder, and the zero-set runs here. Attached even if init
    // failed, so the steering reports `can_down` rather than `timeout`.
    canController_.attachLwsSink(&steering_.lwsSensor());
    steering_.attachCan(&canController_);
    return result;
}

static const char* inputSourceName(InputSource s) {
    return (s == InputSource::MAVLINK) ? INPUT_SOURCE_NAME_MAVLINK :
           (s == InputSource::WEB) ? INPUT_SOURCE_NAME_WEB : INPUT_SOURCE_NAME_FAILSAFE;
}

void VehicleController::update() {
    // The Bosch LWS is powered from the ACC line (ignition Relay_1): its CAN silence watchdog
    // runs only while the ignition is ACC or IGNITION (decision 1 of change
    // add-event-journal-and-link-recovery). Read-only use of the relay state.
    {
        const RelayController::IgnitionState ign = relayController_.getIgnitionState();
        canController_.setLwsPowered(ign == RelayController::IgnitionState::ACC ||
                                     ign == RelayController::IgnitionState::IGNITION);

        // Applied ignition state into OFF, by any path (RC, GCS, web, fail-safe allOff(),
        // starter escalation): the ECU is unpowered, so the engine cannot be running — clear
        // the stored CAN engine RPM. Otherwise the last RPM before OFF stays "valid" for up to
        // CAN_DATA_STALE_TIMEOUT and the next auto-crank is suppressed as "engine already
        // running" (change add-precrank-dwell-setting, design D4). Only the RPM is cleared.
        const bool ignOn = (ign != RelayController::IgnitionState::OFF);
        if (ignitionWentOff(prevIgnitionOn_, ignOn)) {
            canController_.clearEngineRpm();
            Debug::printlnFeature(DebugFeature::VEHICLE, "[VEHICLE] Ignition OFF - engine RPM cleared");
        }
        prevIgnitionOn_ = ignOn;
    }

    // Update CAN controller (read vehicle data from ECU)
    canController_.update();

    // Sample the 24V boost rail (rate-limited internally)
    updateRailMonitor();

    // Initialise the transmission once, on first engine-running detection (unless a web
    // gear command already did): sensor, else valid NVS state, else a step into NEUTRAL.
    if (!transmission_.isInitialised() && isEngineRunning()) {
        transmission_.initialise();
        Debug::printlnFeature(DebugFeature::VEHICLE, "[VEHICLE] Transmission initialized on engine start");
    }

    // Pass vehicle data to transmission for safety checks. Speed comes from the hall
    // sensor (the CAN speed field is dead); the CAN fields still drive the timeout
    // fallback used when the sensor reading is unavailable.
    CANController::VehicleData canData = canController_.getVehicleData();
    TransmissionVehicleData transData;
    transData.vehicleSpeed = canData.vehicleSpeed;
    transData.lastUpdateTime = canData.lastUpdateTime;
    transData.dataValid = canData.dataValid;
    transData.sensorSpeedMs = speedSensor_.getSpeedMs();
    transData.sensorSpeedValid = speedSensor_.isValid();
    transData.sensorSpeedSuspicious = speedSensor_.isSuspicious();
    transmission_.setVehicleData(transData);

    // Engine hour meter, from the SAME snapshot the transmission just got — no second
    // getVehicleData() call, so the two consumers can never see different data in one
    // iteration. An invalid CAN reading means the engine state is UNKNOWN, not "off": the
    // interval is discarded rather than counted, because an unknown state must not invent
    // hours. ENGINE_HOURS_MIN_RPM, not ENGINE_RUNNING_RPM_THRESHOLD — an hour meter must
    // count idling, which the 1500 RPM gear-change safety threshold sits above.
    engineHours_.update(canData.dataValid && canData.engineRPM >= ENGINE_HOURS_MIN_RPM, millis());

    // Update relay controller with the VALIDATED engine RPM (automatic cranking stop and the
    // "engine already running" crank suppression): 0 while the CAN data is invalid, so a stale
    // stored value never suppresses or cuts a crank (CrankLaw.h crankRpm()).
    relayController_.update(crankRpm(canData.dataValid, canData.engineRPM));

    // Expire the bench test-speed override. The fuse is the whole point: an override left on
    // must not survive as a silent steering restriction, so it clears itself whether or not
    // anyone is looking at the portal.
    if (steerTestSpeedSetMs_ != 0 &&
        (millis() - steerTestSpeedSetMs_) >= STEER_SCALE_TEST_SPEED_MS) {
        steerTestSpeedMs_ = 0.0f;
        steerTestSpeedSetMs_ = 0;
        Debug::printlnFeature(DebugFeature::VEHICLE,
            "[STEER] TEST speed override expired — back to the measured speed");
    }

    // Steering control mode for this iteration — BEFORE the MAVLink commands, so a change of
    // source (web takeover, FAILSAFE) or autopilot mode stops a rate drive in this same loop.
    updateSteerMode();

    // Process MAVLink commands if MAVLink is active
    if (currentInputSource_ == InputSource::MAVLINK) {
        processMavlinkCommands();
    } else {
        // No autopilot command path: keep the frame counter in step so a later return to
        // MAVLink never treats an old frame as a fresh rate command.
        lastMavCmdCount_ = mavlink_.getCommandCount();
        // MAVLink is not in control (fail-safe or web portal): the first fresh RC_CHANNELS sample
        // after the return is a BASELINE — nothing is re-applied, no re-crank (change
        // add-rc-channels-remote-buttons, design D3 / D7; replaces the re-sync of owner decisions
        // D-A, D-H). A GCS / web command given meanwhile stays in force until the next remote
        // change. The sample counter is kept in step so the baseline is taken on a NEW sample.
        remotes_.rebaseline();
        lastRcSampleCount_ = mavlink_.getRcSampleCount();
        // The scale is a property of the AUTOPILOT command path alone. With the web or the
        // fail-safe in charge nothing is being scaled, so the reported scale must say so rather
        // than freeze at whatever the autopilot path last computed — a stale 0.18 on the portal
        // and on STEER_SCA would read as a restriction that is not actually in force. The slew
        // baseline is cleared too, so a return to MAVLink adopts its first target directly.
        steerScaleApplied_ = 1.0f;
        steerScaleLastMs_ = 0;
    }

    // Journal the active remote (rc_remote) and the end of an arm / disarm request (ap_arm),
    // whichever source is in control.
    journalRemoteEvents();

    // Perform a latched trip reset. The transport validates and acknowledges the COMMAND_LONG
    // but never holds a SpeedSensor& — the vehicle layer owns the counters, so the request is
    // consumed here regardless of which input source is active.
    //
    // ONE gesture clears BOTH trip readings. The trip distance and the trip hours describe the
    // same "since the operator last pressed reset" interval in two units, so a command that
    // zeroed one and left the other would leave the pair permanently incomparable. This is the
    // ONLY call site of EngineHourMeter::resetTrip(): there is no second command, no extra
    // param1 magic and no web control — deliberately, so the two can never diverge.
    if (mavlink_.consumeTripResetRequest()) {
        speedSensor_.resetTrip();
        engineHours_.resetTrip();   // TRIP hours only — the TOTAL hour meter is untouched
    }

    // Apply fail-safe if needed
    applyFailsafe();

    // Re-apply the limiter to the STANDING web throttle demand every loop. The MAVLink path
    // already re-reads its channel every iteration, so it was always re-limited; the web path
    // used to clamp only at command time, which meant a vehicle accelerating past the ceiling on
    // an unchanged 80 % slider was never clamped until the operator touched the slider again.
    // Calibration owns the servo directly, and the gear-boost PID writes µs (or the shift idle
    // hold keeps idle) — both stay clear.
    if (currentInputSource_ == InputSource::WEB && !isThrottleLockedForShift() && !throttle_.isCalibrating()) {
        float demandPct = webThrottleDemandPct_;
        const bool clip = shouldClipThrottle();
        if (clip) {
            demandPct = min(TRANS_UNKNOWN_GEAR_THROTTLE_MAX, demandPct);
        }
        throttle_.setThrottlePercent(commandThrottlePct(demandPct, clip, currentBrakeTarget_ > 0.0f));
    }

    // Speed governor: no throttle evaluation in this loop (fail-safe, gear-change lock,
    // calibration, a MAVLink frame gap) — today's code owns the throttle; reset the governor so
    // the next evaluation re-engages bumplessly (change add-speed-governor, D3 / D8).
    if (!govEvaluated_) {
        govNotEvaluated();
    }
    govEvaluated_ = false;

    // PID-controlled RPM boost during gear changes or manual test (overrides MAVLink/web throttle).
    // A gear change starts the PID only with the boost switch on and no idle hold in progress
    // (switching it on mid-shift keeps the hold; the PID runs from the next gear change). The
    // manual test ignores the switch.
    if (gearBoostActive_ || boostManualActive_ ||
        (transmission_.needsThrottleBoost() && boostGearEnabled_ && !shiftIdleHold_)) {
        updateGearBoostPID();
    }

    // Boost switched off: the gear change holds the throttle at idle instead
    updateShiftIdleHold();

    // Update steering position control (after canController_.update(): it sees this
    // iteration's angle frames)
    steering_.update();

    // Re-derive the steering mode once more: steering_.update() may just have changed the
    // sensor health, and the MAVLink report / web telemetry built after this loop must see
    // a mode consistent with it (steer_mode is position exactly when steer_sensor_ok).
    updateSteerMode();

    // Final answer to a pending "Set sensor zero"
    if (steerZeroResponsePortal_ != nullptr &&
        steering_.getZeroState() != SteeringController::ZeroState::RUNNING) {
        if (steering_.getZeroState() == SteeringController::ZeroState::OK) {
            steerZeroResponsePortal_->sendResponse(true,
                "Sensor zero confirmed (angle 0.0°) — capture Left and Right again");
        } else {
            const char* why = steering_.getZeroError();
            String reason = why ? String(why) : String("unknown");
            if (reason == "range_latched") reason += " — restart the vehicle and retry";
            steerZeroResponsePortal_->sendResponse(false, "Sensor zero failed: " + reason);
        }
        steerZeroResponsePortal_ = nullptr;
    }

    // Update position control for transmission actuator
    transmission_.update();

    // Brake motor current (change add-brake-current-contact-control, stage 1): channel follow +
    // sampling + stroke recorder, on the drive in force from the previous iteration. Measured
    // only — the brake control below does not read it.
    const uint32_t brakeNowMs = millis();
    brakeSense_.update(brakeNowMs, brake_.lastSpeed(), isBrakeReleased());

    // Update brake actuator control (a bench test stroke bypasses it while it runs)
    if (brakeTestActive_) {
        updateBrakeTest(brakeNowMs);
    } else {
        updateBrakeControl();
    }
}

void VehicleController::setInputSource(InputSource source) {
    if (currentInputSource_ != source) {
        Debug::printfFeature(DebugFeature::VEHICLE, "[INPUT] Source changed: %s -> %s\n",
                     (currentInputSource_ == InputSource::MAVLINK) ? INPUT_SOURCE_NAME_MAVLINK :
                     (currentInputSource_ == InputSource::WEB) ? INPUT_SOURCE_NAME_WEB :
                     INPUT_SOURCE_NAME_FAILSAFE,
                     (source == InputSource::MAVLINK) ? INPUT_SOURCE_NAME_MAVLINK :
                     (source == InputSource::WEB) ? INPUT_SOURCE_NAME_WEB :
                     INPUT_SOURCE_NAME_FAILSAFE);
        EventJournal::log(JSrc::SRC, JLvl::I, "change", "from=%s to=%s",
                          inputSourceName(currentInputSource_), inputSourceName(source));
        endBrakeTest("source change");   // a bench test stroke never outlives web control
        if (source == InputSource::WEB) {
            webThrottleDemandPct_ = 0.0f;
            throttle_.idle();
        }
        prevInputSource_ = currentInputSource_;
    }
    currentInputSource_ = source;
}

void VehicleController::setWebControl(bool on) {
    if (webControl_ == on) return;
    webControl_ = on;
    Debug::printfFeature(DebugFeature::VEHICLE, "[INPUT] Web control %s\n", on ? "ENGAGED (MAVLink ignored)" : "RELEASED");
    if (on) {
        // Snap to a safe state on takeover so we don't inherit the autopilot's live throttle.
        // Steering / gear / brake hold their current positions (no lurch).
        throttle_.idle();
        webThrottleDemandPct_ = 0.0f;   // never inherit a stale demand into the next loop
        gearBoostActive_ = false;
        boostManualActive_ = false;
    }
}

void VehicleController::processWebCommand(const WebPortal::WebCommand& cmd, WebPortal& webPortal) {
    if (!cmd.hasCommand) {
        return;
    }
    Debug::printfFeature(DebugFeature::VEHICLE, "[WEB] Command %s\n", cmd.cmd);
    // Special commands that work regardless of input source
    if (cmd.cmd == "set_gear_default") {
        processSetGearDefaultCommand(cmd.strValue, cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_gear_code" || cmd.cmd == "reset_gear_codes") {
        // Gear code calibration is aztec-only (3-bit gear code); the quad bike senses
        // one line per gear. Answer explicitly so an old cached page gets a reply.
        webPortal.sendResponse(false, "Gear codes not used on this vehicle");
        return;
    } else if (cmd.cmd == "move_to_position") {
        processMoveToPositionCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_ignition") {
        // Ignition control always available (not restricted by input source)
        processIgnitionCommand(cmd.strValue, webPortal);
        return;
    } else if (cmd.cmd == "set_light") {
        // Light control always available (not restricted by input source)
        processLightCommand(cmd.boolValue, webPortal);
        return;
    } else if (cmd.cmd == "set_wheel_lock") {
        // Front-wheel lock: not restricted by input source; rejected on aztec (not fitted)
        processWheelLockCommand(cmd.boolValue, webPortal);
        return;
    } else if (cmd.cmd == "wash_headlights") {
        // Headlight washer pulse: not restricted by input source (like set_light / set_wheel_lock);
        // RelayController accepts it only with the washer fitted and the ignition on
        processWashCommand(webPortal);
        return;
    } else if (cmd.cmd == "set_washer_fitted") {
        processSetWasherFittedCommand(cmd.boolValue, webPortal);
        return;
    } else if (cmd.cmd == "set_washer_pulse_ms") {
        processSetWasherPulseCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_relay_test") {
        // Relay wiring test: not restricted by input source; RelayController only
        // accepts an ON while the ignition is OFF and no function relay is energized
        processRelayTestCommand(cmd.relay, cmd.boolValue, webPortal);
        return;
    } else if (cmd.cmd == "set_relay_board") {
        // Relay board selection: only changes the stored value (applies after reboot), so
        // it is accepted regardless of input source and ignition state
        processRelayBoardCommand(cmd.strValue, webPortal);
        return;
    } else if (cmd.cmd == "set_boost") {
        // 24V boost rail always available (guarded: disable needs ignition OFF)
        processBoostCommand(cmd.boolValue, webPortal);
        return;
    } else if (cmd.cmd == "steer_cal_center" || cmd.cmd == "steer_cal_left" || cmd.cmd == "steer_cal_right") {
        processSteerCalCommand(cmd.cmd, webPortal);
        return;
    } else if (cmd.cmd == "steer_lws_zero") {
        // Sensor zero-set: no ignition / RPM / standstill precondition, any input source
        processSteerZeroCommand(webPortal);
        return;
    } else if (cmd.cmd == "steer_jog") {
        processSteerJogCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "steer_nudge") {
        processSteerNudgeCommand((int8_t)cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_web_control") {
        processWebControlCommand(cmd.boolValue, webPortal);
        return;
    } else if (cmd.cmd == "test_boost") {
        processBoostTestCommand(cmd.boolValue, webPortal);
        return;
    } else if (cmd.cmd == "set_boost_rpm") {
        processSetBoostRpmCommand((int32_t)cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_boost_enabled") {
        processSetBoostEnabledCommand(cmd.boolValue, webPortal);
        return;
    } else if (cmd.cmd == "throttle_cal_begin") {
        processThrottleCalBegin(webPortal);
        return;
    } else if (cmd.cmd == "throttle_cal_idle") {
        processThrottleCalJog(false, (uint16_t)cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "throttle_cal_full") {
        processThrottleCalJog(true, (uint16_t)cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "throttle_cal_save") {
        processThrottleCalSave(webPortal);
        return;
    } else if (cmd.cmd == "throttle_cal_cancel") {
        processThrottleCalCancel(webPortal);
        return;
    } else if (cmd.cmd == "speed_cal_ppr") {
        processSpeedCalPprCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "speed_cal_circ") {
        processSpeedCalCircCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_speed_limit_floor") {
        processSetSpeedLimitFloorCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_speed_limit_slew") {
        processSetSpeedLimitSlewCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_gov_enabled") {
        processSetGovEnabledCommand(cmd.boolValue, webPortal);
        return;
    } else if (cmd.cmd == "set_gov_kp") {
        processSetGovKpCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_gov_ki") {
        processSetGovKiCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_gov_acc") {
        processSetGovAccCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_gov_dec") {
        processSetGovDecCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_gov_launch") {
        processSetGovLaunchCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_throttle_open_slew") {
        processSetThrottleOpenSlewCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_steer_sca_base") {
        processSetSteerScaBaseCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_steer_park_enabled") {
        processSetSteerParkEnabledCommand(cmd.boolValue, webPortal);
        return;
    } else if (cmd.cmd == "set_steer_park_rung") {
        processSetSteerParkRungCommand(cmd.floatValue, cmd.strValue, webPortal);
        return;
    } else if (cmd.cmd == "set_steer_park_tol") {
        processSetSteerParkTolCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_steer_park_max") {
        processSetSteerParkMaxCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_brake_travel_ms") {
        processSetBrakeTravelMsCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_brake_hold_pwm") {
        processSetBrakeHoldPwmCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "brake_rec_arm") {
        // Stroke recorder: passive, any input source
        processBrakeRecArmCommand(webPortal);
        return;
    } else if (cmd.cmd == "brake_rec_stop") {
        processBrakeRecStopCommand(webPortal);
        return;
    } else if (cmd.cmd == "brake_test") {
        // Bench test stroke: checks the WEB source itself, for its own refusal text
        processBrakeTestCommand(cmd.floatValue, cmd.ms, webPortal);
        return;
    } else if (cmd.cmd == "set_crank_dwell_ms") {
        processSetCrankDwellCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_crank_max_ms") {
        processSetCrankMaxCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "set_test_speed") {
        processSetTestSpeedCommand(cmd.floatValue, webPortal);
        return;
    } else if (cmd.cmd == "can_probe") {
        // ECU capability probe — available regardless of input source (diagnostic)
        processCanProbeCommand(webPortal);
        return;
    } else if (cmd.cmd == "can_sniff") {
        // CAN bus sniffer — diagnostic, available regardless of input source
        processCanSniffCommand(webPortal);
        return;
    }

    Debug::printfFeature(DebugFeature::VEHICLE, "[WEB] Command end %s\n", cmd.cmd);
    if (currentInputSource_ != InputSource::WEB) {
        webPortal.sendResponse(false, "MAVLink control active");
        return;
    }

    // Process control commands
    if (cmd.cmd == "set_gear") {
        processGearCommand(cmd.strValue, webPortal);
    } else if (cmd.cmd == "set_steering") {
        processSteeringCommand(cmd.floatValue, webPortal);
    } else if (cmd.cmd == "steer_angle") {
        processSteerAngleCommand(cmd.floatValue, webPortal);
    } else if (cmd.cmd == "set_throttle") {
        processThrottleCommand(cmd.floatValue, webPortal);
    } else if (cmd.cmd == "set_brake") {
        processBrakeCommand(cmd.floatValue, webPortal);
    }
}

String VehicleController::getCurrentGearString() const {
    TransmissionController::Gear gear = transmission_.getCurrentGear();
    switch (gear) {
        case TransmissionController::Gear::GEAR_REVERSE: return "R";
        case TransmissionController::Gear::GEAR_NEUTRAL: return "N";
        case TransmissionController::Gear::GEAR_LOW: return "L";
        case TransmissionController::Gear::GEAR_HIGH: return "H";
        // Physical gear unknown (ambiguous switches or a faulted input expander):
        // report it as unknown rather than presenting a plausible gear as current.
        default: return "?";
    }
}

int8_t VehicleController::getTravelDirection() const {
    // PHYSICAL gear only — see the header. Both forward ratios drive the same direction.
    switch (transmission_.getPhysicalGear()) {
        case TransmissionController::Gear::GEAR_REVERSE: return -1;
        case TransmissionController::Gear::GEAR_LOW:     return  1;
        case TransmissionController::Gear::GEAR_HIGH:    return  1;
        // NEUTRAL, and GEAR_UNKNOWN (ambiguous switches, faulted input expander, or the
        // brief mid-shift window): no direction to report, so the sample is suppressed
        // rather than signed by a guess.
        default: return 0;
    }
}

String VehicleController::getTargetGearString() const {
    TransmissionController::Gear gear = transmission_.getTargetGear();
    switch (gear) {
        case TransmissionController::Gear::GEAR_REVERSE: return "R";
        case TransmissionController::Gear::GEAR_NEUTRAL: return "N";
        case TransmissionController::Gear::GEAR_LOW: return "L";
        case TransmissionController::Gear::GEAR_HIGH: return "H";
        default: return "?";   // GEAR_UNKNOWN: not initialised
    }
}

String VehicleController::getFromGearString() const {
    TransmissionController::Gear gear = transmission_.getFromGear();
    switch (gear) {
        case TransmissionController::Gear::GEAR_REVERSE: return "R";
        case TransmissionController::Gear::GEAR_NEUTRAL: return "N";
        case TransmissionController::Gear::GEAR_LOW: return "L";
        case TransmissionController::Gear::GEAR_HIGH: return "H";
        default: return "?";   // GEAR_UNKNOWN: not initialised
    }
}

void VehicleController::applyFailsafe() {
    if (currentInputSource_ == InputSource::FAILSAFE && !failsafeApplied_) {
        Debug::printlnFeature(DebugFeature::VEHICLE, "[FAILSAFE] Entering safe state");
        EventJournal::log(JSrc::SRC, JLvl::W, "failsafe_enter", "from=%s", inputSourceName(prevInputSource_));
        // Centres with a healthy sensor; refused without one (never centres blind). A rate
        // drive was already stopped this iteration: FAILSAFE makes the mode BLOCKED and
        // updateSteerMode() ran stopRate() before this.
        steering_.setSteeringPercent(0.0f);
        throttle_.idle();
        webThrottleDemandPct_ = 0.0f;  // a demand that outlives the idle would reopen the throttle
        endBrakeTest("failsafe");   // normally already ended by the source change
        brake_.stop();         // Stop brake actuator (hold position)
        brakeIsMoving_ = false;
        brakeSensorTriggerTime_ = 0;  // Reset sensor trigger
        transmission_.stop();  // Stop transmission actuator
        relayController_.allOff();  // Turn off ignition and lights
        // A fail-safe is a power-down in every respect that matters to the persisted counters
        // (distance and engine hours), so flush both once here — on entry only, guarded by
        // !failsafeApplied_ above.
        speedSensor_.persistDistance();
        engineHours_.persist();
        // No re-sync on the way back: update() re-baselines the remote inputs in every loop whose
        // source is not MAVLink, so a switch left in ON does not re-crank after recovery.
        failsafeApplied_ = true;
    } else if (currentInputSource_ != InputSource::FAILSAFE && failsafeApplied_) {
        Debug::printlnFeature(DebugFeature::VEHICLE, "[FAILSAFE] Exiting safe state");
        EventJournal::log(JSrc::SRC, JLvl::I, "failsafe_exit", "to=%s", inputSourceName(currentInputSource_));
        brake_.stop();  // Ensure brake is stopped before handing control
        failsafeApplied_ = false;
    }
}

void VehicleController::updateSteerMode() {
    const bool sourceIsMavlink = (currentInputSource_ == InputSource::MAVLINK);
    const bool apKnown = mavlink_.hasAutopilotMode();
    const bool apManual = mavlink_.getAutopilotCustomMode() == ROVER_CUSTOM_MODE_MANUAL;
    const SteerMode mode = steerModeSelect(steering_.isSensorOk(), sourceIsMavlink, apKnown, apManual);
    if (mode == steerMode_) return;

    // Reason: the sensor state when it is what changed, else the source, else the autopilot mode.
    char reason[40];
    if (mode == SteerMode::POSITION) {
        snprintf(reason, sizeof(reason), "sensor OK");
    } else if (steerMode_ == SteerMode::POSITION) {
        snprintf(reason, sizeof(reason), "sensor %s",
                 SteeringController::faultToken(steering_.getSensorFault()));
    } else if (!sourceIsMavlink) {
        snprintf(reason, sizeof(reason), "source %s",
                 (currentInputSource_ == InputSource::WEB) ? INPUT_SOURCE_NAME_WEB : INPUT_SOURCE_NAME_FAILSAFE);
    } else if (!apKnown) {
        snprintf(reason, sizeof(reason), "autopilot mode unknown");
    } else if (apManual) {
        snprintf(reason, sizeof(reason), "autopilot MANUAL");
    } else {
        snprintf(reason, sizeof(reason), "autopilot mode %lu", (unsigned long)mavlink_.getAutopilotCustomMode());
    }
    Debug::printfFeature(DebugFeature::SERVO, "[STEER] mode: %s -> %s (%s)\n",
                         steerModeToken(steerMode_), steerModeToken(mode), reason);
    {
        char tok[sizeof(reason)];   // journal values carry no spaces
        size_t i = 0;
        for (; reason[i] != '\0' && i < sizeof(tok) - 1; i++) tok[i] = (reason[i] == ' ') ? '_' : reason[i];
        tok[i] = '\0';
        EventJournal::log(JSrc::STEER, JLvl::I, "mode", "from=%s to=%s reason=%s",
                          steerModeToken(steerMode_), steerModeToken(mode), tok);
    }

    // Every change stops a rate-owned drive (a web jog/nudge and a closed-loop move are
    // untouched) and every entry into RATE needs the stick centred once before motion.
    if (steerMode_ == SteerMode::RATE) {
        steering_.stopRate();
    }
    if (mode == SteerMode::RATE) {
        steering_.disarmRate();
        Debug::printlnFeature(DebugFeature::SERVO, "[STEER] rate mode: centre the stick to arm");
    }
    steerMode_ = mode;
}

void VehicleController::processMavlinkCommands() {
    // Fresh-frame detection for the rate drive: the decoded channels are re-read every loop,
    // but only a NEW SERVO_OUTPUT_RAW may refresh the rate jog (else a stale value would keep
    // the motor running past STEER_JOG_TIMEOUT_MS).
    const uint32_t cmdCount = mavlink_.getCommandCount();
    const bool freshFrame = (cmdCount != lastMavCmdCount_);
    lastMavCmdCount_ = cmdCount;

    if (!mavlink_.isSignalValid()) {
        // Safety check. Not in control this loop: the next remote sample is a baseline.
        remotes_.rebaseline();
        lastRcSampleCount_ = mavlink_.getRcSampleCount();
        return;
    }

    // Apply steering, speed-scaled. applySteeringScale() sits BETWEEN the transport's decoded
    // command and the actuator — the same place ArduPilot's own MANUAL_OPTIONS scaling sat,
    // only on the side of the link that owns the speed measurement. The web set_steering path
    // below is deliberately NOT scaled: it is a bench control with no road speed behind it.
    // In RATE mode (no sensor, MANUAL) the same scaled value is a rotation-rate command,
    // passed on once per fresh frame; POSITION and BLOCKED keep the percent path (refused
    // without a sensor).
    float steeringPct = applySteeringScale(mavlink_.getSteering());
    if (steerMode_ == SteerMode::RATE) {
        if (freshFrame) {
            steering_.setRateCommand(steeringPct);
        }
    } else {
        steering_.setSteeringPercent(steeringPct);
    }

    // Apply throttle — skipped while the gear change owns it (boost PID or shift idle hold)
    if (!isThrottleLockedForShift()) {
        float throttlePct = mavlink_.getThrottle();
        const bool clip = shouldClipThrottle();
        if (clip) {
            throttlePct = min(TRANS_UNKNOWN_GEAR_THROTTLE_MAX, throttlePct);
        }
        // The RC brake (channel 2 below centre) already makes getThrottle() 0 = governor stop;
        // the brake target is passed for symmetry with the web path (design D9).
        throttle_.setThrottlePercent(commandThrottlePct(throttlePct, clip, currentBrakeTarget_ > 0.0f));
    }

    // Apply brake
    float brakePct = mavlink_.getBrake();
    applyBrake(brakePct);

    // Gear / ignition / arm / light from the remote buttons and switches (RC_CHANNELS), "last
    // change wins" with the GCS commands. Servo outputs 3-8 drive nothing (since 1.6.4). The
    // front-wheel / diff lock and the headlight washer are not remote functions.
    processRemoteInputs();
}

void VehicleController::processRemoteInputs() {
    // Stale stream: buttons and switches inert, steering / throttle unaffected (they come from
    // SERVO_OUTPUT_RAW above). The first sample after it returns is a baseline.
    if (!mavlink_.isRcChannelsFresh()) {
        remotes_.onStale();
        lastRcSampleCount_ = mavlink_.getRcSampleCount();
        return;
    }

    // One decoder step per FRESH sample (counter compare), not per loop: the confirmation counts
    // are in samples (≈ 40 ms each at 25 Hz).
    const uint32_t n = mavlink_.getRcSampleCount();
    if (n != lastRcSampleCount_) {
        lastRcSampleCount_ = n;
        RcSample smp;
        smp.chancount = mavlink_.getRcChancount();
        smp.pulse[RC_BTN_GEAR]     = mavlink_.getRcChannel(RcChannelConfig::PULSE_GEAR);
        smp.pulse[RC_BTN_IGNITION] = mavlink_.getRcChannel(RcChannelConfig::PULSE_IGNITION);
        smp.pulse[RC_BTN_ARM]      = mavlink_.getRcChannel(RcChannelConfig::PULSE_ARM);
        smp.pulse[RC_BTN_LIGHT]    = mavlink_.getRcChannel(RcChannelConfig::PULSE_LIGHT);
        smp.level[RC_LVL_GEAR]     = mavlink_.getRcChannel(RcChannelConfig::LEVEL_GEAR);
        smp.level[RC_LVL_IGNITION] = mavlink_.getRcChannel(RcChannelConfig::LEVEL_IGNITION);
        smp.level[RC_LVL_LIGHT]    = mavlink_.getRcChannel(RcChannelConfig::LEVEL_LIGHT);
        const RcRemoteEvents ev = remotes_.step(smp);
        if (ev.baseline) {
            Debug::printfFeature(DebugFeature::VEHICLE, "[RC] baseline: %s remote n=%u (no action)\n",
                                 rcRemoteToken(ev.kind), (unsigned)smp.chancount);
        }
        for (uint8_t i = 0; i < RC_BTN_COUNT; i++) {
            if (ev.press[i]) onPulsePress(i);
        }
        for (uint8_t i = 0; i < RC_LVL_COUNT; i++) {
            if (ev.changed[i]) onLevelChange(i, ev.value[i]);
        }
    }

    // Pending level-remote gear: retried every loop until the engine runs and setGear() accepts
    // (today's retry, owner decision D-E); replaced by a later switch change, cancelled by an
    // accepted GCS gear / pulse press and by a baseline.
    if (remotes_.gearPending && isEngineRunning()) {
        const TransmissionController::Gear gear = vcmdGearToTrans(remotes_.pendingGear);
        bool accepted = transmission_.setGear(gear);
        if (accepted || transmission_.getTargetGear() == gear) {
            remotes_.gearDone();
            Debug::printfFeature(DebugFeature::VEHICLE, "[RC] switch gear %s applied\n",
                                 transmission_.getGearName(gear));
        }
        // If not accepted (e.g. speed interlock), the gear stays pending → retry next loop
    }
}

void VehicleController::onPulsePress(uint8_t button) {
    const bool relaysOk = relayController_.isAvailable();
    switch (button) {
        case RC_BTN_GEAR: {
            // Toggle from the DESTINATION gear: L → R, R → L, N → L, H → R, UNKNOWN → L. Same
            // interlock as a GCS gear under MAVLink control; a refused press is DROPPED.
            const TransmissionController::Gear dest = transmission_.getDestinationGear();
            const TransmissionController::Gear gear = vcmdGearToTrans(rcGearToggleTarget(transToVcmdGear(dest)));
            VcmdGearInputs in;
            in.underMavlink = isUnderMavlinkControl();
            in.engineRunning = isEngineRunning();
            in.transInitialised = transmission_.isInitialised();
            in.alreadyAtTarget = in.transInitialised && dest == gear;
            in.speedOk = transmission_.canChangeGear(gear);
            bool doSet = false;
            VehicleCmdOutcome o = vcmdGearDecide(in, doSet);
            if (doSet && !transmission_.setGear(gear) && transmission_.getTargetGear() != gear) {
                o = vcmdFailed();   // defensive: setGear() refused for a reason not checked above
            }
            if (o.result == VehicleCmdResult::ACCEPTED) {
                remotes_.onGearAccepted();   // supersedes a pending level gear
                Debug::printfFeature(DebugFeature::VEHICLE, "[RC] gear press -> %s\n",
                                     transmission_.getGearName(gear));
            } else {
                Debug::printfFeature(DebugFeature::VEHICLE, "[RC] gear press dropped (reason %u)\n",
                                     (unsigned)o.reason);
            }
            break;
        }
        case RC_BTN_IGNITION: {
            if (!relaysOk) {
                Debug::printlnFeature(DebugFeature::VEHICLE, "[RC] ignition press dropped (relays unavailable)");
                break;
            }
            if (rcIgnitionIsOn((uint8_t)relayController_.getIgnitionState(), relayController_.isCrankPending())) {
                // ON (IGNITION, CRANKING, or the pre-crank dwell) → OFF; aborts a dwell / crank.
                Debug::printlnFeature(DebugFeature::VEHICLE, "[RC] ignition press -> OFF");
                ignitionOffAndPersist();
                break;
            }
            VcmdIgnAction action = VcmdIgnAction::NONE;
            vcmdIgnitionDecide(VCMD_IGN_ON, isUnderMavlinkControl(), relaysOk, isEngineRunning(), action);
            if (action == VcmdIgnAction::CRANK) {
                Debug::printfFeature(DebugFeature::VEHICLE, "[RC] ignition press -> ON, arming pre-crank dwell (%u ms)\n",
                                     (unsigned)crankDwellMs_);
                relayController_.requestCrank();
            } else if (action == VcmdIgnAction::IGNITION_NO_CRANK) {
                Debug::printlnFeature(DebugFeature::VEHICLE, "[RC] ignition press -> ON (engine running, no crank)");
                relayController_.setIgnitionState(RelayController::IgnitionState::IGNITION);
            } else {
                Debug::printlnFeature(DebugFeature::VEHICLE, "[RC] ignition press dropped");
            }
            break;
        }
        case RC_BTN_ARM: {
            // The ESP32 applies no interlock of its own: the autopilot's arming checks decide.
            bool known = false;
            const bool armed = mavlink_.isAutopilotArmed(known);
            if (!known) {
                Debug::printlnFeature(DebugFeature::VEHICLE, "[RC] arm press dropped (autopilot armed state unknown)");
            } else if (!mavlink_.requestArmDisarm(!armed)) {
                Debug::printfFeature(DebugFeature::VEHICLE, "[RC] %s press dropped (busy / no autopilot)\n",
                                     armed ? "disarm" : "arm");
            } else {
                Debug::printfFeature(DebugFeature::VEHICLE, "[RC] arm press -> %s requested\n",
                                     armed ? "DISARM" : "ARM");
            }
            break;
        }
        case RC_BTN_LIGHT:
            if (!relaysOk) {
                Debug::printlnFeature(DebugFeature::VEHICLE, "[RC] light press dropped (relays unavailable)");
                break;
            }
            relayController_.setFrontLight(!relayController_.getFrontLight());
            Debug::printfFeature(DebugFeature::VEHICLE, "[RC] light press -> %s\n",
                                 relayController_.getFrontLight() ? "ON" : "OFF");
            break;
        default:
            break;
    }
}

void VehicleController::onLevelChange(uint8_t level, int8_t pos) {
    switch (level) {
        case RC_LVL_GEAR:
            // Already the pending level gear (RcRemoteState::step()); applied in processRemoteInputs().
            Debug::printfFeature(DebugFeature::VEHICLE, "[RC] switch gear -> %s (pending)\n",
                                 transmission_.getGearName(vcmdGearToTrans(pos)));
            break;
        case RC_LVL_IGNITION:
            // Cranking is sequenced inside RelayController, which enforces a pre-crank dwell: the
            // starter (R2) does not engage until the ignition/ECU line (R1) has been powered for
            // the configured pre-crank dwell (NVS "crank"/dwell_ms, set from the web, default
            // ACC_PRECRANK_DWELL_MS; immediately if R1 was already up that long).
            if (pos == VCMD_IGN_OFF) {
                Debug::printlnFeature(DebugFeature::VEHICLE, "[RC] switch ignition -> OFF");
                ignitionOffAndPersist();
            } else if (pos == VCMD_IGN_ACC) {
                Debug::printlnFeature(DebugFeature::VEHICLE, "[RC] switch ignition -> ACC");
                relayController_.setIgnitionState(RelayController::IgnitionState::ACC);
            } else {
                // A confirmed change to ON arms the dwell-gated auto-crank; RelayController::update()
                // suppresses it while the engine runs.
                Debug::printfFeature(DebugFeature::VEHICLE, "[RC] switch ignition -> ON, arming pre-crank dwell (%u ms)\n",
                                     (unsigned)crankDwellMs_);
                relayController_.requestCrank();
            }
            break;
        case RC_LVL_LIGHT:
            Debug::printfFeature(DebugFeature::VEHICLE, "[RC] switch light -> %s\n", pos == 1 ? "ON" : "OFF");
            relayController_.setFrontLight(pos == 1);
            break;
        default:
            break;
    }
}

void VehicleController::journalRemoteEvents() {
    const RcRemoteKind k = getRcRemoteKind();
    if (k != journalRcKind_) {
        Debug::printfFeature(DebugFeature::VEHICLE, "[RC] active remote: %s -> %s (n=%u)\n",
                             rcRemoteToken(journalRcKind_), rcRemoteToken(k), (unsigned)mavlink_.getRcChancount());
        EventJournal::log(JSrc::SRC, JLvl::I, "rc_remote", "from=%s to=%s n=%u",
                          rcRemoteToken(journalRcKind_), rcRemoteToken(k), (unsigned)mavlink_.getRcChancount());
        journalRcKind_ = k;
    }
    ApCmdOutcome r;
    if (mavlink_.consumeArmResult(r)) {
        EventJournal::log(JSrc::SRC, r.result == ApCmdResult::ACCEPTED ? JLvl::I : JLvl::W, "ap_arm",
                          "req=%s result=%s tries=%u", r.token ? "arm" : "disarm",
                          apCmdResultToken(r.result), (unsigned)r.tries);
    }
}

void VehicleController::ignitionOffAndPersist() {
    const bool wasOff = (relayController_.getIgnitionState() == RelayController::IgnitionState::OFF);
    relayController_.setIgnitionState(RelayController::IgnitionState::OFF);
    // Flush the persisted counters (distance and engine hours) on the TRANSITION into OFF only,
    // so a normal shutdown loses nothing.
    if (!wasOff) {
        speedSensor_.persistDistance();
        engineHours_.persist();
    }
}

uint16_t VehicleController::getVehicleCapsMask() const {
    // Bits 0-5 fixed at boot. Both transmissions know R/N/H/L; ignition and headlight are relay
    // functions on every build; the lock only where RELAY_WHEEL_LOCK_FITTED. No handbrake on this
    // build (master: X6 is the steering VESC) — bit5 is never set. Bit6 (headlight washer) is NOT
    // fixed at boot: it follows the persisted washer fitted switch (0x1F not fitted, the default /
    // 0x5F fitted). Relay availability is runtime and recoverable: it gives FAILED, it does not
    // clear bits.
    return vehicleCapsMask(true, true, true, true, isWheelLockFitted(), false, isWasherFitted());
}

VehicleCmdOutcome VehicleController::executeVehicleCommand(VehicleCmdFunction fn, int32_t value) {
    const bool underMavlink = isUnderMavlinkControl();
    const bool relaysOk = relayController_.isAvailable();
    VehicleCmdOutcome o = vcmdFailed();

    switch (fn) {
        case VehicleCmdFunction::GEAR: {
            const TransmissionController::Gear gear = vcmdGearToTrans((int8_t)value);
            VcmdGearInputs in;
            in.underMavlink = underMavlink;
            in.engineRunning = isEngineRunning();
            in.transInitialised = transmission_.isInitialised();
            in.alreadyAtTarget = in.transInitialised && transmission_.getDestinationGear() == gear;
            in.speedOk = transmission_.canChangeGear(gear);
            bool doSet = false;
            o = vcmdGearDecide(in, doSet);
            if (doSet) {
                const bool accepted = transmission_.setGear(gear);
                if (!accepted && transmission_.getTargetGear() != gear) {
                    o = vcmdFailed();   // defensive: setGear() refused for a reason not checked above
                }
            }
            if (o.result == VehicleCmdResult::ACCEPTED) {
                remotes_.onGearAccepted();   // last change wins over a pending level-remote gear
            }
            Debug::printfFeature(DebugFeature::VEHICLE, "[GCS] Gear %s: result %u reason %u\n",
                                 transmission_.getGearName(gear), (unsigned)o.result, (unsigned)o.reason);
            break;
        }
        case VehicleCmdFunction::IGNITION: {
            VcmdIgnAction action = VcmdIgnAction::NONE;
            o = vcmdIgnitionDecide(value, underMavlink, relaysOk, isEngineRunning(), action);
            switch (action) {
                case VcmdIgnAction::OFF:
                    ignitionOffAndPersist();
                    break;
                case VcmdIgnAction::ACC:
                    relayController_.setIgnitionState(RelayController::IgnitionState::ACC);
                    break;
                case VcmdIgnAction::IGNITION_NO_CRANK:
                    // Engine already running: no crank. ACC and IGNITION drive the same relays.
                    if (relayController_.getIgnitionState() != RelayController::IgnitionState::CRANKING) {
                        relayController_.setIgnitionState(RelayController::IgnitionState::IGNITION);
                    }
                    break;
                case VcmdIgnAction::CRANK:
                    Debug::printfFeature(DebugFeature::VEHICLE, "[GCS] IGNITION ON - arming pre-crank dwell (%u ms)\n",
                                         (unsigned)crankDwellMs_);
                    relayController_.requestCrank();
                    break;
                case VcmdIgnAction::NONE:
                default:
                    break;
            }
            Debug::printfFeature(DebugFeature::VEHICLE, "[GCS] Ignition %ld: result %u reason %u\n",
                                 (long)value, (unsigned)o.result, (unsigned)o.reason);
            break;
        }
        case VehicleCmdFunction::LIGHT:
            o = vcmdLightDecide(relaysOk);
            if (o.result == VehicleCmdResult::ACCEPTED) {
                relayController_.setFrontLight(value == 1);
            }
            Debug::printfFeature(DebugFeature::VEHICLE, "[GCS] Headlight %s: result %u\n",
                                 value == 1 ? "ON" : "OFF", (unsigned)o.result);
            break;
        case VehicleCmdFunction::LOCK:
            o = vcmdLockDecide(underMavlink, relaysOk);
            if (o.result == VehicleCmdResult::ACCEPTED && !relayController_.setWheelLock(value == 1)) {
                o = vcmdFailed();
            }
            Debug::printfFeature(DebugFeature::VEHICLE, "[GCS] Lock %s: result %u reason %u\n",
                                 value == 1 ? "ON" : "OFF", (unsigned)o.result, (unsigned)o.reason);
            break;
        case VehicleCmdFunction::WASHER: {
            // Ignition on = ACC or IGNITION with no crank armed / running (the RelayController
            // interlock refuses the same states; this only picks reason 5 for the ACK).
            const RelayController::IgnitionState ign = relayController_.getIgnitionState();
            const bool ignitionOk = (ign == RelayController::IgnitionState::ACC ||
                                     ign == RelayController::IgnitionState::IGNITION) &&
                                    !relayController_.isCrankPending();
            o = vcmdWasherDecide(value, underMavlink, relaysOk, ignitionOk);
            if (o.result == VehicleCmdResult::ACCEPTED) {
                if (value == 1) {
                    const char* reason = nullptr;
                    bool restarted = false;
                    if (relayController_.requestWasher(reason, restarted)) {
                        EventJournal::log(JSrc::RELAY, JLvl::I, "washer_on", "src=gcs ms=%u restart=%u",
                                          (unsigned)relayController_.getWasherPulseMs(), restarted ? 1u : 0u);
                    } else {
                        o = vcmdFailed();   // defensive: refused for a reason not checked above
                    }
                } else {
                    relayController_.stopWasher("gcs_stop");
                }
            }
            Debug::printfFeature(DebugFeature::VEHICLE, "[GCS] Washer %s: result %u reason %u\n",
                                 value == 1 ? "WASH" : "STOP", (unsigned)o.result, (unsigned)o.reason);
            break;
        }
        case VehicleCmdFunction::HANDBRAKE:   // no parking brake on this build (bit5 never set)
        case VehicleCmdFunction::QUERY:       // answered by the transport
        default:
            o = {VehicleCmdResult::UNSUPPORTED, VCMD_REASON_NONE};
            break;
    }
    return o;
}

void VehicleController::processGearCommand(const String& gearStr, WebPortal& webPortal) {
    TransmissionController::Gear targetGear;
    String gearName;

    if (gearStr == "R") {
        targetGear = TransmissionController::Gear::GEAR_REVERSE;
        gearName = "REVERSE";
    } else if (gearStr == "N") {
        targetGear = TransmissionController::Gear::GEAR_NEUTRAL;
        gearName = "NEUTRAL";
    } else if (gearStr == "L") {
        targetGear = TransmissionController::Gear::GEAR_LOW;
        gearName = "LOW";
    } else if (gearStr == "H") {
        targetGear = TransmissionController::Gear::GEAR_HIGH;
        gearName = "HIGH";
    } else {
        Debug::printfFeature(DebugFeature::VEHICLE, "[WEB] Invalid gear selection %s\n", gearStr);
        webPortal.sendResponse(false, "Invalid gear selection");
        return;
    }

    // Allowed with the engine off (gear calibration). An uninitialised transmission is
    // initialised first, so the shift starts from the real gear / servo position; during the
    // initialisation step into NEUTRAL setGear() queues the request like any active step.
    if (!transmission_.isInitialised()) {
        transmission_.initialise();
    }

    if (transmission_.setGear(targetGear)) {
        Debug::printfFeature(DebugFeature::VEHICLE, "[WEB] Moving %s\n", gearName);
        webPortal.sendResponse(true, "Moving to " + gearName + " gear");
    } else {
        Debug::printfFeature(DebugFeature::VEHICLE, "[WEB] Already at %s\n", gearName);
        webPortal.sendResponse(false, "Already at " + gearName + " gear");
    }
}

void VehicleController::processSteeringCommand(float value, WebPortal& webPortal) {
    if (steering_.isDiagLocked()) {
        webPortal.sendResponse(false, "Steering is held by the USB diagnostics console — send \"diag off\" first");
        return;
    }
    if (!steering_.isSensorOk()) {
        // Defence in depth: the web UI locks the slider while steer_mode != position.
        webPortal.sendResponse(false, "Steering rejected: no steering sensor — use Jog/Nudge");
        return;
    }
    if (!steering_.setSteeringPercent(value)) {
        webPortal.sendResponse(false, "Steering rejected (not calibrated or sensor fault)");
        return;
    }
    webPortal.sendResponse(true, "Steering set");
}

void VehicleController::processSteerAngleCommand(float deg, WebPortal& webPortal) {
    // Same gating as processSteeringCommand() (web control is checked by the caller).
    if (steering_.isDiagLocked()) {
        webPortal.sendResponse(false, "Steering is held by the USB diagnostics console — send \"diag off\" first");
        return;
    }
    if (!steering_.isSensorOk()) {
        // Defence in depth: the web UI locks the angle input while steer_mode != position.
        webPortal.sendResponse(false, "Steering rejected: no steering sensor — use Jog/Nudge");
        return;
    }
    if (!isfinite(deg)) {
        webPortal.sendResponse(false, "Invalid steering angle");
        return;
    }
    if (!steering_.setSteeringAngleDeg(deg)) {
        webPortal.sendResponse(false, "Steering rejected (not calibrated or sensor fault)");
        return;
    }
    webPortal.sendResponse(true, "Steering angle set: " + String(deg, 1) + "°");
}

bool VehicleController::shouldClipThrottle() const {
    if (transmission_.isGearChangeActive())
        return true;
    if (transmission_.getTargetGear() == TransmissionController::Gear::GEAR_NEUTRAL)
        return true;
    if (transmission_.getTargetGear() == TransmissionController::Gear::GEAR_UNKNOWN)
        return true;   // not initialised: expected gear unknown
    return false;
}

void VehicleController::processThrottleCommand(float value, WebPortal& webPortal) {
    if (isThrottleLockedForShift()) {
        webPortal.sendResponse(false, "Gear change active");
        return;
    }
    const bool clip = shouldClipThrottle();
    if (clip) {
        value = min(TRANS_UNKNOWN_GEAR_THROTTLE_MAX, value);
    }
    // Record the operator's standing demand; update() re-limits it every loop from here on.
    webThrottleDemandPct_ = value;
    throttle_.setThrottlePercent(commandThrottlePct(value, clip, currentBrakeTarget_ > 0.0f));
    webPortal.sendResponse(true, "Throttle set");
}

// ============================================================================
// MAX-SPEED LIMITER — SPEED_MAX ceiling, proportional taper and integral trim
// ============================================================================

float VehicleController::getSpeedLimitMs() const {
    // ONE source, no arbitration and no master switch: the autopilot's SPEED_MAX. Anything that
    // makes that value untrustworthy — never received, zero, out of range, stale, link down —
    // is reported as 0, which means NO LIMITING. That matches ArduPilot's own reading of a zero
    // SPEED_MAX and the value Mission Planner's speed-limit sign writes to clear a limit.
    if (!mavlink_.hasSpeedMaxParam()) {
        return 0.0f;
    }
    return mavlink_.getSpeedMaxMs();
}

void VehicleController::logSpeedLimitChange(float limitMs) {
    bool changed = isnan(lastSpeedLimitMs_) ||
                   fabsf(limitMs - lastSpeedLimitMs_) > SPEED_LIMIT_LOG_EPSILON_MS;
    if (!changed) {
        return;
    }
    uint32_t now = millis();
    // Hold-off. While suppressed the remembered state is deliberately NOT updated, so whatever
    // the value settles on is logged on the next opportunity instead of being swallowed.
    if (lastSpeedLimitLogMs_ != 0 && (now - lastSpeedLimitLogMs_) < SPEED_LIMIT_LOG_MIN_MS) {
        return;
    }
    lastSpeedLimitLogMs_ = now;
    lastSpeedLimitMs_ = limitMs;
    if (limitMs <= 0.0f) {
        Debug::printlnFeature(DebugFeature::VEHICLE,
            "[SPEED] Speed limit: none (no usable SPEED_MAX) — not limiting");
    } else {
        Debug::printfFeature(DebugFeature::VEHICLE,
            "[SPEED] Speed limit: %.2f m/s (%.1f km/h) from SPEED_MAX\n",
            limitMs, limitMs * MS_TO_KMH);
    }
}

void VehicleController::clearSpeedLimitSaturation(uint32_t now) {
    satSinceMs_ = 0;
    if (satActive_) {
        satActive_ = false;
        satClearedMs_ = now ? now : 1;   // starts the display hold; 0 is the "never" sentinel
    }
}

float VehicleController::applySpeedLimit(float throttlePct) {
    float limitMs = getSpeedLimitMs();
    logSpeedLimitChange(limitMs);
    uint32_t now = millis();

    if (limitMs <= 0.0f) {
        // No usable SPEED_MAX => no limiting at all. Reset the law (ceiling 100 %, trim 0) so the
        // next limit that arrives never resumes from a stale ceiling or a stale trim.
        limiter_.reset();
        limiterLastMs_ = 0;
        clearSpeedLimitSaturation(now);
        return throttlePct;
    }

    // Fail OPEN on sensor loss. The limiter only ever acts NEAR AND ABOVE the maximum speed, and a
    // lost sensor reads 0 m/s — clamping throttle on a reading we do not trust, mid-manoeuvre,
    // is the more dangerous failure. Over-speed protection assumes a working sensor.
    if (!speedSensor_.isValid()) {
        if (lastSpeedLimitWarnMs_ == 0 || (now - lastSpeedLimitWarnMs_) >= SPEED_LIMIT_WARN_MS) {
            lastSpeedLimitWarnMs_ = now;
            Debug::printlnFeature(DebugFeature::VEHICLE,
                "[SPEED] WARNING: speed limit active but speed reading is invalid — not clamping (fail open)");
        }
        limiter_.reset();
        limiterLastMs_ = 0;
        clearSpeedLimitSaturation(now);
        return throttlePct;
    }
    lastSpeedLimitWarnMs_ = 0;

    // Taper + integral trim + ceiling slew (include/SpeedLimiterLaw.h). dt is capped at 1 s and
    // ignored on the first evaluation, which adopts the taper directly with a zero trim, so a
    // stalled or just-restarted loop cannot integrate an unknown interval into a step change.
    SpeedLimiterParams params;
    params.taperFraction = SPEED_LIMIT_TAPER_FRACTION;
    params.taperMinMs = SPEED_LIMIT_TAPER_MIN_MS;
    params.taperMaxMs = SPEED_LIMIT_TAPER_MAX_MS;
    params.floorPct = limiterFloorPct_;
    params.kiPctSPerMs = SPEED_LIMIT_TRIM_KI_PCT_S_PER_MS;
    params.risePctS = SPEED_LIMIT_TRIM_RISE_PCT_S;
    params.slewPctS = limiterSlewPctS_;   // also caps the trim's fall (step ≤ slew), intended
    params.bindMarginPct = SPEED_LIMIT_BIND_MARGIN_PCT;

    float dt = 0.0f;
    if (limiterLastMs_ != 0) {
        dt = (now - limiterLastMs_) / 1000.0f;
        if (dt > 1.0f) dt = 1.0f;
    }
    limiterLastMs_ = now ? now : 1;   // 0 is the "first call" sentinel

    const float speedMs = speedSensor_.getSpeedMs();
    const float out = speedLimiterStep(limiter_, params, throttlePct, speedMs, limitMs, dt);

    // Saturation (design D6): the ceiling has run out of authority — at the floor — while the
    // vehicle stays clearly above the limit. Entry needs SPEED_LIMIT_SAT_HOLD_MS of the raw
    // condition; it clears on the first evaluation where any part fails (no release debounce).
    // Shown in the web console only: deliberately no Debug line and no MAVLink message.
    const bool raw = (limiter_.ceilPct <= limiterFloorPct_ + 0.5f) &&
                     (speedMs > limitMs + SPEED_LIMIT_SAT_MARGIN_MS);
    if (raw) {
        if (satSinceMs_ == 0) {
            satSinceMs_ = now ? now : 1;
        } else if (!satActive_ && (now - satSinceMs_) >= SPEED_LIMIT_SAT_HOLD_MS) {
            satActive_ = true;
        }
    } else {
        clearSpeedLimitSaturation(now);
    }

    return out;
}

// ============================================================================
// SPEED GOVERNOR — the throttle input is a speed setpoint (change add-speed-governor)
// ============================================================================

float VehicleController::commandThrottlePct(float demandPct, bool bypass, bool brakeCommanded) {
    govEvaluated_ = true;

    // Switch OFF and no hand-over pending: exactly today's path, nothing else evaluated.
    if (govPassThrough(govEnabled_, govMode_, govBlendActive_)) {
        govNoSpeedSinceMs_ = 0;
        govNoSpeedWarn_ = false;
        return applySpeedLimit(demandPct);
    }

    const uint32_t now = millis();
    const float limitMs = getSpeedLimitMs();
    const bool speedValid = speedSensor_.isValid();
    const GovMode mode = govModeSelect(govEnabled_, limitMs, bypass, speedValid);
    if (mode != govMode_) {
        govSetMode(mode, now, /*allowBlend=*/mode != GovMode::BYPASS);
    }

    // GCS no-speed flag (design D11): should govern but cannot, stick above the dead-band for
    // GOV_NOSPEED_WARN_DELAY_MS continuously (keeps the first launch after boot quiet).
    if (mode == GovMode::NOSPEED && demandPct > GOV_STICK_DEADBAND_PCT) {
        if (govNoSpeedSinceMs_ == 0) {
            govNoSpeedSinceMs_ = now ? now : 1;
        } else if ((now - govNoSpeedSinceMs_) >= GOV_NOSPEED_WARN_DELAY_MS) {
            govNoSpeedWarn_ = true;
        }
    } else {
        govNoSpeedSinceMs_ = 0;
        govNoSpeedWarn_ = false;
    }

    if (mode == GovMode::ACTIVE) {
        const float speedMs = speedSensor_.getSpeedMs();
        float dt = 0.0f;
        if (!gov_.primed || govLastMs_ == 0 || (now - govLastMs_) > GOV_MAX_GAP_MS) {
            // Bumpless entry (D8): from the throttle last commanded, setpoint at the measured
            // speed, integrator capped at the start throttle limit.
            govPrime(gov_, throttle_.getLastCommandedPct(), speedMs, govLaunchPct_);
        } else {
            dt = (now - govLastMs_) / 1000.0f;
        }
        govLastMs_ = now ? now : 1;

        SpeedGovernorParams p;
        p.kpPctPerMs = govKp_;
        p.kiPctSPerMs = govKi_;
        p.accelMs2 = govAccMs2_;
        p.decelMs2 = govDecMs2_;
        p.startCapPct = govLaunchPct_;
        p.stickDeadbandPct = GOV_STICK_DEADBAND_PCT;
        p.minSetpointMs = GOV_MIN_SETPOINT_MS;
        p.standstillMs = GOV_STANDSTILL_MS;
        p.outSlewPctS = limiterSlewPctS_;   // thr_slew, A5
        const float out = govStep(gov_, p, demandPct, brakeCommanded, speedMs, limitMs, dt);

        // The ceiling limiter stands down (D7): reset every evaluation so it re-primes when it
        // is needed again; its saturation indicator is cleared outright.
        logSpeedLimitChange(limitMs);
        limiter_.reset();
        limiterLastMs_ = 0;
        satSinceMs_ = 0;
        satActive_ = false;
        satClearedMs_ = 0;
        lastSpeedLimitWarnMs_ = 0;

        // At-idle badge (D6) only while a speed is commanded: with the stick released or a brake
        // commanded the operator is already stopping, and every coast-down would raise it.
        const bool stopping = brakeCommanded || !(demandPct > GOV_STICK_DEADBAND_PCT);
        govUpdateSat(!stopping && govSatRaw(out, speedMs, gov_.spMs, SPEED_LIMIT_SAT_MARGIN_MS), now);
        return out;
    }

    // OFF / NOLIMIT / BYPASS / NOSPEED: today's path, unchanged.
    const float today = applySpeedLimit(demandPct);
    if (!govBlendActive_) {
        return today;
    }

    // Hand-over blend out of ACTIVE (D8): from the governor's last output toward today's value
    // at thr_slew, either direction. A stick in the dead-band ends it at once (today's value is
    // the stop value); a brake closes the throttle to idle at once and the blend continues from
    // there, so releasing the brake does not step the throttle back up.
    if (!(demandPct > GOV_STICK_DEADBAND_PCT)) {
        govBlendActive_ = false;
        return today;
    }
    float dt = (now - govBlendLastMs_) / 1000.0f;
    govBlendLastMs_ = now;
    if (brakeCommanded) {
        govBlendPct_ = 0.0f;
        return 0.0f;
    }
    govBlendPct_ = govBlendStep(govBlendPct_, today, limiterSlewPctS_, dt);
    if (govBlendDone(govBlendPct_, today)) {
        govBlendActive_ = false;
        Debug::printlnFeature(DebugFeature::VEHICLE, "[GOV] hand-over blend done — direct throttle");
        return today;
    }
    return govBlendPct_;
}

void VehicleController::govSetMode(GovMode mode, uint32_t now, bool allowBlend) {
    if (mode == govMode_) return;
    Debug::printfFeature(DebugFeature::VEHICLE, "[GOV] mode %s -> %s\n",
                         govModeToken(govMode_), govModeToken(mode));
    if (!allowBlend) {
        // Into BYPASS (N / shift clip) or no evaluation at all (shift lock, calibration,
        // fail-safe): no blend, also not one still pending — those closures apply at once.
        govBlendActive_ = false;
    } else if (govMode_ == GovMode::ACTIVE) {
        // Leaving ACTIVE into OFF / NOLIMIT / NOSPEED: blend from the governor's last output.
        govBlendActive_ = true;
        govBlendPct_ = gov_.outPct;
        govBlendLastMs_ = now;
    }
    if (mode == GovMode::ACTIVE) {
        govBlendActive_ = false;   // the governor primes from the throttle the blend left
    }
    if (mode != GovMode::ACTIVE) {
        govUpdateSat(false, now);
    }
    gov_.reset();       // every entry into ACTIVE primes; every other mode holds nothing
    govLastMs_ = 0;
    govMode_ = mode;
}

void VehicleController::govNotEvaluated() {
    // Nobody asked for a throttle this loop: the throttle belongs to fail-safe, the gear-change
    // boost PID / idle hold, a calibration session or a MAVLink frame gap. Report it (BYPASS
    // when a limit exists, as D3 classes the shift lock and calibration) and drop any blend.
    const uint32_t now = millis();
    govBlendActive_ = false;
    govNoSpeedSinceMs_ = 0;
    govNoSpeedWarn_ = false;
    GovMode mode;
    if (!govEnabled_) {
        mode = GovMode::OFF;
    } else if (!(getSpeedLimitMs() > 0.0f)) {
        mode = GovMode::NOLIMIT;
    } else {
        mode = GovMode::BYPASS;
    }
    govSetMode(mode, now, /*allowBlend=*/false);
}

void VehicleController::govUpdateSat(bool raw, uint32_t now) {
    // Same shape and constants as the limiter's indicator (D6): entry after
    // SPEED_LIMIT_SAT_HOLD_MS of the raw condition, cleared on the first evaluation without it,
    // shown for SPEED_LIMIT_SAT_UI_HOLD_MS after that. Web only — no log line, no MAVLink.
    if (raw) {
        if (govSatSinceMs_ == 0) {
            govSatSinceMs_ = now ? now : 1;
        } else if (!govSatActive_ && (now - govSatSinceMs_) >= SPEED_LIMIT_SAT_HOLD_MS) {
            govSatActive_ = true;
        }
    } else {
        govSatSinceMs_ = 0;
        if (govSatActive_) {
            govSatActive_ = false;
            govSatClearedMs_ = now ? now : 1;
        }
    }
}

bool VehicleController::govPersistFloat(const char* key, float value) {
    // Persist first: RAM only changes once NVS holds the new value. One key in the shared
    // "speed" namespace — never clear() it.
    Preferences prefs;
    bool ok = false;
    if (prefs.begin("speed", false)) {
        ok = prefs.putFloat(key, value) == sizeof(float);
        prefs.end();
    }
    return ok;
}

void VehicleController::processSetGovEnabledCommand(bool on, WebPortal& webPortal) {
    Preferences prefs;
    bool ok = false;
    if (prefs.begin("speed", false)) {
        ok = prefs.putBool(GOV_ENABLED_NVS_KEY, on) == sizeof(uint8_t);
        prefs.end();
    }
    if (!ok) {
        webPortal.sendResponse(false, "Failed to save the governor setting");
        return;
    }
    govEnabled_ = on;   // the next evaluation selects the mode (and blends out of ACTIVE)
    webPortal.sendResponse(true, on ? "Speed governor ON" : "Speed governor OFF");
    Debug::printfFeature(DebugFeature::VEHICLE, "[GOV] Speed governor %s\n", on ? "ON" : "OFF");
}

// One shape for the five tuning values: validate → persist → apply, reply with the stored value.
#define GOV_SETTER(fn, validFn, key, member, label, rangeText, decimals)                         \
void VehicleController::fn(float value, WebPortal& webPortal) {                                    \
    if (!validFn(value)) {                                                                         \
        webPortal.sendResponse(false, String("Governor ") + label + " out of range (" +            \
                               rangeText + ")");                                                   \
        return;                                                                                    \
    }                                                                                              \
    if (!govPersistFloat(key, value)) {                                                            \
        webPortal.sendResponse(false, "Failed to save the governor setting");                      \
        return;                                                                                    \
    }                                                                                              \
    member = value;                                                                                \
    webPortal.sendResponse(true, String("Governor ") + label + " set to " +                        \
                           String(value, decimals));                                               \
    Debug::printfFeature(DebugFeature::VEHICLE, "[GOV] %s set to %.2f\n", label, value);         \
}

// Range texts mirror GOV_*_MIN / _MAX (Constants.h, static_asserted against the law above).
GOV_SETTER(processSetGovKpCommand, govKpValid, GOV_KP_NVS_KEY, govKp_, "Kp", "0.2-10", 2)
GOV_SETTER(processSetGovKiCommand, govKiValid, GOV_KI_NVS_KEY, govKi_, "Ki", "0-5", 2)
GOV_SETTER(processSetGovAccCommand, govAccValid, GOV_ACC_NVS_KEY, govAccMs2_, "acceleration",
           "0.3-3.0 m/s²", 1)
GOV_SETTER(processSetGovDecCommand, govDecValid, GOV_DEC_NVS_KEY, govDecMs2_, "deceleration",
           "0.5-5.0 m/s²", 1)
GOV_SETTER(processSetGovLaunchCommand, govLaunchValid, GOV_LAUNCH_NVS_KEY, govLaunchPct_,
           "start throttle limit", "1-40 %", 1)
#undef GOV_SETTER

void VehicleController::processSpeedCalPprCommand(float value, WebPortal& webPortal) {
    int32_t ppr = (int32_t)lroundf(value);
    if (!speedSensor_.setPulsesPerRev(ppr)) {
        webPortal.sendResponse(false, "Pulses/rev out of range (" + String(SPEED_PPR_MIN) + "-" +
                                      String(SPEED_PPR_MAX) + ")");
        return;
    }
    webPortal.sendResponse(true, "Pulses/rev set to " + String(ppr));
}

void VehicleController::processSpeedCalCircCommand(float value, WebPortal& webPortal) {
    if (!speedSensor_.setWheelCircumferenceMm(value)) {
        webPortal.sendResponse(false, "Wheel circumference out of range (" +
                                      String((int)SPEED_CIRC_MIN_MM) + "-" +
                                      String((int)SPEED_CIRC_MAX_MM) + " mm)");
        return;
    }
    webPortal.sendResponse(true, "Wheel circumference set to " + String(value, 0) + " mm");
}

// ============================================================================
// STEERING SPEED SCALING — ArduPilot's formula, on the side that owns the speed
// ============================================================================

float VehicleController::getSteerScaleBaseMs() const {
    // Fixed, one-directional priority — deliberately not an arbitration. The LOCAL value wins so
    // a vehicle can be commissioned and driven with the scaling working before anyone has
    // touched the autopilot; MOT_SPD_SCA_BASE follows because it is the number this feature was
    // tuned with and it is visible from the ground station. Neither → 0, which means no scaling.
    // There is no compile-time default: a base nobody chose would silently restrict the steering
    // of an unconfigured vehicle, which is the opposite of what this change is for.
    if (steerScaBaseMs_ > 0.0f) {
        return steerScaBaseMs_;
    }
    if (mavlink_.hasSpdScaBaseParam()) {
        return mavlink_.getSpdScaBaseMs();   // already m/s — the firmware's internal unit
    }
    return 0.0f;
}

VehicleController::SteerScaleSource VehicleController::getSteerScaleSource() const {
    if (steerScaBaseMs_ > 0.0f) {
        return SteerScaleSource::LOCAL;
    }
    if (mavlink_.hasSpdScaBaseParam()) {
        return SteerScaleSource::AUTOPILOT;
    }
    return SteerScaleSource::NONE;
}

float VehicleController::getSteerTestSpeedMs() const {
    return (steerTestSpeedSetMs_ != 0) ? steerTestSpeedMs_ : 0.0f;
}

void VehicleController::logSteerScaleChange(float scale, float speedMs, bool speedIsTest,
                                            float baseMs, SteerScaleSource source) {
    // "Changed between scaling and not scaling" is a change even when the numbers are within
    // epsilon of each other, because crossing that boundary is the event the operator cares
    // about — it is what turns the assist on and off.
    bool wasScaling = !isnan(lastSteerScaleLogged_) && lastSteerScaleLogged_ < 1.0f;
    bool isScaling = scale < 1.0f;
    bool changed = isnan(lastSteerScaleLogged_) ||
                   fabsf(scale - lastSteerScaleLogged_) > STEER_SCALE_LOG_EPSILON ||
                   wasScaling != isScaling;
    if (!changed) {
        return;
    }
    uint32_t now = millis();
    // Hold-off. While suppressed the remembered state is deliberately NOT updated, so whatever
    // the scale settles on is logged on the next opportunity instead of being swallowed.
    if (lastSteerScaleLogMs_ != 0 && (now - lastSteerScaleLogMs_) < STEER_SCALE_LOG_MIN_MS) {
        return;
    }
    lastSteerScaleLogMs_ = now;
    lastSteerScaleLogged_ = scale;

    const char* srcName = (source == SteerScaleSource::LOCAL)     ? "local" :
                          (source == SteerScaleSource::AUTOPILOT) ? "MOT_SPD_SCA_BASE" : "none";
    Debug::printfFeature(DebugFeature::VEHICLE,
        "[STEER] Speed scale: %.2f (speed %.2f m/s%s, base %.2f m/s from %s)\n",
        scale, speedMs, speedIsTest ? " TEST" : "", baseMs, srcName);
}

float VehicleController::applySteeringScale(float steeringPct) {
    const float baseMs = getSteerScaleBaseMs();
    const SteerScaleSource source = getSteerScaleSource();
    const bool testLive = (steerTestSpeedSetMs_ != 0);
    const float measuredMs = speedSensor_.getSpeedMs();
    const float speedMs = testLive ? steerTestSpeedMs_ : measuredMs;

    // ---- The fault gates. EVERY one of them resolves to scale = 1, and to a command that
    // passes through untouched. Speed scaling is a comfort and assist feature: a vehicle that
    // loses it steers the way it did before the feature existed, while a vehicle that KEEPS a
    // restriction after a fault is a vehicle whose driver cannot turn. There is deliberately no
    // hold, no last-known-good speed, no conservative substitute and no minimum-scale floor —
    // this is the operator's explicit choice (2026-09-24) and must not be "improved" later.
    uint32_t now = millis();
    bool warn = false;
    const char* warnText = nullptr;
    float targetScale = 1.0f;

    if (baseMs <= 0.0f) {
        // Nothing to scale by. Matches ArduPilot's own is_positive(MOT_SPD_SCA_BASE) reading.
        warn = true;
        warnText = "[STEER] WARNING: no speed-scaling base (local steer_sca_base and the "
                   "autopilot's MOT_SPD_SCA_BASE are both unavailable) — not scaling";
    } else if (!speedSensor_.isValid()) {
        // The speed is UNKNOWN — never pulsed since boot, latched suspicious, or the sensor is
        // not initialised. A guess is exactly how ArduPilot got into trouble here. The gate
        // applies even with a test override live, so the bench cannot scale on an unhealthy
        // sensor, and even at speed: a fault must never leave the driver with restricted steering.
        warn = true;
        warnText = "[STEER] WARNING: speed reading invalid — not scaling (full steering authority)";
    } else if (mavlink_.hasAutopilotMode() &&
               mavlink_.getAutopilotCustomMode() != ROVER_CUSTOM_MODE_MANUAL) {
        // In every other mode the autopilot computes steering from speed itself; a second,
        // invisible reduction on top of it would be double limiting. An UNKNOWN or stale mode
        // falls through this branch and IS scaled — the single place where an unavailable input
        // does not disable the scaling, because MANUAL is the mode this vehicle is driven in.
        targetScale = 1.0f;
    } else {
        // ArduPilot's formula, unchanged: scale = min(1, base / v). v <= base gives 1 by the
        // formula itself, so a parked vehicle and a reading decayed to zero need no special case.
        targetScale = (speedMs > baseMs) ? (baseMs / speedMs) : 1.0f;
    }

    if (warn) {
        if (lastSteerScaleWarnMs_ == 0 || (now - lastSteerScaleWarnMs_) >= STEER_SCALE_WARN_MS) {
            lastSteerScaleWarnMs_ = now;
            Debug::printlnFeature(DebugFeature::VEHICLE, warnText);
        }
    } else {
        lastSteerScaleWarnMs_ = 0;
    }

    // ---- Slew-limit the SCALE (not the command — the driver's own steering movements must
    // pass through at full rate). dt is capped at 1 s and the first evaluation adopts the target
    // directly, so a stalled or just-restarted loop cannot integrate an unknown interval into a
    // step change. Same shape as applySpeedLimit()'s ceiling slew, for the same reason.
    if (steerScaleLastMs_ == 0) {
        steerScaleApplied_ = targetScale;
    } else {
        float dt = (now - steerScaleLastMs_) / 1000.0f;
        if (dt > 1.0f) dt = 1.0f;
        float maxStep = STEER_SCALE_SLEW_PER_S * dt;
        float delta = constrain(targetScale - steerScaleApplied_, -maxStep, maxStep);
        steerScaleApplied_ += delta;
    }
    steerScaleLastMs_ = now;
    steerScaleApplied_ = constrain(steerScaleApplied_, 0.0f, 1.0f);

    logSteerScaleChange(steerScaleApplied_, speedMs, testLive, baseMs, source);

    // steeringPct is already signed about a centre of ZERO, so multiplying scales the DEVIATION
    // FROM CENTRE and leaves a centred command centred: a driver going straight feels nothing.
    return steeringPct * steerScaleApplied_;
}

void VehicleController::processSetSpeedLimitFloorCommand(float value, WebPortal& webPortal) {
    if (isnan(value) || value < SPEED_LIMIT_FLOOR_MIN_PCT || value > SPEED_LIMIT_FLOOR_MAX_PCT) {
        webPortal.sendResponse(false, "Speed-limiter floor out of range (" +
                                      String(SPEED_LIMIT_FLOOR_MIN_PCT, 0) + "-" +
                                      String(SPEED_LIMIT_FLOOR_MAX_PCT, 0) + " %)");
        return;
    }

    // Persist first: if the write fails, the RAM value is left as it was, so what runs is always
    // what the next boot will load. The "speed" namespace is shared with the speed-sensor
    // calibration and odometer — write the one key, never clear() it.
    Preferences prefs;
    bool ok = false;
    if (prefs.begin("speed", false)) {
        ok = prefs.putFloat(SPEED_LIMIT_FLOOR_NVS_KEY, value) == sizeof(float);
        prefs.end();
    }
    if (!ok) {
        webPortal.sendResponse(false, "Failed to save the speed-limiter floor");
        return;
    }

    limiterFloorPct_ = value;   // the law re-clamps trim and ceiling on its next evaluation
    webPortal.sendResponse(true, "Speed-limiter floor set to " + String(value, 1) + " %");
    Debug::printfFeature(DebugFeature::VEHICLE, "[SPEED] Limiter floor set to %.1f %%\n", value);
}

void VehicleController::processSetSpeedLimitSlewCommand(float value, WebPortal& webPortal) {
    if (isnan(value) || value < SPEED_LIMIT_SLEW_MIN_PCT_S || value > SPEED_LIMIT_SLEW_MAX_PCT_S) {
        webPortal.sendResponse(false, "Speed-limiter throttle rate out of range (" +
                                      String(SPEED_LIMIT_SLEW_MIN_PCT_S, 0) + "-" +
                                      String(SPEED_LIMIT_SLEW_MAX_PCT_S, 0) + " %/s)");
        return;
    }

    // Persist first, exactly like the floor: RAM only changes once NVS holds the new value.
    // One key in the shared "speed" namespace — never clear() it.
    Preferences prefs;
    bool ok = false;
    if (prefs.begin("speed", false)) {
        ok = prefs.putFloat(SPEED_LIMIT_SLEW_NVS_KEY, value) == sizeof(float);
        prefs.end();
    }
    if (!ok) {
        webPortal.sendResponse(false, "Failed to save the speed-limiter throttle rate");
        return;
    }

    limiterSlewPctS_ = value;   // used from the law's next evaluation
    webPortal.sendResponse(true, "Speed-limiter throttle rate set to " + String(value, 1) + " %/s");
    Debug::printfFeature(DebugFeature::VEHICLE, "[SPEED] Limiter slew set to %.1f %%/s\n", value);
}

void VehicleController::processSetThrottleOpenSlewCommand(float value, WebPortal& webPortal) {
    if (!isnan(value)) value = roundf(value);   // whole %/s
    if (!ThrottleController::isValidOpenSlew(value)) {
        webPortal.sendResponse(false, "Throttle open rate out of range (0 or " +
                                      String(THROTTLE_OPEN_SLEW_MIN_PCT_S, 0) + "-" +
                                      String(THROTTLE_OPEN_SLEW_MAX_PCT_S, 0) + " %/s)");
        return;
    }
    // ThrottleController persists first (NVS "throttle"/open_slew), then applies.
    if (!throttle_.setOpenSlewPctS(value)) {
        webPortal.sendResponse(false, "Failed to save the throttle open rate");
        return;
    }
    if (value == 0.0f) {
        webPortal.sendResponse(true, "Throttle open rate off");
    } else {
        webPortal.sendResponse(true, "Throttle open rate set to " + String(value, 0) + " %/s");
    }
}

bool VehicleController::setBrakeTravelMs(uint16_t ms) {
    if (!brakeTravelMsValid(ms)) return false;
    // Persist first: RAM only changes once NVS holds the new value. Own namespace, one key.
    Preferences prefs;
    bool ok = false;
    if (prefs.begin(BRAKE_NVS_NAMESPACE, false)) {
        ok = prefs.putUShort(BRAKE_TRAVEL_NVS_KEY, ms) == sizeof(uint16_t);
        prefs.end();
    }
    if (!ok) return false;
    brakeTravelMs_ = ms;   // the estimate's rate changes from the next updateBrakeControl(); no rescale
    Debug::printfFeature(DebugFeature::BRAKE, "[BRAKE] Travel time set to %u ms\n", (unsigned)ms);
    return true;
}

bool VehicleController::setBrakeHoldPwm(uint8_t pwm) {
    if (!brakeHoldPwmValid(pwm)) return false;
    Preferences prefs;
    bool ok = false;
    if (prefs.begin(BRAKE_NVS_NAMESPACE, false)) {
        ok = prefs.putUChar(BRAKE_HOLD_NVS_KEY, pwm) == sizeof(uint8_t);
        prefs.end();
    }
    if (!ok) return false;
    brakeHoldPwm_ = pwm;   // read every hold cycle
    Debug::printfFeature(DebugFeature::BRAKE, "[BRAKE] Hold drive set to %u\n", (unsigned)pwm);
    return true;
}

void VehicleController::processSetBrakeTravelMsCommand(float value, WebPortal& webPortal) {
    if (!isnan(value)) value = roundf(value);   // whole ms
    if (isnan(value) || !brakeTravelMsValid((int32_t)value)) {
        webPortal.sendResponse(false, "Brake travel time out of range (" +
                                      String(BRAKE_TRAVEL_MS_MIN) + "-" +
                                      String(BRAKE_TRAVEL_MS_MAX) + " ms)");
        return;
    }
    const uint16_t ms = (uint16_t)value;
    if (!setBrakeTravelMs(ms)) {
        webPortal.sendResponse(false, "Failed to save the brake setting");
        return;
    }
    webPortal.sendResponse(true, "Brake travel time set to " + String(ms) + " ms");
}

void VehicleController::processSetBrakeHoldPwmCommand(float value, WebPortal& webPortal) {
    if (!isnan(value)) value = roundf(value);   // whole PWM step
    if (isnan(value) || !brakeHoldPwmValid((int32_t)value)) {
        webPortal.sendResponse(false, "Brake hold out of range (" +
                                      String(BRAKE_HOLD_PWM_MIN) + "-" +
                                      String(BRAKE_HOLD_PWM_MAX) + ")");
        return;
    }
    const uint8_t pwm = (uint8_t)value;
    if (!setBrakeHoldPwm(pwm)) {
        webPortal.sendResponse(false, "Failed to save the brake setting");
        return;
    }
    if (pwm == 0) {
        webPortal.sendResponse(true, "Brake hold off");
    } else {
        webPortal.sendResponse(true, "Brake hold set to " + String(pwm));
    }
}

bool VehicleController::setCrankDwellMs(uint16_t ms) {
    if (!crankDwellMsValid(ms)) return false;
    // Persist first: RAM only changes once NVS holds the new value. Own namespace, one key.
    Preferences prefs;
    bool ok = false;
    if (prefs.begin(CRANK_NVS_NAMESPACE, false)) {
        ok = prefs.putUShort(CRANK_DWELL_NVS_KEY, ms) == sizeof(uint16_t);
        prefs.end();
    }
    if (!ok) return false;
    crankDwellMs_ = ms;
    relayController_.setPrecrankDwellMs(ms);   // an armed crank uses it from the next update()
    Debug::printfFeature(DebugFeature::VEHICLE, "[VEHICLE] Pre-crank delay set to %u ms\n", (unsigned)ms);
    return true;
}

void VehicleController::processSetCrankDwellCommand(float value, WebPortal& webPortal) {
    if (!isnan(value)) value = roundf(value);   // whole ms
    if (isnan(value) || value < (float)CRANK_DWELL_MS_MIN || value > (float)CRANK_DWELL_MS_MAX) {
        webPortal.sendResponse(false, "Pre-crank delay out of range (" +
                                      String(CRANK_DWELL_MS_MIN) + "-" +
                                      String(CRANK_DWELL_MS_MAX) + " ms)");
        return;
    }
    const uint16_t ms = (uint16_t)value;
    if (!setCrankDwellMs(ms)) {
        webPortal.sendResponse(false, "Failed to save the pre-crank delay");
        return;
    }
    webPortal.sendResponse(true, "Pre-crank delay set to " + String(ms) + " ms");
}

bool VehicleController::setCrankMaxMs(uint16_t ms) {
    if (!crankMaxMsValid(ms)) return false;
    // Persist first: RAM only changes once NVS holds the new value.
    Preferences prefs;
    bool ok = false;
    if (prefs.begin(CRANK_NVS_NAMESPACE, false)) {
        ok = prefs.putUShort(CRANK_MAX_NVS_KEY, ms) == sizeof(uint16_t);
        prefs.end();
    }
    if (!ok) return false;
    crankMaxMs_ = ms;
    relayController_.setCrankMaxMs(ms);   // latched on entering CRANKING → the next attempt
    Debug::printfFeature(DebugFeature::VEHICLE,
                         "[VEHICLE] Starter time limit set to %u ms (from the next attempt)\n", (unsigned)ms);
    return true;
}

void VehicleController::processSetCrankMaxCommand(float value, WebPortal& webPortal) {
    if (!isnan(value)) value = roundf(value);   // whole ms
    if (isnan(value) || value < (float)CRANK_MAX_MS_MIN || value > (float)CRANK_MAX_MS_MAX) {
        webPortal.sendResponse(false, "Starter time limit out of range (" +
                                      String(CRANK_MAX_MS_MIN) + "-" +
                                      String(CRANK_MAX_MS_MAX) + " ms)");
        return;
    }
    const uint16_t ms = (uint16_t)value;
    if (!setCrankMaxMs(ms)) {
        webPortal.sendResponse(false, "Failed to save the starter time limit");
        return;
    }
    webPortal.sendResponse(true, "Starter time limit set to " + String(ms) + " ms");
}

bool VehicleController::setWasherFitted(bool fitted) {
    // Persist first: RAM only changes once NVS holds the new value.
    Preferences prefs;
    bool ok = false;
    if (prefs.begin(WASHER_NVS_NAMESPACE, false)) {
        ok = prefs.putBool(WASHER_FITTED_NVS_KEY, fitted) == sizeof(uint8_t);
        prefs.end();
    }
    if (!ok) return false;
    relayController_.setWasherFitted(fitted);   // off ends a running pulse (washer_abort why=not_fitted)
    Debug::printfFeature(DebugFeature::VEHICLE, "[VEHICLE] Headlight washer fitted: %s (caps 0x%02X)\n",
                         fitted ? "ON" : "OFF", (unsigned)getVehicleCapsMask());
    return true;
}

bool VehicleController::setWasherPulseMs(uint16_t ms) {
    if (!washerPulseMsValid(ms)) return false;
    // Persist first: RAM only changes once NVS holds the new value.
    Preferences prefs;
    bool ok = false;
    if (prefs.begin(WASHER_NVS_NAMESPACE, false)) {
        ok = prefs.putUShort(WASHER_PULSE_NVS_KEY, ms) == sizeof(uint16_t);
        prefs.end();
    }
    if (!ok) return false;
    relayController_.setWasherPulseMs(ms);   // latched at the start of a pulse → the next wash
    Debug::printfFeature(DebugFeature::VEHICLE,
                         "[VEHICLE] Washer pulse set to %u ms (from the next wash)\n", (unsigned)ms);
    return true;
}

void VehicleController::processWashCommand(WebPortal& webPortal) {
    const char* reason = nullptr;
    bool restarted = false;
    if (!relayController_.requestWasher(reason, restarted)) {
        webPortal.sendResponse(false, String("Headlight washer refused - ") + (reason ? reason : "rejected"));
        return;
    }
    const uint16_t ms = relayController_.getWasherPulseMs();
    EventJournal::log(JSrc::RELAY, JLvl::I, "washer_on", "src=web ms=%u restart=%u",
                      (unsigned)ms, restarted ? 1u : 0u);
    webPortal.sendResponse(true, String("Headlight washer ") + (restarted ? "restarted" : "ON") +
                                 " for " + String(ms / 1000.0f, 1) + " s");
}

void VehicleController::processSetWasherFittedCommand(bool fitted, WebPortal& webPortal) {
    if (!setWasherFitted(fitted)) {
        webPortal.sendResponse(false, "Failed to save the washer fitted setting");
        return;
    }
    webPortal.sendResponse(true, String("Headlight washer fitted: ") + (fitted ? "ON" : "OFF"));
}

void VehicleController::processSetWasherPulseCommand(float value, WebPortal& webPortal) {
    if (!isnan(value)) value = roundf(value);   // whole ms
    if (isnan(value) || value < (float)WASHER_PULSE_MS_MIN || value > (float)WASHER_PULSE_MS_MAX) {
        webPortal.sendResponse(false, "Washer pulse out of range (" +
                                      String(WASHER_PULSE_MS_MIN) + "-" +
                                      String(WASHER_PULSE_MS_MAX) + " ms)");
        return;
    }
    const uint16_t ms = (uint16_t)value;
    if (!setWasherPulseMs(ms)) {
        webPortal.sendResponse(false, "Failed to save the washer pulse");
        return;
    }
    webPortal.sendResponse(true, "Washer pulse set to " + String(ms) + " ms");
}

void VehicleController::processSetSteerScaBaseCommand(float value, WebPortal& webPortal) {
    if (isnan(value) || value < 0.0f || value > STEER_SCALE_BASE_MAX_MS) {
        webPortal.sendResponse(false, "Steering scale base out of range (0-" +
                                      String(STEER_SCALE_BASE_MAX_MS, 1) + " m/s)");
        return;
    }

    steerScaBaseMs_ = value;

    // Persisted into the EXISTING "steering" namespace, beside the steering calibration. Zero is
    // a legitimate stored value and means "not set": fall back to the autopilot's
    // MOT_SPD_SCA_BASE, or to no scaling at all.
    Preferences prefs;
    if (prefs.begin("steering", false)) {
        prefs.putFloat(STEER_SCALE_BASE_NVS_KEY, value);
        prefs.end();
    }

    if (value > 0.0f) {
        webPortal.sendResponse(true, "Steering scale base set to " + String(value, 2) + " m/s");
    } else {
        webPortal.sendResponse(true, "Steering scale base cleared — using the autopilot's "
                                     "MOT_SPD_SCA_BASE, or no scaling");
    }
    Debug::printfFeature(DebugFeature::VEHICLE,
        "[STEER] Speed-scaling base (local) set to %.2f m/s\n", value);
}

// === Steering park correction settings (SteeringController owns them, NVS "steering") ===

static const char* const PARK_SAVE_FAILED = "Failed to save the park correction setting";

void VehicleController::processSetSteerParkEnabledCommand(bool on, WebPortal& webPortal) {
    if (steering_.setParkEnabled(on) != SteeringController::ParkSetResult::OK) {
        webPortal.sendResponse(false, PARK_SAVE_FAILED);
        return;
    }
    webPortal.sendResponse(true, on ? "Park correction enabled" : "Park correction disabled");
}

// Strict non-negative integer (digits only, at most 5 of them); false otherwise
static bool parseParkInt(const String& s, int32_t& out) {
    if (s.length() == 0 || s.length() > 5) return false;
    int32_t v = 0;
    for (unsigned i = 0; i < s.length(); i++) {
        const char c = s[i];
        if (c < '0' || c > '9') return false;
        v = v * 10 + (c - '0');
    }
    out = v;
    return true;
}

void VehicleController::processSetSteerParkRungCommand(float rung, const String& strValue, WebPortal& webPortal) {
    static const char* const OUT_OF_RANGE = "Park rung out of range (duty 40-150, 40-200 ms)";
    if (isnan(rung) || rung != roundf(rung) || rung < 1.0f || rung > (float)STEER_PARK_RUNGS) {
        webPortal.sendResponse(false, "Invalid park rung (use 1-3)");
        return;
    }
    const uint8_t n = (uint8_t)rung;
    // strValue "D,T": two whole numbers, duty and ms
    String v = strValue;
    v.trim();
    const int comma = v.indexOf(',');
    int32_t duty = 0, ms = 0;
    String ds = comma > 0 ? v.substring(0, comma) : String();
    String ts = comma > 0 ? v.substring(comma + 1) : String();
    ds.trim();
    ts.trim();
    if (comma <= 0 || !parseParkInt(ds, duty) || !parseParkInt(ts, ms)) {
        webPortal.sendResponse(false, OUT_OF_RANGE);
        return;
    }
    switch (steering_.setParkRung(n, duty, ms)) {
        case SteeringController::ParkSetResult::OK:
            webPortal.sendResponse(true, "Park rung " + String(n) + " set to " + String(duty) + "×" + String(ms));
            return;
        case SteeringController::ParkSetResult::OUT_OF_RANGE:
            webPortal.sendResponse(false, OUT_OF_RANGE);
            return;
        case SteeringController::ParkSetResult::NOT_MONOTONIC:
            webPortal.sendResponse(false, "Park ladder must not decrease (rung " + String(n) + ")");
            return;
        case SteeringController::ParkSetResult::SAVE_FAILED:
        default:
            webPortal.sendResponse(false, PARK_SAVE_FAILED);
            return;
    }
}

void VehicleController::processSetSteerParkTolCommand(float deg, WebPortal& webPortal) {
    // Degrees from the page, rounded to the repo's 0.1° unit
    const int32_t tol = isfinite(deg) ? (int32_t)lroundf(deg * 10.0f) : -1;
    switch (steering_.setParkDoneTol(tol)) {
        case SteeringController::ParkSetResult::OK:
            webPortal.sendResponse(true, "Park tolerance set to " + String((float)tol / 10.0f, 1) + "°");
            return;
        case SteeringController::ParkSetResult::SAVE_FAILED:
            webPortal.sendResponse(false, PARK_SAVE_FAILED);
            return;
        default:
            webPortal.sendResponse(false, "Park tolerance out of range (0.1-0.5°)");
            return;
    }
}

void VehicleController::processSetSteerParkMaxCommand(float count, WebPortal& webPortal) {
    // Whole numbers only: 2.5 is refused, not rounded
    const bool whole = isfinite(count) && count == roundf(count) && count >= -1000.0f && count <= 1000.0f;
    const int32_t n = whole ? (int32_t)count : -1;
    switch (steering_.setParkMaxPulses(n)) {
        case SteeringController::ParkSetResult::OK:
            webPortal.sendResponse(true, "Park max pulses set to " + String(n));
            return;
        case SteeringController::ParkSetResult::SAVE_FAILED:
            webPortal.sendResponse(false, PARK_SAVE_FAILED);
            return;
        default:
            webPortal.sendResponse(false, "Park max pulses out of range (1-10)");
            return;
    }
}

void VehicleController::processSetTestSpeedCommand(float value, WebPortal& webPortal) {
    if (isnan(value) || value < 0.0f || value > STEER_SCALE_TEST_SPEED_MAX_MS) {
        webPortal.sendResponse(false, "Test speed out of range (0-" +
                                      String(STEER_SCALE_TEST_SPEED_MAX_MS, 1) + " m/s)");
        return;
    }

    if (value <= 0.0f) {
        steerTestSpeedMs_ = 0.0f;
        steerTestSpeedSetMs_ = 0;
        webPortal.sendResponse(true, "Test speed cleared — using the measured speed");
        Debug::printlnFeature(DebugFeature::VEHICLE, "[STEER] TEST speed override cleared");
        return;
    }

    // RAM ONLY — never persisted, cleared by a reboot, and fused to STEER_SCALE_TEST_SPEED_MS.
    // It substitutes a speed for the SCALING CALCULATION ONLY: the wheel odometry sent to the
    // autopilot, VFR_HUD, the SPEED_MAX limiter, the transmission interlock and the odometer all
    // keep using the real measured speed, so the bench configuration is structurally incapable
    // of becoming a driving configuration.
    steerTestSpeedMs_ = value;
    steerTestSpeedSetMs_ = millis();
    webPortal.sendResponse(true, "TEST speed " + String(value, 2) +
                                 " m/s — temporary, clears itself in " +
                                 String(STEER_SCALE_TEST_SPEED_MS / 1000) + " s");
    Debug::printfFeature(DebugFeature::VEHICLE,
        "[STEER] TEST speed override %.2f m/s (steering scale only, expires in %lu s)\n",
        value, (unsigned long)(STEER_SCALE_TEST_SPEED_MS / 1000));
}

void VehicleController::processThrottleCalBegin(WebPortal& webPortal) {
    if (!throttle_.beginCalibration(isEngineRunning())) {
        webPortal.sendResponse(false, "Cannot calibrate while engine is running");
        return;
    }
    webPortal.sendResponse(true, "Throttle calibration started");
}

void VehicleController::processThrottleCalJog(bool isFull, uint16_t us, WebPortal& webPortal) {
    if (!throttle_.isCalibrating()) {
        webPortal.sendResponse(false, "Throttle calibration not active");
        return;
    }
    if (isFull) throttle_.jogFull(us);
    else        throttle_.jogIdle(us);
    webPortal.sendResponse(true, "Throttle preview");
}

void VehicleController::processThrottleCalSave(WebPortal& webPortal) {
    String err;
    if (!throttle_.saveCalibration(err)) {
        webPortal.sendResponse(false, err);
        return;
    }
    webPortal.sendResponse(true, "Throttle calibration saved");
}

void VehicleController::processThrottleCalCancel(WebPortal& webPortal) {
    throttle_.cancelCalibration();
    webPortal.sendResponse(true, "Throttle calibration cancelled");
}

void VehicleController::processBrakeCommand(float value, WebPortal& webPortal) {
    // Validate brake percentage range
    if (value < 0.0f || value > 100.0f) {
        webPortal.sendResponse(false, "Invalid brake value (must be 0-100)");
        return;
    }

    // A running bench test stroke is aborted by any brake command
    if (endBrakeTest("set_brake")) {
        webPortal.sendResponse(true, "Brake test aborted");
    }

    // Apply brake percentage (uses same mechanism as MAVLink control)
    applyBrake(value);
    webPortal.sendResponse(true, "Brake set to " + String((int)value) + "%");
}

void VehicleController::processSetGearDefaultCommand(const String& gearStr, float positionPct, WebPortal& webPortal) {
    TransmissionController::Gear gear;
    if      (gearStr == "R") gear = TransmissionController::Gear::GEAR_REVERSE;
    else if (gearStr == "N") gear = TransmissionController::Gear::GEAR_NEUTRAL;
    else if (gearStr == "L") gear = TransmissionController::Gear::GEAR_LOW;
    else if (gearStr == "H") gear = TransmissionController::Gear::GEAR_HIGH;
    else {
        webPortal.sendResponse(false, "Invalid gear (use R/N/L/H)");
        return;
    }

    if (!transmission_.setDefaultPosition(gear, positionPct)) {
        webPortal.sendResponse(false, "Position out of range (0.0-100.0)");
        return;
    }

    String msg = "Default for " + gearStr + " set to " + String(positionPct, 1) + "%";
    Debug::printfFeature(DebugFeature::VEHICLE, "[WEB] %s\n", msg.c_str());
    webPortal.sendResponse(true, msg);
}

void VehicleController::processMoveToPositionCommand(float positionPct, WebPortal& webPortal) {
    if (positionPct < 0.0f || positionPct > 100.0f) {
        webPortal.sendResponse(false, "Position out of range (0.0-100.0)");
        return;
    }
    transmission_.moveToPercent(positionPct);
    Debug::printfFeature(DebugFeature::VEHICLE, "[WEB] Moving transmission to %.1f%%\n", positionPct);
    webPortal.sendResponse(true, "Moving to " + String(positionPct, 1) + "%");
}

void VehicleController::processBoostTestCommand(bool enable, WebPortal& webPortal) {
    if (enable) {
        boostManualActive_ = true;
        Debug::printlnFeature(DebugFeature::VEHICLE, "[BOOST] Manual test activated");
        webPortal.sendResponse(true, "Boost test started");
    } else {
        boostManualActive_ = false;
        if (gearBoostActive_) {
            canController_.setRPMPollInterval(CAN_POLL_INTERVAL_RPM);
            gearBoostActive_ = false;
            throttle_.idle();
        }
        Debug::printlnFeature(DebugFeature::VEHICLE, "[BOOST] Manual test stopped");
        webPortal.sendResponse(true, "Boost test stopped");
    }
}

void VehicleController::processSetBoostRpmCommand(int32_t rpm, WebPortal& webPortal) {
    if (rpm < 1700 || rpm > 2500) {
        webPortal.sendResponse(false, "Boost RPM out of range (1700-2500)");
        return;
    }
    boostTargetRpm_ = rpm;
    Preferences prefs;
    if (prefs.begin("boost", false)) {
        prefs.putInt("target_rpm", rpm);
        prefs.end();
    }
    Debug::printfFeature(DebugFeature::VEHICLE, "[BOOST] Target RPM set to %ld\n", rpm);
    webPortal.sendResponse(true, "Boost RPM set to " + String(rpm));
}

void VehicleController::processSetBoostEnabledCommand(bool enabled, WebPortal& webPortal) {
    // Persist first: RAM only changes once NVS holds the new value. One key in the shared
    // "boost" namespace (beside target_rpm) — never clear() it.
    Preferences prefs;
    bool ok = false;
    if (prefs.begin("boost", false)) {
        ok = prefs.putBool(BOOST_ENABLED_NVS_KEY, enabled) == sizeof(uint8_t);
        prefs.end();
    }
    if (!ok) {
        webPortal.sendResponse(false, "Failed to save gear boost setting");
        return;
    }

    boostGearEnabled_ = enabled;

    // Switched off while the PID holds RPM for a gear change (not the manual test): release it
    // exactly like the normal end of a gear change, then let the idle hold own the rest of the
    // shift. Switching on mid-shift keeps any idle hold; update() starts no PID while it lasts.
    if (!enabled && gearBoostActive_ && !boostManualActive_) {
        Debug::printlnFeature(DebugFeature::VEHICLE, "[BOOST] Switched off, releasing PID");
        canController_.setRPMPollInterval(CAN_POLL_INTERVAL_RPM);
        throttle_.idle();
        webThrottleDemandPct_ = 0.0f;
        gearBoostActive_ = false;
        if (transmission_.needsThrottleBoost()) {
            shiftIdleHold_ = true;
            Debug::printlnFeature(DebugFeature::VEHICLE, "[BOOST] Idle hold for the rest of the gear change");
        }
    }

    Debug::printfFeature(DebugFeature::VEHICLE, "[BOOST] Gear-change boost %s\n", enabled ? "enabled" : "disabled");
    webPortal.sendResponse(true, enabled ? "Gear boost enabled" : "Gear boost disabled");
}


void VehicleController::processCanProbeCommand(WebPortal& webPortal) {
    // Defer while a gear change is active to protect the high-rate RPM feedback the shift relies on.
    bool gearChangeActive = transmission_.isGearChangeActive() || transmission_.needsThrottleBoost();
    CANController::ProbeStart result = canController_.startProbe(gearChangeActive);

    switch (result) {
        case CANController::ProbeStart::STARTED:
            Debug::printlnFeature(DebugFeature::VEHICLE, "[WEB] ECU probe started");
            webPortal.sendResponse(true, "ECU probe started");
            break;
        case CANController::ProbeStart::BUSY:
            Debug::printlnFeature(DebugFeature::VEHICLE, "[WEB] ECU probe deferred (busy)");
            webPortal.sendResponse(false, "ECU probe busy (gear change, probe or CAN sniffer in progress)");
            break;
        case CANController::ProbeStart::NO_ECU:
            Debug::printlnFeature(DebugFeature::VEHICLE, "[WEB] ECU probe: no ECU / disconnected");
            webPortal.sendResponse(false, "No ECU / CAN disconnected");
            break;
    }
}

void VehicleController::processCanSniffCommand(WebPortal& webPortal) {
    bool gearChangeActive = transmission_.isGearChangeActive() || transmission_.needsThrottleBoost();
    switch (canController_.startSniff(CAN_SNIFF_WINDOW_MS, gearChangeActive)) {
        case CANController::SniffStart::STARTED:
            Debug::printlnFeature(DebugFeature::VEHICLE, "[WEB] CAN sniffer started");
            webPortal.sendResponse(true, "CAN sniffer started");
            break;
        case CANController::SniffStart::BUSY_PROBE:
            webPortal.sendResponse(false, "CAN sniffer refused: ECU probe active");
            break;
        case CANController::SniffStart::BUSY_LWS_ZERO:
            webPortal.sendResponse(false, "CAN sniffer refused: sensor zero-set active");
            break;
        case CANController::SniffStart::NOT_INITIALIZED:
            webPortal.sendResponse(false, "CAN sniffer refused: CAN not initialized");
            break;
        case CANController::SniffStart::BUSY:
        default:
            webPortal.sendResponse(false, "CAN sniffer refused: busy (gear change or already running)");
            break;
    }
}

bool VehicleController::setIgnitionState(const String& state, String& errorMsg) {
    RelayController::IgnitionState currentState = relayController_.getIgnitionState();
    RelayController::IgnitionState targetState;

    // Parse target state
    if (state == "OFF") {
        targetState = RelayController::IgnitionState::OFF;
    } else if (state == "ACC") {
        targetState = RelayController::IgnitionState::ACC;
    } else if (state == "IGNITION") {
        targetState = RelayController::IgnitionState::IGNITION;
    } else if (state == "START") {
        targetState = RelayController::IgnitionState::CRANKING;
    } else {
        errorMsg = "Invalid ignition state";
        return false;
    }

    // Safety interlock: prevent cranking if engine already running
    if (targetState == RelayController::IgnitionState::CRANKING) {
        CANController::VehicleData canData = canController_.getVehicleData();
        if (canData.dataValid && canData.engineRPM >= ENGINE_RUNNING_RPM_THRESHOLD) {
            errorMsg = "Engine already running";
            Debug::printfFeature(DebugFeature::VEHICLE, "[IGNITION] Rejected: engine already running (RPM: %d)\n", canData.engineRPM);
            return false;
        }
    }

    // Flush the persisted counters (distance and engine hours) on the TRANSITION into OFF
    // only — the web twin of the MAVLink ignition-OFF flush; re-selecting OFF while already
    // OFF writes nothing.
    if (targetState == RelayController::IgnitionState::OFF &&
        currentState != RelayController::IgnitionState::OFF) {
        speedSensor_.persistDistance();
        engineHours_.persist();
    }

    // Apply ignition state
    relayController_.setIgnitionState(targetState);
    Debug::printfFeature(DebugFeature::VEHICLE, "[IGNITION] State changed: %s\n", state.c_str());
    return true;
}

void VehicleController::setFrontLight(bool on) {
    relayController_.setFrontLight(on);
    Debug::printfFeature(DebugFeature::VEHICLE, "[LIGHT] Front light: %s\n", on ? "ON" : "OFF");
}

bool VehicleController::setWheelLock(bool locked) {
    bool ok = relayController_.setWheelLock(locked);
    if (ok) {
        Debug::printfFeature(DebugFeature::VEHICLE, "[WHEEL_LOCK] Front wheels: %s\n", locked ? "LOCKED" : "UNLOCKED");
    }
    return ok;
}

void VehicleController::processWheelLockCommand(bool locked, WebPortal& webPortal) {
    if (!isWheelLockFitted()) {
        // Aztec: no relay behind the function — never report a lock as applied.
        relayController_.setWheelLock(locked);   // logs the rejection once
        webPortal.sendResponse(false, "Front-wheel lock not fitted on this vehicle");
        return;
    }
    bool ok = setWheelLock(locked);
    webPortal.sendResponse(ok, ok ? String("Front wheels ") + (locked ? "LOCKED" : "UNLOCKED")
                                  : String("Wheel lock command rejected"));
}

void VehicleController::processRelayTestCommand(int32_t relayNumber, bool on, WebPortal& webPortal) {
    // Out-of-range numbers are folded to 0, which RelayController rejects with the
    // "must be 1-8" text (a uint8_t cast alone would wrap e.g. 257 onto Relay_1).
    uint8_t n = (relayNumber >= 1 && relayNumber <= 8) ? (uint8_t)relayNumber : 0;
    const char* reason = nullptr;
    bool ok = relayController_.setRelayTest(n, on, reason);
    if (!ok) {
        webPortal.sendResponse(false, String("Relay test: ") + (reason ? reason : "rejected"));
        return;
    }
    webPortal.sendResponse(true, String("Relay test: Relay_") + String(n) + (on ? " ON" : " OFF"));
}

void VehicleController::processRelayBoardCommand(const String& value, WebPortal& webPortal) {
    RelayBoardSetting setting = RelayBoardSetting::AUTO;
    if (!relayBoardSettingParse(value.c_str(), setting)) {
        webPortal.sendResponse(false, "Relay board must be auto, pca9557, xl9535 or tca9554");
        return;
    }
    // Persist first (RelayController owns the "relay" namespace); nothing else changes now.
    if (!relayController_.saveBoardSetting(setting)) {
        webPortal.sendResponse(false, "Failed to save the relay board setting");
        return;
    }
    webPortal.sendResponse(true, String("Relay board set to ") + relayBoardSettingToken(setting) +
                                 " — takes effect after reboot");
}

void VehicleController::processBoostCommand(bool on, WebPortal& webPortal) {
    if (!on) {
        // The rail feeds the steering VESC — dropping it on a live vehicle would
        // remove steering authority, so a disable is only allowed with ignition OFF.
        if (getIgnitionState() != RelayController::IgnitionState::OFF) {
            Debug::printlnFeature(DebugFeature::VEHICLE,
                "[RAIL] 24V disable refused — ignition is not OFF");
            webPortal.sendResponse(false,
                "24V rail powers the steering driver - turn ignition OFF first");
            return;
        }
        digitalWrite(PIN_BOOST_EN, LOW);
        boostEnabled_ = false;
        railLow_ = false;   // a deliberately disabled rail is not a fault
        lastRailWarnMs_ = 0;
        Debug::printlnFeature(DebugFeature::VEHICLE, "[RAIL] 24V boost DISABLED");
        webPortal.sendResponse(true, "24V rail OFF");
        return;
    }

    digitalWrite(PIN_BOOST_EN, HIGH);
    boostEnabled_ = true;
    boostEnabledAtMs_ = millis();   // restart the startup grace window
    railLow_ = false;
    lastRailWarnMs_ = 0;
    Debug::printlnFeature(DebugFeature::VEHICLE, "[RAIL] 24V boost ENABLED");
    webPortal.sendResponse(true, "24V rail ON");
}

void VehicleController::processSteerCalCommand(const String& which, WebPortal& webPortal) {
    if (steering_.isDiagLocked()) {
        webPortal.sendResponse(false, "Steering is held by the USB diagnostics console — send \"diag off\" first");
        return;
    }
    if (which == "steer_cal_center") {
        // The center is the steering sensor's own stored zero: there is no center capture.
        webPortal.sendResponse(false,
            "Capture center removed: the center is the sensor zero — use \"Set sensor zero\"");
        return;
    }

    const bool left = (which == "steer_cal_left");
    const String what = left ? "left limit" : "right limit";
    const bool ok = left ? steering_.captureLeftLimit() : steering_.captureRightLimit();
    if (!ok) {
        const char* reason = steering_.getCaptureError();
        webPortal.sendResponse(false, "Capture " + what + " failed: " + String(reason ? reason : "unknown"));
        return;
    }

    // Saved immediately; reported in degrees, firmware sign (+ = right)
    String msg = "Steering " + what + " saved: " +
                 String((float)steering_.getLastCapturePos() / 10.0f, 1) + "°";
    if (steering_.isLastCaptureBeyondSafe()) {
        msg += " — WARNING: beyond the ±550° safe range, near the sensor latch at ~600°"
               " (closed-loop moves stop at 550°)";
    }
    if (steering_.isLastCaptureToggled()) {
        // The capture inferred the sensor direction; the opposite limit was cleared.
        msg += String(" — sensor direction detected: ") +
               (steering_.isSensorInverted() ? "mirrored" : "normal") +
               " — capture the " + (left ? "right" : "left") + " limit again";
    } else {
        msg += steering_.isCalibrated() ? " — calibration complete" : " — capture the other limit too";
    }
    webPortal.sendResponse(true, msg);
}

void VehicleController::processSteerZeroCommand(WebPortal& webPortal) {
    if (steering_.isDiagLocked()) {
        webPortal.sendResponse(false, "Steering is held by the USB diagnostics console — send \"diag off\" first");
        return;
    }
    if (!steering_.requestSensorZero()) {
        const char* why = steering_.getZeroRefusal();
        webPortal.sendResponse(false, "Sensor zero refused: " + String(why ? why : "unknown"));
        return;
    }
    steerZeroResponsePortal_ = &webPortal;   // final result sent from update()
    webPortal.sendResponse(true, "Sensor zero started — Left/Right limits will be erased");
}

void VehicleController::processSteerJogCommand(float value, WebPortal& webPortal) {
    if (steering_.isDiagLocked()) {
        webPortal.sendResponse(false, "Steering is held by the USB diagnostics console — send \"diag off\" first");
        return;
    }
    // value encodes direction and speed: sign = direction, |value| = PWM duty.
    // |value| <= 1 (legacy -1/0/1 form) uses the default jog duty.
    int8_t direction = (value > 0.0f) ? 1 : (value < 0.0f) ? -1 : 0;
    float mag = fabsf(value);
    uint8_t duty = (mag > 1.0f) ? (uint8_t)min(mag, 255.0f) : STEER_JOG_DUTY;
    steering_.jog(direction, duty);
    webPortal.sendResponse(true, direction == 0 ? "Jog stop" : (direction > 0 ? "Jog right" : "Jog left"));
}

void VehicleController::processSteerNudgeCommand(int8_t direction, WebPortal& webPortal) {
    if (steering_.isDiagLocked()) {
        webPortal.sendResponse(false, "Steering is held by the USB diagnostics console — send \"diag off\" first");
        return;
    }
    if (direction == 0) {
        webPortal.sendResponse(false, "Nudge needs a direction");
        return;
    }
    steering_.nudge(direction);
    webPortal.sendResponse(true, direction > 0 ? "Nudge right" : "Nudge left");
}

void VehicleController::processWebControlCommand(bool on, WebPortal& webPortal) {
    setWebControl(on);
    webPortal.sendResponse(true, on ? "Web control engaged" : "Web control released");
}

void VehicleController::processIgnitionCommand(const String& state, WebPortal& webPortal) {
    String errorMsg;
    if (setIgnitionState(state, errorMsg)) {
        webPortal.sendResponse(true, "Ignition set to " + state);
    } else {
        webPortal.sendResponse(false, errorMsg);
    }
}

void VehicleController::processLightCommand(bool on, WebPortal& webPortal) {
    setFrontLight(on);
    webPortal.sendResponse(true, String("Front light ") + (on ? "ON" : "OFF"));
}

void VehicleController::applyBrake(float brakePct) {
    if (currentBrakeTarget_ == brakePct) { return ;}
    // Clamp brake percentage to valid range
    if (brakePct < 5.0f) brakePct = 0.0f;
    if (brakePct > 100.0f) brakePct = 100.0f;

    // Update target
    currentBrakeTarget_ = brakePct;
}

void VehicleController::updateBrakeControl() {
    // Retract time bound (change add-brake-current-contact-control, design D15, stage 1).
    // A non-zero target ends any timed retraction and re-enables the drive after a bound stop.
    if (currentBrakeTarget_ != 0.0f) {
        brakeRetractRunning_ = false;
        brakeRetractBounded_ = false;
    } else if (brakeRetractBounded_) {
        return;   // stopped by the bound: nothing is driven until the next non-zero target
    } else if (brakeRetractRunning_ &&
               brakeRetractTimedOut(brakeRetractStartMs_, millis(), brakeTravelMs_)) {
        // The bound passed before today's In5 path ended the retraction (In5 stuck "not
        // asserted", or asserting very late): a normal, silent stop. The actuator's own limit
        // switch has cut the motor long before; this only removes the −255 left commanded.
        const uint32_t ranMs = millis() - brakeRetractStartMs_;
        brake_.stop();
        currentBrakePosition_ = 0.0f;
        brakeIsMoving_ = false;
        lastBrakeUpdateTime_ = 0;
        brakeSensorTriggerTime_ = 0;
        brakeRetractRunning_ = false;
        brakeRetractBounded_ = true;
        Debug::printfFeature(DebugFeature::BRAKE,
            "[BRAKE] Retract time bound: stopped after %lu ms (%d x travel %u ms)%s\n",
            (unsigned long)ranMs, BRAKE_RETRACT_LIMIT_FACTOR, (unsigned)brakeTravelMs_,
            brakeRetractSawIn5_ ? ", In5 asserted late" : ", In5 never asserted");
        // One info line per boot, the first time a retraction ends without In5 (never a warning:
        // with In5 stuck "not asserted" the bound ends every release).
        if (!brakeRetractSawIn5_ && !brakeRetractJournaled_) {
            brakeRetractJournaled_ = true;
            EventJournal::log(JSrc::BRAKE, JLvl::I, "retract_bound", "ms=%lu", (unsigned long)ranMs);
        }
        return;
    }

    float positionError = currentBrakeTarget_ - currentBrakePosition_;

    // Special case: If target is 0% (released), check sensor for confirmation with overrun
    if (currentBrakeTarget_ == 0.0f && 
        isBrakeReleased() && 
        abs(positionError) < BRAKE_TOLERANCE) {

        // Sensor detected release
        if (brakeSensorTriggerTime_ == 0) {
            // First detection - start overrun timer
            brakeSensorTriggerTime_ = millis();
            Debug::printfFeature(DebugFeature::BRAKE,
                "[BRAKE] Sensor triggered at %.1f%%, continuing for %dms overrun\n",
                currentBrakePosition_, BRAKE_SENSOR_OVERRUN_TIME);
        }

        // Check if overrun period has elapsed
        uint32_t now = millis();
        uint32_t overrunDuration = now - brakeSensorTriggerTime_;

        if (overrunDuration >= BRAKE_SENSOR_OVERRUN_TIME) {
            // Overrun complete - stop and sync position
            if (currentBrakePosition_ != 0.0f) {
                Debug::printfFeature(DebugFeature::BRAKE,
                    "[BRAKE] Overrun complete (%lums), syncing position to 0%%\n", overrunDuration);
                currentBrakePosition_ = 0.0f;
            }

            // Stop actuator
            if (brakeIsMoving_) {
                uint32_t movementDuration = millis() - brakeMovementStartTime_;
                Debug::printfFeature(DebugFeature::BRAKE,
                    "[BRAKE] Stopped by sensor. Movement: %lums\n", movementDuration);
                brakeIsMoving_ = false;
                lastBrakeUpdateTime_ = 0;
            }
            brake_.stop();
            brakeRetractRunning_ = false;   // ended by today's In5 path, before the bound
            return;
        } else {
            // Still in overrun period - keep retracting
            brake_.setSpeed(-255);
            noteBrakeRetractDrive();       // the overrun drives −255 toward 0: under the retract bound
            brakeRetractSawIn5_ = true;    // ended by the bound now = In5 asserted late, no journal line
            static uint32_t lastOverrunLog = 0;
            if (now - lastOverrunLog > 100) {
                Debug::printfFeature(DebugFeature::BRAKE,
                    "[BRAKE] Sensor overrun: %lums / %ldms remaining\n",
                    overrunDuration, (long)(BRAKE_SENSOR_OVERRUN_TIME - overrunDuration));
                lastOverrunLog = now;
            }
            return;
        }
    } else {
        // Not releasing or sensor not triggered - reset trigger time
        brakeSensorTriggerTime_ = 0;
    }

    // Check if we need to move
    if (abs(positionError) > BRAKE_TOLERANCE) {
        // Brake needs to move
        if (!brakeIsMoving_) {
            // Just started moving
            brakeMovementStartTime_ = millis();
            lastBrakeUpdateTime_ = brakeMovementStartTime_;  // Reset position tracking baseline
            brakeIsMoving_ = true;
            Debug::printfFeature(DebugFeature::BRAKE,
                "[BRAKE] Starting movement: %.1f%% -> %.1f%% (error: %.1f%%)\n",
                currentBrakePosition_, currentBrakeTarget_, positionError);
        }

        // Positive = extend (apply brake), negative = retract (release brake)
        float direction = (positionError > 0.0f) ? 1.0f : -1.0f;
        int16_t speed = (int16_t)(255 * direction);

        // Apply speed to actuator
        brake_.setSpeed(speed);
        if (speed < 0 && currentBrakeTarget_ == 0.0f) {
            noteBrakeRetractDrive();   // a retraction toward 0 begins (or continues)
        }

        // Update estimated position based on time and speed
        uint32_t now = millis();
        uint32_t dt = min(now - lastBrakeUpdateTime_, 100UL);  // Cap at 100ms

        float oldPosition = currentBrakePosition_;

        // Calculate movement rate based on speed
        float speedFraction = abs(speed) / 255.0f;
        float movementRate = brakeRatePctPerMs(brakeTravelMs_) * speedFraction;  // %/ms
        float expectedMovement = movementRate * dt;

        currentBrakePosition_ += direction * expectedMovement;

        // Clamp to valid range
        if (currentBrakePosition_ < 0.0f) currentBrakePosition_ = 0.0f;
        if (currentBrakePosition_ > 100.0f) currentBrakePosition_ = 100.0f;

        // Detailed logging every 500ms
        static uint32_t lastProgressLog = 0;
        if (now - lastProgressLog > 500) {
            float actualMovement = currentBrakePosition_ - oldPosition;
            Debug::printfFeature(DebugFeature::BRAKE,
                "[BRAKE] Progress: %.1f%%→%.1f%% (Δ%.2f%% in %lums, rate=%.3f%%/ms)\n",
                oldPosition, currentBrakePosition_, actualMovement, dt, movementRate);
            Debug::printfFeature(DebugFeature::BRAKE,
                "[BRAKE] Target: %.1f%%, Error: %.1f%%, Duration: %lums, Speed: %d PWM, Dir: %s\n",
                currentBrakeTarget_, positionError, now - brakeMovementStartTime_, speed,
                direction > 0 ? "PRESS" : "RELEASE");
            lastProgressLog = now;
        }

        // Update timestamp
        lastBrakeUpdateTime_ = now;

    } else if (currentBrakeTarget_ != 0.0f) {
        // Brake is at target position (within tolerance)
        if (brakeIsMoving_) {
            // Just stopped moving
            uint32_t movementDuration = millis() - brakeMovementStartTime_;
            Debug::printfFeature(DebugFeature::BRAKE,
                "[BRAKE] Stopped at %.1f%%. Movement: %lums\n",
                currentBrakePosition_, movementDuration);
            brakeIsMoving_ = false;
            lastBrakeUpdateTime_ = 0;
            brakeSensorTriggerTime_ = 0;  // Reset sensor trigger
        }

        // Hold position against cylinder hydraulic preassure return
        // (configured hold drive; 0 = no push, the actuator coasts)
        if (brakeHoldPwm_ > 0) {
            brake_.setSpeed(brakeHoldPwm_);
        } else {
            brake_.stop();
        }
    }
}

void VehicleController::noteBrakeRetractDrive() {
    if (!brakeRetractRunning_) {
        brakeRetractRunning_ = true;
        brakeRetractSawIn5_ = false;
        brakeRetractStartMs_ = millis();
    }
}

// ---- Bench test stroke (change add-brake-current-contact-control, design D20) ----

void VehicleController::updateBrakeTest(uint32_t nowMs) {
    if ((uint32_t)(nowMs - brakeTestStartMs_) >= brakeTestMs_) {
        endBrakeTest("done");
        return;
    }
    brake_.setSpeed(brakeTestDrive_);
}

bool VehicleController::endBrakeTest(const char* why) {
    if (!brakeTestActive_) {
        return false;
    }
    brakeTestActive_ = false;
    brake_.stop();
    brakeTestEndWhy_ = why;
    brakeTestRanMs_ = millis() - brakeTestStartMs_;
    // Position unknown after a free drive: estimate 100 %, as after boot, so a target 0
    // retracts fully (under the retract time bound) and a non-zero target moves from there.
    currentBrakePosition_ = 100.0f;
    brakeIsMoving_ = false;
    lastBrakeUpdateTime_ = 0;
    brakeSensorTriggerTime_ = 0;
    brakeRetractRunning_ = false;
    brakeRetractBounded_ = false;
    Debug::printfFeature(DebugFeature::BRAKE,
        "[BRAKE] Test stroke %s after %lu ms (drive %d) - estimate set to 100%%\n",
        why, (unsigned long)(millis() - brakeTestStartMs_), (int)brakeTestDrive_);
    return true;
}

void VehicleController::processBrakeRecArmCommand(WebPortal& webPortal) {
    brakeSense_.recArm(brakeTravelMs_, brakeHoldPwm_);
    webPortal.sendResponse(true, "Brake recording armed");
}

void VehicleController::processBrakeRecStopCommand(WebPortal& webPortal) {
    const uint16_t n = brakeSense_.recStop();
    webPortal.sendResponse(true, "Brake recording stopped (" + String((unsigned)n) + " samples)");
}

void VehicleController::processBrakeTestCommand(float duty, int32_t ms, WebPortal& webPortal) {
    if (!isfinite(duty)) {
        webPortal.sendResponse(false, "Brake test out of range (duty -100-100 %, 100-4000 ms)");
        return;
    }
    const long dutyPct = lroundf(duty);
    if (dutyPct == 0) {
        // duty 0 = abort (also answered when nothing runs, so the page always gets a reply)
        endBrakeTest("aborted");
        webPortal.sendResponse(true, "Brake test aborted");
        return;
    }
    if (currentInputSource_ != InputSource::WEB) {
        webPortal.sendResponse(false, "Brake test needs web control");
        return;
    }
    if (transmission_.isGearChangeActive()) {
        webPortal.sendResponse(false, "Brake test refused during a gear change");
        return;
    }
    if (dutyPct < -100 || dutyPct > 100 ||
        ms < BRAKE_TEST_MS_MIN || ms > BRAKE_TEST_MS_MAX) {
        webPortal.sendResponse(false, "Brake test out of range (duty -100-100 %, 100-4000 ms)");
        return;
    }
    beginBrakeTest(brakeTestDutyToDrive((int32_t)dutyPct), (uint32_t)ms);
    webPortal.sendResponse(true, "Brake test " + String(dutyPct) + " % for " + String((long)ms) + " ms");
}

void VehicleController::beginBrakeTest(int16_t drive, uint32_t ms) {
    // A new test replaces a running one (no estimate reset in between: it drives again at once).
    brakeTestActive_ = false;
    brakeTestDrive_ = drive;
    brakeTestMs_ = ms;
    brakeTestStartMs_ = millis();
    brakeTestActive_ = true;
    brakeIsMoving_ = false;
    brakeSensorTriggerTime_ = 0;
    brakeRetractRunning_ = false;
    brakeRetractBounded_ = false;
    // Recorded automatically: arm now, the recording starts on the first loop with the drive on.
    brakeSense_.recArm(brakeTravelMs_, brakeHoldPwm_);
    brake_.setSpeed(brakeTestDrive_);
    Debug::printfFeature(DebugFeature::BRAKE, "[BRAKE] Test stroke: drive %d for %lu ms\n",
                         (int)brakeTestDrive_, (unsigned long)ms);
}

void VehicleController::startBrakeTestUsb(int32_t dutyPct, uint32_t ms) {
    beginBrakeTest(brakeTestDutyToDrive(dutyPct), ms);
}

void VehicleController::setBrakeTargetUsb(float pct) {
    endBrakeTest("set_brake");   // like the web set_brake
    applyBrake(pct);
}

void VehicleController::updateShiftIdleHold() {
    bool shifting = transmission_.needsThrottleBoost();

    if (shiftIdleHold_) {
        // A manual boost test started mid-hold owns the servo (gearBoostActive_): don't fight it.
        if (!shifting) {
            Debug::printlnFeature(DebugFeature::VEHICLE, "[BOOST] Gear change complete, releasing idle hold");
            if (!gearBoostActive_) throttle_.idle();
            webThrottleDemandPct_ = 0.0f;  // the hold ended at IDLE — don't let the old web demand undo it
            shiftIdleHold_ = false;
            return;
        }
        if (!gearBoostActive_) throttle_.idle();
        return;
    }

    // Start only with the switch off and nothing else owning the throttle (PID / manual test).
    // Idle is always safe: no CAN / engine-RPM precondition, the RPM poll rate is left alone.
    if (shifting && !boostGearEnabled_ && !gearBoostActive_ && !boostManualActive_) {
        shiftIdleHold_ = true;
        throttle_.idle();
        Debug::printlnFeature(DebugFeature::VEHICLE, "[BOOST] Boost off, holding idle during gear change");
    }
}

void VehicleController::updateGearBoostPID() {
    uint32_t now = millis();
    CANController::VehicleData canData = canController_.getVehicleData();

    // Deactivate when gear change completes (skip if in manual test mode)
    if (gearBoostActive_ && !boostManualActive_ && !transmission_.needsThrottleBoost()) {
        Debug::printlnFeature(DebugFeature::VEHICLE, "[BOOST] Gear change complete, releasing PID");
        canController_.setRPMPollInterval(CAN_POLL_INTERVAL_RPM);
        throttle_.idle();
        webThrottleDemandPct_ = 0.0f;  // the boost released to IDLE — don't let the old web demand undo it
        gearBoostActive_ = false;
        return;
    }

    // Activate on first call (gear change just started, or manual test triggered)
    if (!gearBoostActive_) {
        if (!canData.dataValid || canData.engineRPM < ENGINE_RUNNING_RPM_THRESHOLD) {
            return;  // Engine not running — unsafe to boost throttle
        }
        gearBoostActive_ = true;
        gearBoostStartTime_ = now;
        pidLastUpdateTime_ = now;
        lastCanUpdateTime_ = 0;
        pidIntegral_ = 0.0f;
        pidPrevError_ = 0.0f;
        lastPIDThrottleUs_ = throttle_.getIdleUs();
        canController_.setRPMPollInterval(CAN_POLL_INTERVAL_RPM_BOOST);
        Debug::printfFeature(DebugFeature::VEHICLE, "[BOOST] PID activated, target=%ld RPM\n", boostTargetRpm_);
    }

    // Safety timeout
    if (now - gearBoostStartTime_ > TRANS_GEAR_BOOST_TIMEOUT) {
        Debug::printlnFeature(DebugFeature::VEHICLE, "[BOOST] Timeout, releasing gear boost PID");
        canController_.setRPMPollInterval(CAN_POLL_INTERVAL_RPM);
        gearBoostActive_ = false;
        throttle_.idle();
        webThrottleDemandPct_ = 0.0f;  // same reasoning as the normal release above
        return;
    }

    // CAN stale: hold last µs, don't accumulate integral
    if (!canData.dataValid) {
        throttle_.idle();
        return;
    }

    // No new CAN sample since last compute: hold last µs, skip integral accumulation
    if (canData.lastUpdateTime == lastCanUpdateTime_) {
        throttle_.setThrottleUs(lastPIDThrottleUs_);
        return;
    }
    lastCanUpdateTime_ = canData.lastUpdateTime;

    // Compute PID
    float dt = (now - pidLastUpdateTime_) / 1000.0f;
    if (dt < 0.001f) dt = 0.001f;
    pidLastUpdateTime_ = now;

    float error = (float)boostTargetRpm_ - (float)canData.engineRPM;

    // Reset integral on zero-crossing to prevent windup from fighting recovery
    if (pidPrevError_ != 0.0f && ((error > 0.0f) != (pidPrevError_ > 0.0f))) {
        pidIntegral_ = 0.0f;
    }

    // Anti-windup: clamp integral so its contribution is ≤ half of max output
    const float integralLimit = (TRANS_GEAR_BOOST_PID_KI > 0.0f)
        ? (TRANS_GEAR_BOOST_MAX_PCT * 0.5f / TRANS_GEAR_BOOST_PID_KI) : 0.0f;
    pidIntegral_ += error * dt;
    pidIntegral_ = constrain(pidIntegral_, -integralLimit, integralLimit);

    float derivative = (error - pidPrevError_) / dt;
    pidPrevError_ = error;

    float outputPct = TRANS_GEAR_BOOST_PID_KP * error
                    + TRANS_GEAR_BOOST_PID_KI * pidIntegral_
                    + TRANS_GEAR_BOOST_PID_KD * derivative;
    outputPct = constrain(outputPct, 0.0f, TRANS_GEAR_BOOST_MAX_PCT);

    uint16_t targetUs = throttle_.percentToUs(outputPct);
    int delta = constrain((int)targetUs - (int)lastPIDThrottleUs_, -TRANS_GEAR_BOOST_SLEW_RATE_US, TRANS_GEAR_BOOST_SLEW_RATE_US);
    uint16_t us = (uint16_t)((int)lastPIDThrottleUs_ + delta);
    lastPIDThrottleUs_ = us;
    throttle_.setThrottleUs(us);

    static uint32_t lastProgressLog = 0;
    if (now - lastProgressLog > 250) {
        Debug::printfFeature(DebugFeature::VEHICLE, "[BOOST] Us=%d Error=%.0f RPM=%d CAN_age=%lums\n", us, error, canData.engineRPM, now - canData.lastUpdateTime);
        lastProgressLog = now;
    }
}
