#include "TelemetryManager.h"
#include "EventJournal.h"
#include "I2cBusRecovery.h"
#include "RcRemoteLaw.h"

TelemetryManager::TelemetryManager(VehicleController& vehicleController,
                                   WebPortal& webPortal,
                                   MavlinkInterface& mavlink)
    : vehicleController_(vehicleController),
      webPortal_(webPortal),
      mavlink_(mavlink),
      lastBroadcast_(0),
      broadcastInterval_(TELEMETRY_INTERVAL) {
}

void TelemetryManager::update() {
    if (millis() - lastBroadcast_ < broadcastInterval_) {
        return;
    }
    WebPortal::Telemetry telemetry = collectTelemetry();
    broadcastToWeb(telemetry);
    lastBroadcast_ = millis();
}

InputSource TelemetryManager::determineInputSource() {
    // Latched web-control override: auto-release if all browsers have disconnected
    // (Q11a — the link is considered lost when the client count drops to zero).
    if (vehicleController_.isWebControl() && webPortal_.getClientCount() == 0) {
        vehicleController_.setWebControl(false);
    }
    // While engaged (and a browser is present), web fully overrides MAVLink.
    if (vehicleController_.isWebControl() && webPortal_.getClientCount() > 0) {
        return InputSource::WEB;
    }
    if (mavlink_.isSignalValid()) {
        return InputSource::MAVLINK;
    }
    if (webPortal_.getClientCount() > 0) {
        return InputSource::WEB;
    }
    return InputSource::FAILSAFE;
}

WebPortal::Telemetry TelemetryManager::collectTelemetry() {
    WebPortal::Telemetry telemetry;

    telemetry.timestamp = millis();

    telemetry.gear = vehicleController_.getCurrentGearString();
    {
        // Bench wiring check: the raw gear code and its instant decode (no retry cache)
        const TransmissionController& trans = vehicleController_.getTransmission();
        telemetry.gear_code = trans.getGearCode();
        telemetry.gear_sensed = telemetry.gear_code < 0
            ? "?"
            : TransmissionController::getGearLetter(trans.decodeGearCode((uint8_t)telemetry.gear_code));
        // Active code table (web gear code calibration)
        using G = TransmissionController::Gear;
        auto codeOrUnset = [&trans](G g) -> int8_t {
            uint8_t c = trans.getGearCodeFor(g);
            return c == TransmissionController::GEAR_CODE_UNSET ? (int8_t)-1 : (int8_t)c;
        };
        telemetry.gear_code_r = codeOrUnset(G::GEAR_REVERSE);
        telemetry.gear_code_n = codeOrUnset(G::GEAR_NEUTRAL);
        telemetry.gear_code_h = codeOrUnset(G::GEAR_HIGH);
        telemetry.gear_code_l = codeOrUnset(G::GEAR_LOW);
        telemetry.gear_codes_custom =
            (trans.isGearCodeDefault(G::GEAR_REVERSE) ? 0 : 0x01) |
            (trans.isGearCodeDefault(G::GEAR_NEUTRAL) ? 0 : 0x02) |
            (trans.isGearCodeDefault(G::GEAR_HIGH)    ? 0 : 0x04) |
            (trans.isGearCodeDefault(G::GEAR_LOW)     ? 0 : 0x08);
    }
    telemetry.steering_pct = (int)vehicleController_.getSteeringPercent();
    const SteeringController& steering = vehicleController_.getSteering();
    // Steering angle sensor (Bosch LWS on CAN): degrees, firmware sign (+ = right)
    const LwsSensor& lws = steering.lwsSensor();
    telemetry.steer_angle_valid = steering.hasAngle();
    telemetry.steer_angle = steering.getAngleDeg();
    telemetry.steer_rate_valid = steering.hasRate();
    telemetry.steer_rate = (float)steering.getRateDegS();
    telemetry.steer_left_set = steering.getLeftLimit() != SteeringController::POS_UNSET;
    telemetry.steer_left = (float)steering.getLeftLimit() / 10.0f;
    telemetry.steer_right_set = steering.getRightLimit() != SteeringController::POS_UNSET;
    telemetry.steer_right = (float)steering.getRightLimit() / 10.0f;
    telemetry.steer_lws_seen = lws.hasFrame();
    telemetry.steer_lws_ok = lws.statusOk();
    telemetry.steer_lws_cal = lws.statusCal();
    telemetry.steer_lws_adj = lws.statusAdj();
    telemetry.steer_lws_fault_code = lws.faultCode();
    telemetry.steer_sensor_fault = SteeringController::faultToken(steering.getSensorFault());
    telemetry.steer_mode = steerModeToken(vehicleController_.getSteerMode());
    telemetry.steer_sensor_ok = steering.isSensorOk();
    telemetry.steer_calibrated = steering.isCalibrated();
    telemetry.steer_range_warning = steering.isRangeWarning();
    telemetry.steer_sensor_inv = steering.isSensorInverted();
    telemetry.steer_lws_fps = lws.fps();
    telemetry.steer_lws_crc_err = lws.crcErrors();
    telemetry.steer_lws_cnt_err = lws.counterErrors();
    telemetry.steer_lws_miss = lws.missedFrames();
    telemetry.steer_zero_state = SteeringController::zeroStateToken(steering.getZeroState());
    telemetry.steer_zero_error = steering.getZeroError();
    telemetry.steer_motor_current = steering.getMotorCurrent();
    telemetry.steer_fet_temp = steering.getFetTemp();
    telemetry.steer_vesc_fault = steering.getVescFault();
    telemetry.steer_driver_ok = steering.isDriverOk();
    telemetry.steer_vin = steering.getInputVoltage();
    telemetry.steer_vin_low = telemetry.steer_driver_ok && telemetry.steer_vin < STEER_VIN_LOW_V;
    telemetry.steer_park_enabled = steering.isParkEnabled();
    for (uint8_t i = 0; i < 3; i++) {
        telemetry.steer_park_d[i] = steering.getParkRung(i).duty;
        telemetry.steer_park_t[i] = steering.getParkRung(i).ms;
    }
    telemetry.steer_park_tol = (float)steering.getParkDoneTol() / 10.0f;
    telemetry.steer_park_max = steering.getParkMaxPulses();
    const SteeringController::ParkLastResult& parkLast = steering.getParkLast();
    telemetry.steer_park_last_outcome = SteeringController::parkOutcomeToken(parkLast.outcome);
    telemetry.steer_park_last_pulses = parkLast.pulses;
    telemetry.steer_park_last_residual = (float)parkLast.residual / 10.0f;
    telemetry.steer_park_last_duty = parkLast.duty;
    telemetry.steer_park_last_ms = parkLast.ms;
    telemetry.throttle_us = vehicleController_.getThrottleUs();
    telemetry.throttle_idle_us = vehicleController_.getThrottleIdleUs();
    telemetry.throttle_full_us = vehicleController_.getThrottleFullUs();
    telemetry.throttle_calibrating = vehicleController_.isThrottleCalibrating();
    telemetry.input_source = getInputSourceName(vehicleController_.getInputSource());

    // Transmission servo position (0.0–100.0 %)
    telemetry.hall_position = vehicleController_.getTransmission().getCurrentServoPct();

    // Service brake (Bosch iBooster on CAN, change replace-aztec-brake-with-ibooster D10): the
    // measured rod (not the target), the command, the unit's state and fields, the settings in use
    // and the session counters. Unknown unit fields are -1 / NAN (JSON null).
    {
        const IboosterBrake& sb = vehicleController_.getServiceBrake();
        const IboosterBrake::IbSnapshot& ib = sb.snapshot();
        const bool fresh = ib.have39D && ib.age39DMs <= IB_STATUS_STALE_MS;
        const bool fresh38F = ib.have38F && ib.age38FMs <= IB_STATUS_STALE_MS;
        telemetry.brake_pct = sb.appliedPct();
        telemetry.brake_target_pct = vehicleController_.getBrakeTargetPct();
        telemetry.brake_rod_mm = sb.rodMm();
        telemetry.brake_state = sb.stateToken();
        telemetry.ib_st = fresh ? (int16_t)ib.st : (int16_t)-1;
        telemetry.ib_is = fresh ? (int16_t)ib.is : (int16_t)-1;
        telemetry.ib_drv = fresh ? (int16_t)ib.drv : (int16_t)-1;
        telemetry.ib_partner = fresh38F && ib.partner == 1;
        telemetry.ib_runout = fresh38F ? ib.runoutBar : 0;
        telemetry.brake_max_mm = sb.getMaxMm10() / 10.0f;
        telemetry.brake_apply_mlps = sb.getApplyRate();
        telemetry.brake_release_mlps = sb.getReleaseRate();
        telemetry.ib_tx_miss = ib.txMiss;
        telemetry.ib_gap_max_ms = ib.gapMaxMs;
        telemetry.ib_faults = ib.faults;
    }
    telemetry.mav_active = mavlink_.isSignalValid();
    telemetry.web_control = vehicleController_.isWebControl();

    // Hall speed sensor — populated independently of CAN validity
    // m/s here as everywhere inside the firmware; WebPortal converts to km/h for the UI.
    telemetry.vehicle_speed_ms = vehicleController_.getVehicleSpeedMs();
    telemetry.speed_valid = vehicleController_.isVehicleSpeedValid();
    telemetry.speed_ppr = vehicleController_.getSpeedPulsesPerRev();
    telemetry.speed_pulse_total = vehicleController_.getSpeedPulseTotal();
    telemetry.speed_circ_mm = vehicleController_.getSpeedWheelCircumferenceMm();
    // Distance counters — the exact millimetre counters scaled to km at this point, not a
    // separately maintained total. Never gated: distance already driven stays true.
    telemetry.odo_km = vehicleController_.getOdoKm();
    telemetry.trip_km = vehicleController_.getTripKm();
    // Engine hour meter — the exact second counter scaled to hours at this point, not a
    // separately maintained total. Never gated: time already run stays true.
    telemetry.engine_hours = vehicleController_.getEngineHours();
    telemetry.engine_trip_hours = vehicleController_.getEngineTripHours();
    // The effective limit: min(SPEED_MAX, fixed ceiling of the expected gear). 0 means no limit.
    // The source token's gear letter is the expected gear the limiter uses, not the sensed gear.
    telemetry.speed_limit_ms = vehicleController_.getSpeedLimitMs();
    telemetry.speed_limit_src = vehicleController_.getSpeedLimitSourceKey();
    telemetry.speed_limit_ceil = vehicleController_.getSpeedLimitCeilingPct();
    // The persisted limiter settings, and the saturation indicator (live flag + the firmware's
    // display hold, so every client — including one that joins late — shows the same state).
    telemetry.speed_limit_floor = vehicleController_.getSpeedLimitFloorPct();
    telemetry.speed_limit_slew = vehicleController_.getSpeedLimitSlewPctS();
    telemetry.throttle_open_slew = (uint16_t)lroundf(vehicleController_.getThrottleOpenSlewPctS());
    telemetry.speed_limit_sat = vehicleController_.isSpeedLimitSaturated();
    telemetry.speed_limit_sat_held = vehicleController_.isSpeedLimitSatHeld();
    // Speed governor: switch, mode of the latest evaluation, setpoint / output (0 unless active),
    // the at-idle badge (with its display hold) and the settings in use.
    telemetry.gov_en = vehicleController_.isGovEnabled();
    telemetry.gov_state = vehicleController_.getGovStateToken();
    telemetry.gov_sp_ms = vehicleController_.getGovSetpointMs();
    telemetry.gov_out = vehicleController_.getGovOutputPct();
    telemetry.gov_sat = vehicleController_.isGovSatHeld();
    telemetry.gov_kp = vehicleController_.getGovKp();
    telemetry.gov_ki = vehicleController_.getGovKi();
    telemetry.gov_acc = vehicleController_.getGovAccMs2();
    telemetry.gov_dec = vehicleController_.getGovDecMs2();
    telemetry.gov_launch = vehicleController_.getGovLaunchPct();
    telemetry.gov_dz_eng = vehicleController_.getGovDzEngMs();
    telemetry.gov_dz_rel = vehicleController_.getGovDzRelMs();
    telemetry.gov_dz_max = vehicleController_.getGovDzMaxPct();
    telemetry.gov_dz_eng_eff = vehicleController_.getGovDzEngEffMs();
    telemetry.gov_dz_rel_eff = vehicleController_.getGovDzRelEffMs();
    // Steering speed scaling: the applied scale, the base actually in use, which source that
    // base came from, and any live bench override — the four facts that explain the scale.
    telemetry.steer_scale = vehicleController_.getSteerScale();
    telemetry.steer_sca_base_ms = vehicleController_.getSteerScaleBaseMs();
    telemetry.steer_sca_src = (uint8_t)vehicleController_.getSteerScaleSource();
    telemetry.steer_test_speed_ms = vehicleController_.getSteerTestSpeedMs();

    // Effective engine RPM (tacho when fitted, CAN otherwise) and the tacho state — OUTSIDE
    // the CAN block: on aztec the RPM comes from the ECU tacho wire, not from CAN.
    telemetry.engine_rpm = vehicleController_.getEngineRpm();
    telemetry.rpm_source = rpmSourceName(vehicleController_.getRpmSource());
    telemetry.tacho_hz = vehicleController_.getTacho().getHz();
    telemetry.tacho_ppr = vehicleController_.getTacho().getPpr();
    telemetry.tacho_rpm = vehicleController_.getTacho().getRpm();
    {
        const TachoSensor& tacho = vehicleController_.getTacho();
        tacho.formatDiagPeriods(telemetry.tacho_periods, sizeof(telemetry.tacho_periods));
        telemetry.tacho_min_ms = tacho.getWindowMinMs();
        telemetry.tacho_max_ms = tacho.getWindowMaxMs();
        telemetry.tacho_acc = tacho.getAcceptedPerSec();
        telemetry.tacho_rej = tacho.getRejectedPerSec();
        telemetry.tacho_rej_total = tacho.getRejectedTotal();
        telemetry.tacho_hi_ms = tacho.getHighMs();
        telemetry.tacho_lo_ms = tacho.getLowMs();
        telemetry.tacho_hi_min_ms = tacho.getHighMinMs();
        telemetry.tacho_hi_max_ms = tacho.getHighMaxMs();
    }

    CANController::VehicleData vehicleData = vehicleController_.getVehicleData();
    if (vehicleData.dataValid) {
        telemetry.coolant_temp = vehicleData.coolantTemp;
        telemetry.oil_temp = vehicleData.oilTemp;
        telemetry.throttle_position = vehicleData.throttlePosition;
        telemetry.fuel_level = vehicleData.fuelLevel;
        telemetry.map_kpa = vehicleData.mapKpa;
        telemetry.intake_temp = vehicleData.intakeTemp;
        telemetry.engine_load = vehicleData.engineLoad;
        telemetry.can_status = "connected";
    } else {
        telemetry.coolant_temp = 0;
        telemetry.oil_temp = 0;
        telemetry.throttle_position = 0;
        telemetry.fuel_level = 0;
        telemetry.map_kpa = 0;
        telemetry.intake_temp = 0;
        telemetry.engine_load = 0;
        telemetry.can_status = "disconnected";
    }

    // ECU capability probe: embed results only while running or freshly completed.
    telemetry.probe = vehicleController_.getProbeResults();
    telemetry.probe_present = telemetry.probe.running ||
        (telemetry.probe.complete &&
         (millis() - telemetry.probe.completedAtMs) < PROBE_RESULT_TTL);

    // CAN sniffer: same idea, by reference (no copy of the table).
    {
        const CANController::SniffResults& sn = vehicleController_.getSniffResults();
        bool fresh = sn.running ||
            (sn.complete && (millis() - sn.completedAtMs) < SNIFF_RESULT_TTL);
        telemetry.sniff = fresh ? &sn : nullptr;
    }

    mavlink_.getRawChannels(telemetry.mav_channels);
    MavlinkInterface::LinkQuality linkQuality = mavlink_.getLinkQuality();
    telemetry.mav_cmd_rate = linkQuality.commandRate;
    telemetry.mav_link_age = linkQuality.signalAge;
    telemetry.mav_heartbeat_age = linkQuality.heartbeatAge;

    // Remote-control input state (RC_CHANNELS) — status only
    telemetry.rc_remote = (uint8_t)vehicleController_.getRcRemoteKind();
    telemetry.rc_chancount = mavlink_.getRcChancount();
    telemetry.rc_fresh = mavlink_.isRcChannelsFresh();
    telemetry.rc_rate = mavlink_.getRcRate();
    telemetry.rc_age = mavlink_.getRcAgeMs();
    {
        bool armedKnown = false;
        const bool armed = mavlink_.isAutopilotArmed(armedKnown);
        telemetry.ap_armed = armedKnown ? (armed ? 1 : 0) : -1;
    }
    {
        // Raw µs for the web card (1.6.5): order fixed by RC_TELEMETRY_CHANNEL_COUNT's comment in
        // Constants.h; a value outside the validity window (never received, 0, 65535) is sent as 0.
        static const uint8_t kRcTelemetryChannels[RC_TELEMETRY_CHANNEL_COUNT] = {
            RcChannelConfig::PULSE_GEAR, RcChannelConfig::PULSE_IGNITION,
            RcChannelConfig::PULSE_ARM, RcChannelConfig::PULSE_LIGHT,
            RcChannelConfig::LEVEL_GEAR, RcChannelConfig::LEVEL_IGNITION,
            RcChannelConfig::LEVEL_ARM_SHOWN, RcChannelConfig::LEVEL_LIGHT,
        };
        for (uint8_t i = 0; i < RC_TELEMETRY_CHANNEL_COUNT; i++) {
            const uint16_t us = mavlink_.getRcChannel(kRcTelemetryChannels[i]);
            telemetry.rc_ch[i] = rcInWindow(us) ? us : 0;
        }
    }

    telemetry.gear_switching = vehicleController_.getTransmission().needsThrottleBoost();

    RelayController::IgnitionState ignitionState = vehicleController_.getIgnitionState();
    telemetry.ignition_state = getRelayIgnitionStateName(ignitionState);
    telemetry.is_cranking = (ignitionState == RelayController::IgnitionState::CRANKING);
    telemetry.crank_dwell_ms = vehicleController_.getCrankDwellMs();
    telemetry.crank_max_ms = vehicleController_.getCrankMaxMs();
    telemetry.front_light_on = vehicleController_.getFrontLight();
    telemetry.wheel_lock_on = vehicleController_.getWheelLock();
    telemetry.wheel_lock_fitted = vehicleController_.isWheelLockFitted();
    telemetry.relay_test = vehicleController_.getRelayTestBits();
    telemetry.washer_fitted = vehicleController_.isWasherFitted();
    telemetry.washer_on = vehicleController_.isWasherOn();
    telemetry.washer_left_ms = vehicleController_.getWasherRemainingMs();
    telemetry.washer_pulse_ms = vehicleController_.getWasherPulseMs();

    // 12 V battery (X10 / GPIO9 sense) — the "ECU voltage" source, ALWAYS (not gated on CAN:
    // the MT05 ECU never answers PID 0x42). Then board I/O expander health.
    telemetry.bat_v_valid = vehicleController_.isBatteryValid();
    telemetry.bat_v_raw = vehicleController_.getBatteryRawV();
    telemetry.bat_v_cal = vehicleController_.getBatteryCal();
    telemetry.module_voltage_mv = (uint16_t)lroundf(fmaxf(0.0f, vehicleController_.getBatteryV()) * 1000.0f);
    telemetry.ecu_voltage_low = telemetry.bat_v_valid && vehicleController_.isBatteryLow();
    telemetry.io_input_fault = vehicleController_.isInputFault();
    telemetry.io_raw = vehicleController_.getInputRaw();
    telemetry.io_relay_fault = vehicleController_.isRelayFault();
    telemetry.relay_board = vehicleController_.getRelayBoardToken();
    telemetry.relay_board_addr = vehicleController_.getRelayBoardAddress();
    telemetry.relay_board_cfg = vehicleController_.getRelayBoardCfgToken();
    telemetry.relay_board_reboot = vehicleController_.isRelayBoardRebootPending();
    telemetry.relay_board_error = vehicleController_.getRelayBoardErrorToken();

    // Link recovery counters + event journal size
    telemetry.vesc_resync = vehicleController_.getSteering().getLinkStats().resync;
    telemetry.can_reinit = vehicleController_.getCanReinitCount();
    {
        const CANController::DriverStats cs = vehicleController_.getCanDriverStats();
        telemetry.can_int = cs.taskRunning ? cs.intState : nullptr;
        telemetry.can_rx_drop = cs.rxDrop;
        telemetry.can_rx_ovr = cs.rxOvr;
        telemetry.can_rx_hwm = cs.rxHwm;
        telemetry.can_tx_fail = cs.txFail;
        telemetry.can_busy_max_us = cs.busyMaxUs;
    }
    telemetry.i2c_unlock = I2cBusRecovery::count();
    telemetry.journal_bytes = EventJournal::journalBytes();
    telemetry.journal_fs = EventJournal::flashWritesEnabled();

    // Aztec parking brake (X7)
    telemetry.pbrake_state = parkBrakeStateToken(vehicleController_.getParkBrakeState());
    telemetry.pbrake_remaining_ms = vehicleController_.getParkBrakeRemainingMs();
    telemetry.pbrake_thr_hold = vehicleController_.isParkBrakeHoldingThrottle();
    telemetry.pbrake_da_wait = parkBrakeDaWaitToken(vehicleController_.getParkBrakeDaWait());
    telemetry.pbrake_travel_ms = vehicleController_.getParkBrakeTravelMs();
    telemetry.pbrake_thr_pass_pct = vehicleController_.getParkBrakeThrPassPct();
    telemetry.pbrake_invert = vehicleController_.isParkBrakeInverted();

    telemetry.firmware_version = FIRMWARE_VERSION;
    telemetry.board = BOARD_NAME;
    telemetry.wifi_ssid = WebPortal::getApSsid();   // suffixed SSID, static storage
    {
        // Static AP address — formatted once, then reused (no String churn at 5 Hz).
        static char wifiIp[16] = "";
        if (wifiIp[0] == '\0') {
            const IPAddress ip = WIFI_AP_IP;
            snprintf(wifiIp, sizeof(wifiIp), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
        }
        memcpy(telemetry.wifi_ip, wifiIp, sizeof(telemetry.wifi_ip));
    }

    const TransmissionController& trans = vehicleController_.getTransmission();
    telemetry.gear_default_r = trans.getGearPosition(TransmissionController::Gear::GEAR_REVERSE);
    telemetry.gear_default_n = trans.getGearPosition(TransmissionController::Gear::GEAR_NEUTRAL);
    telemetry.gear_default_l = trans.getGearPosition(TransmissionController::Gear::GEAR_LOW);
    telemetry.gear_default_h = trans.getGearPosition(TransmissionController::Gear::GEAR_HIGH);

    telemetry.boost_target_rpm = vehicleController_.getBoostTargetRpm();
    telemetry.boost_enabled = vehicleController_.isGearBoostEnabled();

    return telemetry;
}

void TelemetryManager::broadcastToWeb(const WebPortal::Telemetry& telemetry) {
    webPortal_.broadcastTelemetry(telemetry);
}
