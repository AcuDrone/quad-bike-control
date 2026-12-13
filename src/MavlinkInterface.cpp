#include "MavlinkInterface.h"
#include "Debug.h"
#include "RcRemoteLaw.h"

// MAVLink C library (header-only). ArduPilotMega dialect (superset of common).
#include <ardupilotmega/mavlink.h>
#include <math.h>   // NAN
#include <esp_timer.h>  // esp_timer_get_time() — 64-bit monotonic µs (micros() wraps every ~71 min)

namespace {
// The six steering NAMED_VALUE_FLOAT names, as compile-time literals. They are NEVER
// built at runtime: the wire field is exactly 10 bytes and the truncation a longer name would
// suffer is silent, so each one is checked here instead. sizeof(literal) - 1 is the length
// without the terminator; a name of exactly 10 characters is legal and goes out WITHOUT a NUL
// (the consumer must trim on length, not on NUL — documented in MAVLINK_SETUP.md).
constexpr char NV_STEER_POS[] = "STEER_POS";   // measured steering position, %
constexpr char NV_STEER_A[]   = "STEER_A";     // VESC average MOTOR current, A
constexpr char NV_VESC_V[]    = "VESC_V";      // VESC input voltage (24 V VESC supply, 7s LiFePO4 on aztec), V
constexpr char NV_VESC_TEMP[] = "VESC_TEMP";   // VESC FET temperature, °C
constexpr char NV_VESC_OK[]   = "VESC_OK";     // VESC link flag, 1.0 / 0.0 — never NaN
constexpr char NV_STEER_SCA[] = "STEER_SCA";   // applied steering speed-scale, 0..1 — never NaN

static_assert(sizeof(NV_STEER_POS) - 1 <= 10, "NAMED_VALUE_FLOAT name field is 10 bytes");
static_assert(sizeof(NV_STEER_A)   - 1 <= 10, "NAMED_VALUE_FLOAT name field is 10 bytes");
static_assert(sizeof(NV_VESC_V)    - 1 <= 10, "NAMED_VALUE_FLOAT name field is 10 bytes");
static_assert(sizeof(NV_VESC_TEMP) - 1 <= 10, "NAMED_VALUE_FLOAT name field is 10 bytes");
static_assert(sizeof(NV_VESC_OK)   - 1 <= 10, "NAMED_VALUE_FLOAT name field is 10 bytes");
static_assert(sizeof(NV_STEER_SCA) - 1 <= 10, "NAMED_VALUE_FLOAT name field is 10 bytes");

// The three NAMED_VALUE_INT (252) names. A different message id from the six floats above, so
// they do not widen the NAMED_VALUE_FLOAT exception.
//   STEER_MODE — steering control mode, 0 = position, 1 = rate, 2 = blocked. Exactly 10
//                characters: goes out WITHOUT a NUL.
//   QB_CAPS    — GCS vehicle-command capabilities: mask (bits 0-15) | protocol version << 24.
//   IGN_STATE  — applied ignition state, 0 OFF, 1 ACC, 2 ON, 3 CRANKING (incl. pre-crank dwell).
constexpr char NV_STEER_MODE[] = "STEER_MODE";
constexpr char NV_QB_CAPS[]    = "QB_CAPS";
constexpr char NV_IGN_STATE[]  = "IGN_STATE";
static_assert(sizeof(NV_STEER_MODE) - 1 <= 10, "NAMED_VALUE_INT name field is 10 bytes");
static_assert(sizeof(NV_QB_CAPS)    - 1 <= 10, "NAMED_VALUE_INT name field is 10 bytes");
static_assert(sizeof(NV_IGN_STATE)  - 1 <= 10, "NAMED_VALUE_INT name field is 10 bytes");

// The vehicle-command result codes ARE the MAV_RESULT values (VehicleCommandLaw.h stays free of
// mavlink headers, so the equivalence is pinned here).
static_assert((uint8_t)VehicleCmdResult::ACCEPTED             == MAV_RESULT_ACCEPTED,             "MAV_RESULT");
static_assert((uint8_t)VehicleCmdResult::TEMPORARILY_REJECTED == MAV_RESULT_TEMPORARILY_REJECTED, "MAV_RESULT");
static_assert((uint8_t)VehicleCmdResult::DENIED               == MAV_RESULT_DENIED,               "MAV_RESULT");
static_assert((uint8_t)VehicleCmdResult::UNSUPPORTED          == MAV_RESULT_UNSUPPORTED,          "MAV_RESULT");
static_assert((uint8_t)VehicleCmdResult::FAILED               == MAV_RESULT_FAILED,               "MAV_RESULT");
static_assert(VCMD_LAW_PROTOCOL_VERSION == VCMD_PROTOCOL_VERSION, "VehicleCommandLaw.h mirror");
static_assert(VCMD_LAW_CAP_GEARS_RNL == VCMD_CAP_GEARS_RNL && VCMD_LAW_CAP_GEAR_H == VCMD_CAP_GEAR_H &&
              VCMD_LAW_CAP_IGNITION == VCMD_CAP_IGNITION && VCMD_LAW_CAP_LIGHT == VCMD_CAP_LIGHT &&
              VCMD_LAW_CAP_LOCK == VCMD_CAP_LOCK && VCMD_LAW_CAP_HANDBRAKE == VCMD_CAP_HANDBRAKE &&
              VCMD_LAW_CAP_WASHER == VCMD_CAP_WASHER,
              "VehicleCommandLaw.h mirror");
// RcRemoteLaw.h mirrors (change add-rc-channels-remote-buttons): validity window, bands, button
// threshold, confirmation counts and the chancount boundary. The bands stay contiguous and their
// outer edges are the validity window ("inside the window" ≡ "inside a band").
static_assert(RC_LAW_VALID_MIN_US == RC_CHANNEL_VALID_MIN_US && RC_LAW_VALID_MAX_US == RC_CHANNEL_VALID_MAX_US &&
              RC_GEAR_LOW_MIN == RC_CHANNEL_VALID_MIN_US && RC_GEAR_REVERSE_MAX == RC_CHANNEL_VALID_MAX_US &&
              RC_LAW_GEAR_LOW_MAX == RC_GEAR_LOW_MAX && RC_GEAR_NEUTRAL_MIN == RC_GEAR_LOW_MAX + 1 &&
              RC_LAW_GEAR_NEUTRAL_MAX == RC_GEAR_NEUTRAL_MAX && RC_GEAR_REVERSE_MIN == RC_GEAR_NEUTRAL_MAX + 1 &&
              RC_IGNITION_OFF_MIN == RC_CHANNEL_VALID_MIN_US && RC_IGNITION_ON_MAX == RC_CHANNEL_VALID_MAX_US &&
              RC_LAW_IGN_OFF_MAX == RC_IGNITION_OFF_MAX && RC_IGNITION_ACC_MIN == RC_IGNITION_OFF_MAX + 1 &&
              RC_LAW_IGN_ACC_MAX == RC_IGNITION_ACC_MAX && RC_IGNITION_ON_MIN == RC_IGNITION_ACC_MAX + 1 &&
              RC_LAW_LIGHT_THRESHOLD == RC_FRONT_LIGHT_THRESHOLD,
              "RcRemoteLaw.h RC bands mirror");
static_assert(RC_LAW_BUTTON_THRESHOLD_US == RC_BUTTON_THRESHOLD_US &&
              RC_LAW_BUTTON_CONFIRM == RC_BUTTON_CONFIRM_SAMPLES &&
              RC_LAW_SWITCH_CONFIRM == RC_SWITCH_CONFIRM_SAMPLES &&
              RC_LAW_LEVEL_MIN_CHANCOUNT == RC_REMOTE_LEVEL_MIN_CHANCOUNT,
              "RcRemoteLaw.h remote constants mirror");
static_assert(RC_REMOTE_LEVEL_MIN_CHANCOUNT >= 2 && RC_BUTTON_CONFIRM_SAMPLES >= 1 && RC_SWITCH_CONFIRM_SAMPLES >= 1,
              "RC remote constants out of range");
static_assert(RcChannelConfig::PULSE_GEAR >= 1 && RcChannelConfig::PULSE_LIGHT <= 18 &&
              RcChannelConfig::LEVEL_GEAR >= 1 && RcChannelConfig::LEVEL_LIGHT <= 18,
              "RC_CHANNELS carries chan1..chan18");
// AutopilotCommandLaw.h mirrors
static_assert(AP_LAW_ACK_TIMEOUT_MS == MAVLINK_AP_CMD_ACK_TIMEOUT_MS && AP_LAW_MAX_ATTEMPTS == MAVLINK_AP_CMD_MAX_ATTEMPTS &&
              AP_LAW_IN_PROGRESS_MAX_MS == MAVLINK_AP_CMD_IN_PROGRESS_MAX_MS &&
              AP_LAW_OWN_SYSID == MAVLINK_SYSTEM_ID && AP_LAW_OWN_COMPID == MAVLINK_COMPONENT_ID,
              "AutopilotCommandLaw.h mirror");
static_assert(AP_LAW_MAV_RESULT_ACCEPTED == MAV_RESULT_ACCEPTED &&
              AP_LAW_MAV_RESULT_TEMPORARILY_REJECTED == MAV_RESULT_TEMPORARILY_REJECTED &&
              AP_LAW_MAV_RESULT_DENIED == MAV_RESULT_DENIED && AP_LAW_MAV_RESULT_UNSUPPORTED == MAV_RESULT_UNSUPPORTED &&
              AP_LAW_MAV_RESULT_FAILED == MAV_RESULT_FAILED && AP_LAW_MAV_RESULT_IN_PROGRESS == MAV_RESULT_IN_PROGRESS &&
              AP_LAW_MAV_RESULT_CANCELLED == MAV_RESULT_CANCELLED,
              "AutopilotCommandLaw.h MAV_RESULT mirror");
static_assert(firmwareVersionCode(FIRMWARE_VERSION) > 0, "FIRMWARE_VERSION must be major.minor.patch");

const char* vcmdResultName(uint8_t r) {
    switch (r) {
        case MAV_RESULT_ACCEPTED:             return "ACCEPTED";
        case MAV_RESULT_TEMPORARILY_REJECTED: return "TEMP_REJECTED";
        case MAV_RESULT_DENIED:               return "DENIED";
        case MAV_RESULT_UNSUPPORTED:          return "UNSUPPORTED";
        case MAV_RESULT_FAILED:               return "FAILED";
        default:                              return "OTHER";
    }
}
}  // namespace

MavlinkInterface::MavlinkInterface()
    : serial_(nullptr),
      lastCmdTime_(0),
      totalCommands_(0),
      lastHeartbeatTime_(0),
      heartbeatSeen_(false),
      rateWindowStart_(0),
      rateWindowCount_(0),
      lastCmdRate_(0.0f),
      lastOdomTimeUs_(0),
      lastOdomDtMs_(0),
      odomTxCount_(0),
      targetSystem_(0),
      targetComponent_(0),
      targetKnown_(false),
      lastStreamRequestTime_(0),
      targetLearnedMs_(0),
      baseMode_(0),
      customMode_(0),
      modeReceived_(false),
      modeRxMs_(0),
      lastHeartbeatTx_(0),
      lastReportTx_(0),
      lastSteerSlowTx_(0),
      lastStatustextTx_(0),
      tripResetPending_(false),
      lastSteerModeTx_(0xFF),
      lastSteerModeAnnounced_(0xFF),
      govWarnPrev_(false),
      govWarnPending_(false),
      govInfoPending_(false),
      govWarnLastTx_(0),
      brakeText_(ibTextInitial()),
      vcmdSink_(nullptr),
      vcmdCaps_(0),
      vcmdHwVersion_(0),
      lastCapsTx_(0),
      capsSentOnce_(false),
      lastIgnStateTx_(0xFF),
      rcChancount_(0),
      rcLastRxMs_(0),
      rcSampleCount_(0),
      rcRateWindowCount_(0),
      rcRate_(0.0f),
      apArmResultPending_(false),
      lastFailsafe_(false),
      stateInitialized_(false) {
    for (uint8_t i = 0; i < 16; i++) {
        channels_[i] = RC_US_CENTER;
    }
    for (uint8_t i = 0; i < 18; i++) {
        rcChannels_[i] = 0;   // 0 = absent (never received)
    }
    lastGear_[0] = '\0';
    lastIgnition_[0] = '\0';

    // The subscription table. Built here rather than as a file-scope constant because each
    // entry carries mutable state (value / receipt time / poll timestamp) beside its constants.
    params_[PARAM_IDX_SPEED_MAX]    = { MAVLINK_PARAM_SPEED_MAX_ID,
                                        MAVLINK_PARAM_SPEED_MAX_MS,    NAN, 0, 0 };
    params_[PARAM_IDX_SPD_SCA_BASE] = { MAVLINK_PARAM_SPD_SCA_BASE_ID,
                                        MAVLINK_PARAM_SPD_SCA_BASE_MAX, NAN, 0, 0 };
}

bool MavlinkInterface::begin(uint8_t rxPin, uint8_t txPin, uint8_t uartNum, uint32_t baud) {
    // UART0 (GPIO43/44) is reserved (no function); UART2 is the steering VESC (X6)
    // on both vehicles; the console is USB-CDC. MAVLink lives on UART1 (X9).
    if (uartNum == UART_NUM_1) {
        serial_ = &Serial1;
    } else {
        Debug::printlnFeature(DebugFeature::MAVLINK,
            "[MAV] ERROR: Invalid UART number (only UART1 is available for MAVLink)");
        return false;
    }

    // Non-inverted, 8N1, RX + TX
    serial_->begin(baud, SERIAL_8N1, rxPin, txPin);

    // Force MAVLink 2 on the outbound channel
    mavlink_status_t* chan = mavlink_get_channel_status(MAVLINK_COMM_0);
    if (chan) {
        chan->flags &= ~MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
    }

    uint32_t now = millis();
    lastCmdTime_ = 0;          // no command yet → signal invalid until first frame
    lastHeartbeatTime_ = 0;
    rateWindowStart_ = now;
    rateWindowCount_ = 0;
    lastOdomTimeUs_ = 0;       // no odometry baseline yet → the first send re-baselines
    // No parameter values yet → the vehicle layer does not limit at all and does not scale
    // steering from an autopilot base. The first poll of each is scheduled off targetLearnedMs_.
    for (uint8_t i = 0; i < PARAM_COUNT; i++) {
        params_[i].valueMs = NAN;
        params_[i].rxMs = 0;
        params_[i].lastRequestMs = 0;
    }
    baseMode_ = 0;             // no flight mode yet → consumers see it as unavailable
    customMode_ = 0;
    modeReceived_ = false;
    modeRxMs_ = 0;
    tripResetPending_ = false; // no inbound command yet
    lastSteerSlowTx_ = 0;      // first VESC_TEMP / VESC_OK / STEER_SCA go out on the first report()
    lastSteerModeTx_ = 0xFF;   // first STEER_MODE goes out on the first report()
    lastSteerModeAnnounced_ = 0xFF;

    Debug::printfFeature(DebugFeature::MAVLINK,
        "[MAV] Initialized on UART%d RX=%d TX=%d @ %lu baud (MAVLink2)\n",
        uartNum, rxPin, txPin, (unsigned long)baud);
    return true;
}

void MavlinkInterface::update() {
    if (!serial_) {
        return;
    }

    mavlink_message_t msg;
    mavlink_status_t status;

    // Drain the RX buffer (non-blocking)
    while (serial_->available() > 0) {
        uint8_t c = (uint8_t)serial_->read();
        if (mavlink_parse_char(MAVLINK_COMM_0, c, &msg, &status)) {
            switch (msg.msgid) {
                case MAVLINK_MSG_ID_HEARTBEAT: {
                    // Decoded now, where it used to be only timestamped: the autopilot's flight
                    // mode gates the steering speed scaling, which is correct in MANUAL only.
                    mavlink_heartbeat_t hb;
                    mavlink_msg_heartbeat_decode(&msg, &hb);
                    handleHeartbeat(msg.sysid, msg.compid, hb.base_mode, hb.custom_mode);
                    break;
                }
                case MAVLINK_MSG_ID_SERVO_OUTPUT_RAW: {
                    mavlink_servo_output_raw_t so;
                    mavlink_msg_servo_output_raw_decode(&msg, &so);
                    const uint16_t servoUs[16] = {
                        so.servo1_raw,  so.servo2_raw,  so.servo3_raw,  so.servo4_raw,
                        so.servo5_raw,  so.servo6_raw,  so.servo7_raw,  so.servo8_raw,
                        so.servo9_raw,  so.servo10_raw, so.servo11_raw, so.servo12_raw,
                        so.servo13_raw, so.servo14_raw, so.servo15_raw, so.servo16_raw
                    };
                    handleServoOutputRaw(servoUs);
                    break;
                }
                case MAVLINK_MSG_ID_RC_CHANNELS: {
                    // Remote buttons / switches only (design D1). Stored RAW: no clampUs().
                    mavlink_rc_channels_t rc;
                    mavlink_msg_rc_channels_decode(&msg, &rc);
                    const uint16_t chanUs[18] = {
                        rc.chan1_raw,  rc.chan2_raw,  rc.chan3_raw,  rc.chan4_raw,
                        rc.chan5_raw,  rc.chan6_raw,  rc.chan7_raw,  rc.chan8_raw,
                        rc.chan9_raw,  rc.chan10_raw, rc.chan11_raw, rc.chan12_raw,
                        rc.chan13_raw, rc.chan14_raw, rc.chan15_raw, rc.chan16_raw,
                        rc.chan17_raw, rc.chan18_raw
                    };
                    handleRcChannels(msg.sysid, msg.compid, chanUs, rc.chancount);
                    break;
                }
                case MAVLINK_MSG_ID_PARAM_VALUE: {
                    mavlink_param_value_t pv;
                    mavlink_msg_param_value_decode(&msg, &pv);
                    handleParamValue(msg.sysid, msg.compid, pv.param_id, pv.param_value);
                    break;
                }
                case MAVLINK_MSG_ID_COMMAND_LONG: {
                    mavlink_command_long_t cl;
                    mavlink_msg_command_long_decode(&msg, &cl);
                    handleCommandLong(msg.sysid, msg.compid, cl.target_system,
                                      cl.target_component, cl.command, cl.param1, cl.param2);
                    break;
                }
                case MAVLINK_MSG_ID_COMMAND_ACK: {
                    mavlink_command_ack_t ack;
                    mavlink_msg_command_ack_decode(&msg, &ack);
                    if (ack.command == MAV_CMD_SET_MESSAGE_INTERVAL) {
                        const char* r =
                            (ack.result == MAV_RESULT_ACCEPTED) ? "ACCEPTED" :
                            (ack.result == MAV_RESULT_TEMPORARILY_REJECTED) ? "TEMP_REJECTED" :
                            (ack.result == MAV_RESULT_DENIED) ? "DENIED" :
                            (ack.result == MAV_RESULT_UNSUPPORTED) ? "UNSUPPORTED" :
                            (ack.result == MAV_RESULT_FAILED) ? "FAILED" : "OTHER";
                        Debug::printfFeature(DebugFeature::MAVLINK,
                            "[MAV] SET_MESSAGE_INTERVAL ack: %s (%u)\n", r, ack.result);
                    }
                    // The outstanding arm / disarm request (design D6): sender = the learned
                    // autopilot, command and target checked by the tracker.
                    if (targetKnown_ &&
                        apCmd_.onAck(msg.sysid == targetSystem_ && msg.compid == targetComponent_,
                                     ack.command, ack.target_system, ack.target_component,
                                     ack.result, millis()) == ApCmdStep::DONE) {
                        onApCmdDone();
                    }
                    break;
                }
                default:
                    break;
            }
        }
    }

    uint32_t now = millis();

    // Request — and periodically re-request — the two inbound streams until both flow at a
    // healthy rate. The one-shot request can be lost or rejected at boot; re-requesting also
    // recovers after an autopilot reboot. SERVO_OUTPUT_RAW (commands) and RC_CHANNELS (remote
    // buttons / switches) are the only inbound STREAMS: the outbound odometry is body-frame and
    // needs no yaw. (The SPEED_MAX parameter below is polled per-value, not streamed.) A port that
    // never delivers RC_CHANNELS makes this repeat every MAVLINK_STREAM_REREQUEST_MS — accepted
    // (two short frames), and visible in the log line.
    if (targetKnown_ && isLinkUp() &&
        (lastCmdRate_ < MAVLINK_STREAM_MIN_RATE_HZ || rcRate_ < RC_CHANNELS_MIN_RATE_HZ) &&
        (lastStreamRequestTime_ == 0 || now - lastStreamRequestTime_ >= MAVLINK_STREAM_REREQUEST_MS)) {
        requestCommandStreams();
        lastStreamRequestTime_ = now;
    }

    // Outstanding arm / disarm: resend on no ACK, end on the attempt limit or a link loss.
    {
        const ApCmdStep st = apCmd_.tick(now, isLinkUp());
        if (st == ApCmdStep::RESEND) {
            sendArmDisarm();
        } else if (st == ApCmdStep::DONE) {
            onApCmdDone();
        }
    }

    // Poll the subscribed autopilot parameters (SPEED_MAX, MOT_SPD_SCA_BASE). The poll NEVER
    // stops once a value has been received — it IS the change detector. ArduPilot does broadcast
    // a PARAM_VALUE after a PARAM_SET, but whether that broadcast reaches a peripheral component
    // depends on the firmware version and the routing between ports, so the unsolicited path
    // (handled in the RX switch) is treated as an optimisation and this poll as the guarantee.
    // Two 20-byte requests every 5 s are negligible beside the 25 Hz command stream on the same
    // 115200 link.
    //
    // At most ONE request leaves per loop iteration (the break). That is the stagger: two
    // PARAM_REQUEST_READ frames due in the same millisecond would contend for the same window on
    // the 115200 link, and at the ≥ 25 Hz loop rate the second one follows within 40 ms anyway.
    if (targetKnown_ && isLinkUp()) {
        for (uint8_t i = 0; i < PARAM_COUNT; i++) {
            if (params_[i].lastRequestMs == 0
                    ? (now - targetLearnedMs_) >= MAVLINK_PARAM_FIRST_DELAY_MS
                    : (now - params_[i].lastRequestMs) >= MAVLINK_PARAM_POLL_MS) {
                requestParam(i);
                params_[i].lastRequestMs = now;
                break;
            }
        }
    }

    // Rolling command-rate and RC_CHANNELS-rate estimates (same 1 s window)
    if (now - rateWindowStart_ >= 1000) {
        float windowMs = (float)(now - rateWindowStart_);
        lastCmdRate_ = (float)rateWindowCount_ * 1000.0f / windowMs;
        rcRate_ = (float)rcRateWindowCount_ * 1000.0f / windowMs;
        rateWindowStart_ = now;
        rateWindowCount_ = 0;
        rcRateWindowCount_ = 0;
    }

    // Periodic link log
    static uint32_t lastLog = 0;
    if (now - lastLog >= 1000) {
        lastLog = now;
        Debug::printfFeature(DebugFeature::MAVLINK,
            "[MAV] cmds:%lu rate:%.1fHz age:%lums valid:%s hbAge:%lums link:%s\n",
            (unsigned long)totalCommands_, lastCmdRate_, (unsigned long)getSignalAge(),
            isSignalValid() ? "Y" : "N",
            (unsigned long)(heartbeatSeen_ ? now - lastHeartbeatTime_ : 0),
            isLinkUp() ? "Y" : "N");
        // Decoded command channels (µs) — steering / throttle-brake from SERVO_OUTPUT_RAW — and
        // the RAW remote channels from RC_CHANNELS (chancount, freshness, CH3-6 pulse remote,
        // CH9 / 10 / 12 level remote; 0 / 65535 = absent).
        Debug::printfFeature(DebugFeature::MAVLINK,
            "[MAV] ch S:%u T:%u rc n=%u fresh=%s rate:%.1fHz 3:%u 4:%u 5:%u 6:%u 9:%u 10:%u 12:%u\n",
            getChannel(ServoChannelConfig::STEERING),
            getChannel(ServoChannelConfig::THROTTLE),
            (unsigned)rcChancount_, isRcChannelsFresh() ? "Y" : "N", rcRate_,
            getRcChannel(RcChannelConfig::PULSE_GEAR), getRcChannel(RcChannelConfig::PULSE_IGNITION),
            getRcChannel(RcChannelConfig::PULSE_ARM), getRcChannel(RcChannelConfig::PULSE_LIGHT),
            getRcChannel(RcChannelConfig::LEVEL_GEAR), getRcChannel(RcChannelConfig::LEVEL_IGNITION),
            getRcChannel(RcChannelConfig::LEVEL_LIGHT));
        // Wheel-odometry health: the TX count and the last integration interval. A frozen
        // viso count means a gate is closed (link, speed validity, or rolling in
        // neutral/unknown); a dt far from MAVLINK_REPORT_TX_MS means the baseline keeps
        // being re-established, i.e. a gate is flapping.
        // spdmax/scabase + age/valid make BOTH parameter subscriptions diagnosable on serial
        // alone: "nan" = never received, a sawtooth age 0→MAVLINK_PARAM_POLL_MS = the poll is
        // answered, and valid:N with a real value = stale or link down (the vehicle layer stops
        // limiting / stops scaling). mode is the autopilot's custom_mode with its availability
        // flag, so "not scaling because the autopilot is not in MANUAL" (Rover MANUAL = 0) is
        // distinguishable from "not scaling because there is no base" without a ground station.
        Debug::printfFeature(DebugFeature::MAVLINK,
            "[MAV] viso:%lu dt:%lums spdmax:%.2fm/s age:%lums valid:%s "
            "scabase:%.2fm/s age:%lums valid:%s mode:%lu/%s\n",
            (unsigned long)odomTxCount_, (unsigned long)lastOdomDtMs_,
            params_[PARAM_IDX_SPEED_MAX].valueMs, (unsigned long)getSpeedMaxAgeMs(),
            hasSpeedMaxParam() ? "Y" : "N",
            params_[PARAM_IDX_SPD_SCA_BASE].valueMs, (unsigned long)getSpdScaBaseAgeMs(),
            hasSpdScaBaseParam() ? "Y" : "N",
            (unsigned long)customMode_, hasAutopilotMode() ? "Y" : "N");
    }
}

void MavlinkInterface::handleHeartbeat(uint8_t sysid, uint8_t compid,
                                       uint8_t baseMode, uint32_t customMode) {
    // Accept the autopilot's heartbeat as the command target.
    if (compid == MAV_COMP_ID_AUTOPILOT1) {
        if (!targetKnown_) {
            targetSystem_ = sysid;
            targetComponent_ = compid;
            targetKnown_ = true;
            targetLearnedMs_ = millis();   // schedules the first parameter requests
            Debug::printfFeature(DebugFeature::MAVLINK,
                "[MAV] Autopilot learned: sys=%u comp=%u\n", sysid, compid);
        }
        lastHeartbeatTime_ = millis();
        heartbeatSeen_ = true;

        // The flight mode is stored for the LEARNED autopilot ONLY — not for every heartbeat
        // that happens to carry MAV_COMP_ID_AUTOPILOT1. A ground station or any other component
        // sharing the wire must not be able to make this vehicle believe it is in another mode.
        if (sysid == targetSystem_ && compid == targetComponent_) {
            baseMode_ = baseMode;
            customMode_ = customMode;
            modeReceived_ = true;
            modeRxMs_ = lastHeartbeatTime_;
        }
    }
}

bool MavlinkInterface::hasAutopilotMode() const {
    // Received since begin() AND the link is up. There is no separate staleness gate: the
    // heartbeat IS the link timer, so isLinkUp() already means "a heartbeat within
    // MAVLINK_HEARTBEAT_TIMEOUT_MS", and modeRxMs_ is kept for diagnostics only.
    return modeReceived_ && isLinkUp();
}

void MavlinkInterface::handleServoOutputRaw(const uint16_t* servoUs) {
    for (uint8_t i = 0; i < 16; i++) {
        channels_[i] = clampUs(servoUs[i]);
    }
    lastCmdTime_ = millis();
    totalCommands_++;
    rateWindowCount_++;
}

void MavlinkInterface::handleRcChannels(uint8_t sysid, uint8_t compid, const uint16_t* chanUs, uint8_t chancount) {
    // Learned autopilot only (design D1): before it is learned, and from any other sender (a
    // ground station, another component), the message is dropped — values, counter and
    // freshness unchanged.
    if (!targetKnown_ || sysid != targetSystem_ || compid != targetComponent_) {
        return;
    }
    for (uint8_t i = 0; i < 18; i++) {
        rcChannels_[i] = chanUs[i];   // RAW — 0 / UINT16_MAX stay out of the validity window
    }
    rcChancount_ = chancount;
    rcLastRxMs_ = millis();
    rcSampleCount_++;
    rcRateWindowCount_++;
}

uint16_t MavlinkInterface::getRcChannel(uint8_t channel) const {
    if (channel < 1 || channel > 18) {
        return 0;
    }
    return rcChannels_[channel - 1];
}

bool MavlinkInterface::isRcChannelsFresh() const {
    if (rcSampleCount_ == 0) {
        return false;
    }
    return (millis() - rcLastRxMs_) < RC_CHANNELS_TIMEOUT_MS;
}

uint32_t MavlinkInterface::getRcAgeMs() const {
    if (rcSampleCount_ == 0) {
        return RC_CHANNELS_TIMEOUT_MS;   // never received: treat as stale (like getSignalAge())
    }
    return millis() - rcLastRxMs_;
}

bool MavlinkInterface::isAutopilotArmed(bool& known) const {
    known = hasAutopilotMode();
    return known && (baseMode_ & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
}

bool MavlinkInterface::requestArmDisarm(bool arm) {
    if (!serial_ || !targetKnown_ || !isLinkUp()) {
        Debug::printfFeature(DebugFeature::MAVLINK, "[MAV] ARM_DISARM %s refused: no autopilot\n",
                             arm ? "arm" : "disarm");
        return false;
    }
    if (!apCmd_.start(MAV_CMD_COMPONENT_ARM_DISARM, arm ? 1 : 0, millis())) {
        Debug::printfFeature(DebugFeature::MAVLINK, "[MAV] ARM_DISARM %s refused: busy\n",
                             arm ? "arm" : "disarm");
        return false;
    }
    sendArmDisarm();
    return true;
}

void MavlinkInterface::sendArmDisarm() {
    if (!serial_ || !apCmd_.busy()) {
        return;
    }
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    // param1 1 = arm, 0 = disarm; param2 0 — the force magic (21196) is NEVER sent: the
    // autopilot's own arming checks decide. confirmation 0 on the first send, +1 per retry.
    mavlink_msg_command_long_pack(
        MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &msg,
        targetSystem_, targetComponent_,
        MAV_CMD_COMPONENT_ARM_DISARM, apCmd_.confirmation(),
        apCmd_.token ? 1.0f : 0.0f,   // param1
        0.0f,                         // param2: no force
        0, 0, 0, 0, 0);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    serial_->write(buf, len);
    Debug::printfFeature(DebugFeature::MAVLINK, "[MAV] ARM_DISARM %s sent (try %u, confirmation %u) to %u/%u\n",
                         apCmd_.token ? "arm" : "disarm", (unsigned)apCmd_.sends,
                         (unsigned)apCmd_.confirmation(), (unsigned)targetSystem_, (unsigned)targetComponent_);
}

void MavlinkInterface::onApCmdDone() {
    const ApCmdOutcome& o = apCmd_.outcome();
    Debug::printfFeature(DebugFeature::MAVLINK, "[MAV] ARM_DISARM %s -> %s tries=%u\n",
                         o.token ? "arm" : "disarm", apCmdResultName(o.result), (unsigned)o.tries);
    apArmResultPending_ = true;
}

bool MavlinkInterface::consumeArmResult(ApCmdOutcome& out) {
    if (!apArmResultPending_) {
        return false;
    }
    apArmResultPending_ = false;
    out = apCmd_.outcome();
    return true;
}

void MavlinkInterface::requestCommandStreams() {
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t len;

    // 1) Legacy REQUEST_DATA_STREAM — sets the rate of the whole RC_CHANNELS
    //    stream group (which contains SERVO_OUTPUT_RAW and RC_CHANNELS). Honored by ArduPilot
    //    on ports where SET_MESSAGE_INTERVAL is denied (e.g. SERIAL4/TELEM4).
    mavlink_msg_request_data_stream_pack(
        MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &msg,
        targetSystem_, targetComponent_,
        MAV_DATA_STREAM_RC_CHANNELS,            // stream group containing SERVO_OUTPUT_RAW
        MAVLINK_SERVO_OUTPUT_RATE_HZ,           // requested rate (Hz)
        1);                                     // start
    len = mavlink_msg_to_send_buffer(buf, &msg);
    serial_->write(buf, len);

    // 2) Modern SET_MESSAGE_INTERVAL — kept for autopilots/ports that honor it.
    const float intervalUs = 1000000.0f / (float)MAVLINK_SERVO_OUTPUT_RATE_HZ;
    mavlink_msg_command_long_pack(
        MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &msg,
        targetSystem_, targetComponent_,
        MAV_CMD_SET_MESSAGE_INTERVAL, 0,
        (float)MAVLINK_MSG_ID_SERVO_OUTPUT_RAW,  // param1: message id
        intervalUs,                              // param2: interval (µs)
        0, 0, 0, 0, 0);
    len = mavlink_msg_to_send_buffer(buf, &msg);
    serial_->write(buf, len);

    // 3) SET_MESSAGE_INTERVAL for RC_CHANNELS (#65) — the remote buttons / switches.
    const float rcIntervalUs = 1000000.0f / (float)MAVLINK_RC_CHANNELS_RATE_HZ;
    mavlink_msg_command_long_pack(
        MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &msg,
        targetSystem_, targetComponent_,
        MAV_CMD_SET_MESSAGE_INTERVAL, 0,
        (float)MAVLINK_MSG_ID_RC_CHANNELS,       // param1: message id
        rcIntervalUs,                            // param2: interval (µs)
        0, 0, 0, 0, 0);
    len = mavlink_msg_to_send_buffer(buf, &msg);
    serial_->write(buf, len);

    Debug::printfFeature(DebugFeature::MAVLINK,
        "[MAV] Requested SERVO_OUTPUT_RAW @ %d Hz + RC_CHANNELS @ %d Hz (REQUEST_DATA_STREAM + SET_MESSAGE_INTERVAL); "
        "servo %.1f Hz, rc %.1f Hz\n",
        MAVLINK_SERVO_OUTPUT_RATE_HZ, MAVLINK_RC_CHANNELS_RATE_HZ, lastCmdRate_, rcRate_);
}

// ============================================================================
// AUTOPILOT PARAMETER SUBSCRIPTION (SPEED_MAX, MOT_SPD_SCA_BASE) — READ-ONLY
// ============================================================================
//
// ONE mechanism for both parameters: one poll, one PARAM_VALUE handler, one sender filter, one
// param_id termination fix and one set of value-hygiene rules. Each table entry keeps its own
// value, receipt time, poll timestamp and upper bound — nothing else differs between them.
// A second, parallel copy of this code is exactly how one of the two ends up missing a fix.

void MavlinkInterface::requestParam(uint8_t index) {
    if (index >= PARAM_COUNT || !serial_) {
        return;
    }
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];

    // param_index = -1 means "look the parameter up by name" — the index is not stable
    // across firmware builds and must never be hard-coded.
    mavlink_msg_param_request_read_pack(
        MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &msg,
        targetSystem_, targetComponent_,
        params_[index].id,
        -1);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    serial_->write(buf, len);
}

void MavlinkInterface::handleParamValue(uint8_t sysid, uint8_t compid,
                                        const char* paramId, float value) {
    // Only the LEARNED autopilot may move this vehicle's speed ceiling or its steering-scale
    // base. A ground station on the same wire (typically sysid 255) must not be able to, and
    // neither may any other component.
    if (!targetKnown_ || sysid != targetSystem_ || compid != targetComponent_) {
        return;
    }

    // param_id is a 16-byte field that MAVLink does NOT NUL-terminate when the name fills it.
    // Copy into a 17-byte buffer and terminate before any string comparison.
    char id[17];
    memcpy(id, paramId, 16);
    id[16] = '\0';

    uint8_t index = PARAM_COUNT;
    for (uint8_t i = 0; i < PARAM_COUNT; i++) {
        if (strcmp(id, params_[i].id) == 0) {
            index = i;
            break;
        }
    }
    if (index >= PARAM_COUNT) {
        return;   // not one of ours
    }
    SubscribedParam& p = params_[index];

    // Reject anything that is not a usable speed, and leave the previous value AND its timestamp
    // standing: one corrupt frame must not invalidate a good subscription. NaN matters most — for
    // SPEED_MAX it makes every "speed <= limit" comparison false, which would pin the throttle
    // ceiling at the floor.
    if (isnan(value) || isinf(value) || value < 0.0f || value > p.maxMs) {
        Debug::printfFeature(DebugFeature::MAVLINK,
            "[MAV] %s rejected: %.3f (expect 0..%.1f m/s)\n", p.id, value, p.maxMs);
        return;
    }

    bool changed = isnan(p.valueMs) || fabsf(value - p.valueMs) > MAVLINK_PARAM_EPSILON_MS;
    p.valueMs = value;
    p.rxMs = millis();

    // Log on change only — a 5 s poll of an unchanged parameter would otherwise fill the console.
    if (changed) {
        Debug::printfFeature(DebugFeature::MAVLINK,
            "[MAV] %s = %.2f m/s (%.1f km/h)%s\n",
            p.id, value, value * MS_TO_KMH,
            (value <= 0.0f)
                ? ((index == PARAM_IDX_SPEED_MAX)
                       ? " — 0 means \"no limit\", the limiter does nothing"
                       : " — 0 means \"no scaling\" from this source")
                : "");
    }
}

bool MavlinkInterface::hasParam(uint8_t index) const {
    if (index >= PARAM_COUNT) {
        return false;
    }
    const SubscribedParam& p = params_[index];
    if (isnan(p.valueMs) || p.valueMs <= 0.0f) {
        return false;   // never received, or the "no limit" / "no scaling" zero
    }
    if (!isLinkUp()) {
        return false;   // cable out / autopilot down — fall back within the heartbeat timeout
    }
    return (millis() - p.rxMs) < MAVLINK_PARAM_STALE_MS;
}

float MavlinkInterface::getParamMs(uint8_t index) const {
    if (index >= PARAM_COUNT || isnan(params_[index].valueMs)) {
        return 0.0f;
    }
    return params_[index].valueMs;
}

uint32_t MavlinkInterface::getParamAgeMs(uint8_t index) const {
    if (index >= PARAM_COUNT || params_[index].rxMs == 0) {
        return MAVLINK_PARAM_STALE_MS;   // never received — treat as fully stale
    }
    return millis() - params_[index].rxMs;
}

bool MavlinkInterface::hasSpeedMaxParam() const { return hasParam(PARAM_IDX_SPEED_MAX); }
float MavlinkInterface::getSpeedMaxMs() const { return getParamMs(PARAM_IDX_SPEED_MAX); }
uint32_t MavlinkInterface::getSpeedMaxAgeMs() const { return getParamAgeMs(PARAM_IDX_SPEED_MAX); }

bool MavlinkInterface::hasSpdScaBaseParam() const { return hasParam(PARAM_IDX_SPD_SCA_BASE); }
float MavlinkInterface::getSpdScaBaseMs() const { return getParamMs(PARAM_IDX_SPD_SCA_BASE); }
uint32_t MavlinkInterface::getSpdScaBaseAgeMs() const { return getParamAgeMs(PARAM_IDX_SPD_SCA_BASE); }

// ============================================================================
// INBOUND COMMANDS (COMMAND_LONG)
// ============================================================================

void MavlinkInterface::handleCommandLong(uint8_t sysid, uint8_t compid,
                                        uint8_t targetSys, uint8_t targetComp,
                                        uint16_t command, float param1, float param2) {
    // STRICT addressing. This component deliberately shares the autopilot's system id and is
    // distinguished only by MAVLINK_COMPONENT_ID, so anything not addressed EXACTLY here is
    // dropped silently — no ACK and no log. A broadcast (target_component == 0) in particular
    // must never be answered: doing so would put a second COMMAND_ACK on the wire for every
    // command the GCS sends to the Pixhawk and confuse Mission Planner's confirmation logic.
    if (targetSys != MAVLINK_SYSTEM_ID || targetComp != MAVLINK_COMPONENT_ID) {
        return;
    }

    uint8_t result;
    uint8_t progress = 0;
    int32_t resultParam2 = 0;
    if (command == MAV_CMD_USER_1) {
        // The magic param1 exists so a stray, replayed or mis-scripted MAV_CMD_USER_1 cannot
        // silently destroy the operator's trip reading. Compared with a tolerance, never with
        // == (house rule); NaN fails this comparison and is therefore denied, which is correct.
        if (fabsf(param1 - MAVLINK_CMD_TRIP_RESET_MAGIC) <= MAVLINK_CMD_PARAM_EPSILON) {
            // ACCEPTED means "accepted for execution": the vehicle layer performs the zeroing
            // and the NVS write on its next iteration (< 40 ms at the ≥ 25 Hz loop rate).
            tripResetPending_ = true;
            result = MAV_RESULT_ACCEPTED;
            Debug::printfFeature(DebugFeature::MAVLINK,
                "[MAV] TRIP reset accepted from %u/%u\n", (unsigned)sysid, (unsigned)compid);
        } else {
            result = MAV_RESULT_DENIED;
            Debug::printfFeature(DebugFeature::MAVLINK,
                "[MAV] TRIP reset DENIED (param1=%.2f) from %u/%u\n",
                param1, (unsigned)sysid, (unsigned)compid);
        }
    } else if (command == MAV_CMD_USER_2) {
        handleVehicleCommand(sysid, compid, param1, param2, result, progress, resultParam2);
    } else {
        result = MAV_RESULT_UNSUPPORTED;
        Debug::printfFeature(DebugFeature::MAVLINK,
            "[MAV] command %u UNSUPPORTED from %u/%u\n",
            (unsigned)command, (unsigned)sysid, (unsigned)compid);
    }

    sendCommandAck(command, result, progress, resultParam2, sysid, compid);
}

void MavlinkInterface::handleVehicleCommand(uint8_t sysid, uint8_t compid, float param1, float param2,
                                            uint8_t& result, uint8_t& progress, int32_t& resultParam2) {
    progress = 0;
    resultParam2 = 0;
    uint8_t reason = 0;

    if (vcmdSink_ == nullptr) {
        // Not registered: the pre-1.5.30 answer, so a client shows nothing new.
        result = MAV_RESULT_UNSUPPORTED;
    } else {
        const VehicleCmdDecoded d = vehicleCmdDecode(param1, param2, vcmdCaps_);
        switch (d.kind) {
            case VehicleCmdDecodeKind::UNSUPPORTED:
                result = MAV_RESULT_UNSUPPORTED;
                break;
            case VehicleCmdDecodeKind::DENIED:
                result = MAV_RESULT_DENIED;
                break;
            case VehicleCmdDecodeKind::QUERY:
                // Answered here; no vehicle state changes. The caps mask is the current one
                // (bit6 follows the washer fitted switch, setVehicleCapsMask()).
                result = MAV_RESULT_ACCEPTED;
                if (d.value == VCMD_QUERY_CAPS) {
                    resultParam2 = (int32_t)vcmdCaps_;
                    progress = VCMD_PROTOCOL_VERSION;
                } else if (d.value == VCMD_QUERY_FW) {
                    resultParam2 = firmwareVersionCode(FIRMWARE_VERSION);
                } else {
                    resultParam2 = vcmdHwVersion_;
                }
                break;
            case VehicleCmdDecodeKind::FUNCTION:
            default: {
                const VehicleCmdOutcome o = vcmdSink_->executeVehicleCommand(d.fn, d.value);
                result = (uint8_t)o.result;
                if (o.result == VehicleCmdResult::TEMPORARILY_REJECTED) {
                    reason = o.reason;
                    resultParam2 = o.reason;
                }
                break;
            }
        }
    }

    Debug::printfFeature(DebugFeature::MAVLINK,
        "[MAV] USER_2 fn=%.2f val=%.2f -> %s reason=%u p2=%ld from %u/%u\n",
        param1, param2, vcmdResultName(result), (unsigned)reason, (long)resultParam2,
        (unsigned)sysid, (unsigned)compid);
}

void MavlinkInterface::sendCommandAck(uint16_t command, uint8_t result, uint8_t progress,
                                      int32_t resultParam2, uint8_t targetSys, uint8_t targetComp) {
    // The ACK goes back to the REQUESTER (typically the ground station, 255/190), not to the
    // learned autopilot: ArduPilot forwards it on the route it already learned from this
    // component's own outbound HEARTBEAT / EFI_STATUS traffic.
    if (!serial_) {
        return;
    }
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    mavlink_msg_command_ack_pack(
        MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &msg,
        command,        // command being acknowledged
        result,         // MAV_RESULT_*
        progress,       // 0, or the control-protocol version for the caps query
        resultParam2,   // reason code / query answer / 0
        targetSys,      // target_system    <- the requester
        targetComp);    // target_component <- the requester
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    serial_->write(buf, len);
}

void MavlinkInterface::setVehicleCapsMask(uint16_t capsMask) {
    if (capsMask == vcmdCaps_) {
        return;
    }
    Debug::printfFeature(DebugFeature::MAVLINK, "[MAV] Vehicle command caps 0x%02X -> 0x%02X (QB_CAPS on the next report)\n",
                         (unsigned)vcmdCaps_, (unsigned)capsMask);
    vcmdCaps_ = capsMask;
    capsSentOnce_ = false;   // QB_CAPS goes out on the next report(); the 10 s period restarts there
}

void MavlinkInterface::setVehicleCommandSink(VehicleCommandSink* sink, uint16_t capsMask, int32_t hwVersion) {
    vcmdSink_ = sink;
    vcmdCaps_ = capsMask;
    vcmdHwVersion_ = hwVersion;
    Debug::printfFeature(DebugFeature::MAVLINK,
        "[MAV] Vehicle commands: caps 0x%02X, protocol %u, fw %ld, hw 0x%06lX\n",
        (unsigned)capsMask, (unsigned)VCMD_PROTOCOL_VERSION,
        (long)firmwareVersionCode(FIRMWARE_VERSION), (unsigned long)hwVersion);
}

bool MavlinkInterface::consumeTripResetRequest() {
    if (!tripResetPending_) {
        return false;
    }
    tripResetPending_ = false;
    return true;
}

// ============================================================================
// STATE REPORTING
// ============================================================================

void MavlinkInterface::report(const StateReport& state) {
    if (!serial_) {
        return;
    }

    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint32_t now = millis();

    // HEARTBEAT (1 Hz)
    if (now - lastHeartbeatTx_ >= MAVLINK_HEARTBEAT_TX_MS) {
        lastHeartbeatTx_ = now;
        uint8_t systemStatus = state.failsafe ? MAV_STATE_CRITICAL : MAV_STATE_ACTIVE;
        mavlink_msg_heartbeat_pack(
            MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &msg,
            MAV_TYPE_GROUND_ROVER, MAV_AUTOPILOT_INVALID,
            0 /*base_mode*/, 0 /*custom_mode*/, systemStatus);
        uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
        serial_->write(buf, len);
    }

    // All vehicle telemetry in ONE EFI_STATUS message from this component (25), so the values
    // can never override one another (unlike same-named NAMED_VALUE_FLOAT, which share a single
    // message id and collide in name-agnostic stores). Read by the QuadBike MP plugin via a
    // packet subscription. The steering VESC's six named floats below are the ONE scoped
    // exception to this rule, forced by a dialect gap rather than by preference, and they are
    // the only NAMED_VALUE_FLOAT this component ever sends — see that block for the argument.
    // The steering control mode rides a separate NAMED_VALUE_INT (252), STEER_MODE; QB_CAPS and
    // IGN_STATE are the other two NAMED_VALUE_INT names. They do not widen the float exception.
    //
    // PRINCIPLE: every value sits in the field that NAMES it, so the message is self-describing.
    // Only five fields are repurposed, and each is documented below.
    //
    //   rpm                         -> EFFECTIVE engine RPM (tacho, CAN 0x0C fallback) NaN if !rpmValid
    //   cylinder_head_temperature   -> coolant temperature (°C, PID 0x05)          NaN if !canValid
    //   intake_manifold_temperature -> intake air temperature (°C, PID 0x0F)       NaN if !canValid
    //   intake_manifold_pressure    -> manifold absolute pressure (kPa, PID 0x0B)  NaN if !canValid
    //   engine_load                 -> ECU CALCULATED load (%, PID 0x04)           NaN if !canValid
    //   throttle_position           -> MEASURED throttle (%, PID 0x11)             NaN if !canValid
    //   throttle_out                -> COMMANDED/arbitrated throttle (%)           always valid
    //   ignition_voltage            -> 12 V battery (V, X10/GPIO9 sense, calibrated) NaN if no battery
    //   fuel_consumed               -> ASSUMED gear   (repurposed)                 always valid
    //   fuel_flow                   -> PHYSICAL gear  (repurposed)                 NaN if UNKNOWN
    //   pt_compensation             -> digital-output bitmask (repurposed)         always valid
    //   barometric_pressure         -> ODOMETER (km, total, repurposed)           always valid
    //   fuel_pressure               -> TRIP (km, resettable, repurposed)          always valid
    //
    // Both gear values use the PHYSICAL SEQUENCE encoding [R, N, H, L] = [-1, 0, 1, 2].
    // fuel_consumed is the controller's commanded gear: while the servo moves between two gears it
    // is their MIDPOINT (0.5 staircase), settling on the integer. fuel_flow is the opto-switch
    // measurement — never interpolated, NaN whenever the physical gear reads UNKNOWN.
    //
    // Why the fuel pair is safe to repurpose FOREVER on this vehicle: the 2026-08-14 bench probe
    // confirmed PIDs 0x2F (fuel level) and 0x5C (oil temp) are absent from this ECU's supported-PID
    // bitmaps and do not answer, so no genuine fuel quantity or flow can ever be displaced. The
    // two remaining fields naming quantities this ECU could plausibly expose later over a
    // standard Mode 01 PID (ignition_timing 0x0E, exhaust_gas_temperature 0x78) are left at zero
    // rather than repurposed; spark_dwell_time and injection_time have no such PID and carry the
    // total and trip hour meters.
    //
    // barometric_pressure and fuel_pressure pass the same permanent-absence test: this ECU has no
    // barometric/ambient-pressure sensor (the manifold pressure it DOES measure already sits in
    // intake_manifold_pressure, the field that names it) and the fuel PIDs are absent, so they
    // carry the two DISTANCE counters in km. fuel_pressure reading zero is a genuine zero trip
    // distance, even though the MAVLink definition assigns zero the meaning "unknown": reporting a
    // non-zero distance when the operator has just reset the trip is the worse lie, so the
    // sentinel the definition suggests is deliberately NOT substituted.
    //
    // CONSUMER NOTE: fuel_consumed != fuel_flow, or fuel_flow == NaN, is the NORMAL signature of a
    // gear in motion — not a fault. Only a persistent disagreement after the assumed gear settles
    // on an integer (or a persistent NaN) indicates a real gear-sensor problem. fuel_flow is also
    // the ONE field whose NaN is gear-sensor-driven rather than CAN-driven, so "everything NaN
    // means CAN is down" does not hold in reverse for it.
    //
    // BREAKING vs the pre-remap mapping: gear moved engine_load -> fuel_consumed and measured TPS
    // moved throttle_out -> throttle_position. The MP plugin must be updated in lockstep with the
    // flash (see MAVLINK_SETUP.md -> "Ground-station plugin compatibility").
    //
    // ArduPilot won't surface a peripheral's EFI in MP's native efi_* fields, but the raw packet
    // IS delivered, so the plugin's subscription receives it cleanly. The CAN-gated fields are NaN
    // while CAN data is invalid (so the plugin shows "--" instead of misleading zeros).
    if (now - lastReportTx_ >= MAVLINK_REPORT_TX_MS) {
        lastReportTx_ = now;

        // ASSUMED gear: the controller always knows what it commanded, so this is never NaN.
        float gearVal = state.gearMoving
            ? (encodeGear(state.gearFrom) + encodeGear(state.gearTo)) * 0.5f
            : encodeGear(state.gearTo);
        // PHYSICAL gear from the opto switches — NaN when they read UNKNOWN (mid-shift,
        // ambiguous pattern, or a faulted input expander). Its validity is the SENSOR's,
        // deliberately independent of CAN health.
        float physGearVal = encodeGear(state.gearPhysical, NAN);
        // Effective RPM (tacho when fitted, CAN fallback): its own gate, NOT CAN health — NaN
        // only when no source is valid. A fitted, silent tacho reports a genuine 0.
        float rpmVal = state.rpmValid ? (float)state.engineRpm  : NAN;
        float chtVal = state.canValid ? (float)state.coolantTemp : NAN;
        float iatVal = state.canValid ? (float)state.intakeTemp : NAN;
        float mapVal = state.canValid ? (float)state.mapKpa : NAN;
        float loadVal = state.canValid ? (float)state.engineLoad : NAN;
        // 12 V battery from the X10 sense (the MT05 ECU never answers PID 0x42): its own gate,
        // independent of CAN health.
        float voltVal = state.batteryValid ? state.batteryV : NAN;
        // MEASURED throttle (ECU truth) and COMMANDED throttle (arbitrated servo output) are two
        // different values and get two different fields, so a consumer can compare them directly.
        // Only the measured one can go missing; the commanded one is always known locally.
        float tpsVal = state.canValid ? (float)state.throttlePosition : NAN;
        float thrOutVal = (float)state.throttleCmdPct;
        // Digital output states packed as a bitmask (see EFI_DIGITAL_FLAG_* in Constants.h):
        // bit0 = wheel lock, bit1 = front light, bit2 = parking brake applied, bit3 = parking brake
        // applying / releasing / unknown (aztec), bit4 = headlight washer pulse running (value 0–31).
        // Always valid, never NaN. bit0 is the aztec lock (Relay_4+5+6), from RelayController::getWheelLock().
        float flagsVal = (float)state.digitalFlags;

        // One argument per line: 18 same-typed positional floats plus the uint8_t health, so a
        // mis-ordered argument compiles cleanly and only fails on the bench. Order verified against
        // .pio/libdeps/esp32-s3-devkitc-1/c_library_v2/common/mavlink_msg_efi_status.h.
        mavlink_msg_efi_status_pack(
            MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &msg,
            1,             // health (1 = present)
            0.0f,          // ecu_index
            rpmVal,        // rpm                         <- EFFECTIVE ENGINE RPM (tacho / 0x0C)
            gearVal,       // fuel_consumed               <- ASSUMED GEAR (repurposed)
            physGearVal,   // fuel_flow                   <- PHYSICAL GEAR (repurposed)
            loadVal,       // engine_load                 <- ECU CALCULATED LOAD (0x04)
            tpsVal,        // throttle_position           <- MEASURED TPS (0x11)
            state.engineHours, // spark_dwell_time        <- ENGINE HOURS (h, total)
                           // Repurposed and permanently free: spark dwell has NO standard
                           // OBD-II Mode 01 PID at all, so unlike ignition_timing (PID 0x0E),
                           // exhaust_gas_temperature (PID 0x78) and injection_time (derivable
                           // from the fuel trims) this ECU can never surface it. Always valid.
            state.odoKm,   // barometric_pressure         <- ODOMETER (km, total)
            mapVal,        // intake_manifold_pressure    <- MAP (0x0B)
            iatVal,        // intake_manifold_temperature <- INTAKE AIR TEMP (0x0F)
            chtVal,        // cylinder_head_temperature   <- COOLANT (0x05)
            0.0f,          // ignition_timing             (unused)
            state.engineTripHours, // injection_time      <- TRIP ENGINE HOURS (h, resettable)
                           // Repurposed: of the reserved fields injection time is the one with
                           // no direct OBD-II Mode 01 PID — it is only DERIVABLE from the fuel
                           // trims plus load, unlike ignition_timing (PID 0x0E) and
                           // exhaust_gas_temperature (PID 0x78), which this ECU could answer
                           // directly one day. Always valid; 0 is a GENUINE zero after a reset.

            0.0f,          // exhaust_gas_temperature     (unused)
            thrOutVal,     // throttle_out                <- COMMANDED THROTTLE
            flagsVal,      // pt_compensation             <- DIGITAL FLAGS bitmask (repurposed)
            voltVal,       // ignition_voltage            <- 12 V BATTERY (X10 sense)
            state.tripKm); // fuel_pressure               <- TRIP (km, resettable)
        uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
        serial_->write(buf, len);

        // Ground speed from the hall speed sensor, in the standard VFR_HUD field the GCS
        // already graphs for a MAV_TYPE_GROUND_ROVER (no custom NAMED_VALUE_FLOAT needed).
        // Its validity is the SENSOR's, independent of CAN health.
        //
        // groundspeed is NaN when the SENSOR reading is invalid (never pulsed since boot, or
        // latched suspicious), so a consumer can tell "no reading" from "stopped" — a zero
        // cannot express that difference, and it fails in the misleading direction: a severed
        // hall lead would read as a parked vehicle. A genuine 0.0 goes on the wire as 0.0,
        // because a measurably stopped vehicle IS a measurement. There is no > 0.0f guard: it
        // only ever kept a negative out of the field, and speedMs_ is already clamped at zero
        // by the decay path.
        //
        // throttle is UNAFFECTED by this: it is a uint16_t percent with no NaN encoding and
        // keeps its measured-with-commanded-fallback behaviour below. VISION_POSITION_DELTA is
        // untouched too — it is a FUSABLE measurement rather than a display value and already
        // goes silent on an invalid reading; feeding NaN into the EKF would be a far worse idea.
        //
        // throttle is MEASURED TPS while CAN is valid, falling back to the COMMANDED
        // (arbitrated servo) percent when it is not: the field is a uint16_t percent with no
        // NaN or "unknown" encoding, and a HUD bar frozen at 0 while the operator is holding
        // throttle misleads in the more dangerous direction. The substitution is never
        // ambiguous — EFI_STATUS.throttle_position reads NaN in this same tick exactly when the
        // fallback is in use, so a consumer can always tell measured from commanded (and the
        // value shown here then equals EFI_STATUS.throttle_out, which always carries commanded).
        // airspeed, heading, alt and climb remain zero: no source on this component.
        float groundSpeedMs = state.speedValid ? state.speedMs : NAN;
        uint16_t throttlePct = state.canValid ? state.throttlePosition : state.throttleCmdPct;
        mavlink_msg_vfr_hud_pack(
            MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &msg,
            0.0f,           // airspeed
            groundSpeedMs,  // groundspeed (m/s)  <- HALL SPEED SENSOR
            0,              // heading
            throttlePct,    // throttle (%)  <- MEASURED TPS, else COMMANDED
            0.0f, 0.0f);    // alt, climb
        len = mavlink_msg_to_send_buffer(buf, &msg);
        serial_->write(buf, len);

        // Steering VESC telemetry as NAMED_VALUE_FLOAT (251) — the project's ONE scoped
        // exception to the "single EFI_STATUS, every value in the field that names it" rule
        // stated above, and the reason is empirical rather than aesthetic. The two standard ESC
        // telemetry messages (ids 290 and 291) are ABSENT from the ArduPilot dialect Mission
        // Planner generates its MAVLink.dll from, so MP drops those frames before decoding
        // them: a bench run logged zero ESC frames in 50 s beside 277 EFI_STATUS.
        // A message no consumer can decode carries no telemetry, whatever its field names say.
        //
        // The collision argument that rules NAMED_VALUE_FLOAT out elsewhere does not bite here:
        // the consumer is the QuadBike MP plugin, which dispatches on the (compid, name) pair
        // and so never confuses these six with anything; and a name-agnostic store folding
        // id 251 down to one row loses nothing, because no such store consumed these values.
        // It also gives a free upgrade path: an optional Pixhawk Lua script can re-emit the
        // same names with gcs:send_named_float without any change here.
        //
        // Three names ride this 5 Hz report tick; VESC_TEMP, VESC_OK and STEER_SCA sit on their
        // own 1 Hz timer below. NaN means "this source is unhealthy", never "zero", and every name keeps
        // being sent while the VESC is silent, so "peripheral alive, VESC down" stays
        // distinguishable from "peripheral gone".
        //
        //   STEER_POS -> MEASURED steering position, PERCENT of the CALIBRATED lock-to-lock
        //                range: -100 = left lock, 0 = centre (sensor zero), +100 = right lock.
        //                NOT degrees, even though the sensor reports degrees: the autopilot
        //                sees the scale it commands. Its validity gate is the CAN steering-
        //                angle sensor's (healthy AND both limits stored), NOT the
        //                VESC's, so it stays live with the VESC unplugged and goes NaN with the
        //                VESC healthy but the steering uncalibrated. 0.0 is a REAL reading
        //                (wheels dead centre), which is exactly why "unknown" must be NaN.
        //                Completes the command-vs-actual pair against the autopilot's own
        //                SERVO_OUTPUT_RAW steering channel, as throttle_out does for throttle.
        //   STEER_A   -> VESC average MOTOR current, A — the steering load/stall diagnostic,
        //                NOT the input current drawn from the rail.
        //   VESC_V    -> VESC-measured INPUT voltage, V: the 24 V VESC supply (7s LiFePO4 on
        //                aztec) at the load. A DIFFERENT physical quantity from
        //                EFI_STATUS.ignition_voltage (the 12 V battery, measured by the board-side
        //                ADC on GPIO 9 through X10).
        //
        // The two gates are kept as separate statements, never folded together: they are
        // different sensors with different failure modes, and a reviewer must see that at a glance.
        const bool steerPosOk = state.steerSensorOk && state.steerCalibrated;
        sendNamedFloat(now, NV_STEER_POS, steerPosOk          ? state.steerPercent       : NAN);
        sendNamedFloat(now, NV_STEER_A,   state.steerDriverOk ? state.steerMotorCurrentA : NAN);
        sendNamedFloat(now, NV_VESC_V,    state.steerDriverOk ? state.steerInputVoltageV : NAN);

#if MAVLINK_VISO_ENABLED
        // The same wheel speed again, but as a FUSABLE measurement rather than a display
        // value (VFR_HUD above is display-only). Heavily gated — see the function.
        sendVisionPositionDelta(state);
#endif
    }

    // The SLOW half of the steering set, on its OWN 1 Hz timer rather than the 5 Hz
    // report tick (the lastHeartbeatTx_ pattern above): a MOSFET's thermal time constant is
    // seconds and a link flag does not need five samples a second, while the underlying data
    // refreshes at only 3.3 Hz (STEER_VESC_TELEM_MS) anyway.
    //
    //   VESC_TEMP -> VESC power-stage (FET) temperature, °C. NaN while the driver link is
    //                down: a temperature read from a dead link is not a temperature observation.
    //   VESC_OK   -> the LINK FLAG itself: 1.0 = a valid VESC reply arrived within
    //                STEER_VESC_COMM_TIMEOUT_MS, 0.0 = it did not. NEVER NaN — it is the name
    //                that TELLS a consumer why the other four went NaN, so an "unknown" here
    //                would defeat its only purpose.
    //   STEER_SCA -> the steering speed-scale the VEHICLE layer is APPLYING to autopilot
    //                steering commands, post-slew, 0..1. Not a VESC value at all — it rides
    //                this timer because the scale moves at the pace the vehicle accelerates,
    //                which 1 Hz resolves perfectly well. NEVER NaN: "not scaling" is the
    //                definite answer 1.0, and a ground station must plot it as a flat line at
    //                one rather than as a gap in the record. It is a REPORTING path only —
    //                nothing here computes or influences the scale.
    //
    // Both are sent UNCONDITIONALLY, gated by this timer alone and never by state.steerDriverOk
    // or by link state, because suppressing them would make "this component is alive and its
    // VESC is down" look identical to "this component is gone", and those need different
    // responses from the operator. (This is the deliberate opposite of the
    // VISION_POSITION_DELTA policy: that message is a FUSABLE measurement feeding the EKF, where
    // silence is the only safe degradation; these are DISPLAY values, where a positively
    // signalled "unknown" beats silence.)
    //
    // The raw VESC mc_fault_code and the boot-cumulative reply / fault counters are deliberately
    // NOT on the link: six names is the whole set. The fault code stays reachable on the web
    // portal (steer_vesc_fault) and the serial console.
    const bool steerSlowTick = (now - lastSteerSlowTx_ >= MAVLINK_STEER_SLOW_TX_MS);
    if (steerSlowTick) {
        lastSteerSlowTx_ = now;
        sendNamedFloat(now, NV_VESC_TEMP, state.steerDriverOk ? state.steerFetTempC : NAN);
        sendNamedFloat(now, NV_VESC_OK,   state.steerDriverOk ? 1.0f : 0.0f);
        // Belt and braces on "never NaN": the vehicle layer already guarantees a finite 0..1,
        // but a NaN reaching the wire here would show as a GAP in the record and read as
        // "the scale is unknown", which is a state this feature deliberately does not have.
        float sca = state.steerScale;
        if (!isfinite(sca)) {
            sca = 1.0f;
        }
        sendNamedFloat(now, NV_STEER_SCA, constrain(sca, 0.0f, 1.0f));
    }

    // STEER_MODE (NAMED_VALUE_INT 252): the steering control mode the vehicle layer selected
    // this iteration — 0 = position (sensor healthy, closed loop), 1 = rate (no sensor, the
    // stick commands a rotation rate, MANUAL only), 2 = blocked (no sensor, nothing steers
    // but web jog/nudge). On the same 1 Hz slow timer (sent just above, so the tick has
    // already decided steerSlowTick), and once immediately on every change.
    // Sent UNCONDITIONALLY, whatever the sensor / VESC / link state. Reporting only: nothing
    // here stops, interlocks or otherwise influences the steering.
    {
        uint8_t mode = state.steerMode;
        if (mode > 2) mode = 2;   // never anything but 0/1/2 on the wire
        if (steerSlowTick || mode != lastSteerModeTx_) {
            lastSteerModeTx_ = mode;
            sendNamedInt(now, NV_STEER_MODE, (int32_t)mode);
        }

        // STATUSTEXT on a mode change, through the shared MAVLINK_STATUSTEXT_MIN_MS limiter.
        // The first report only takes the baseline. A change held back by the limiter stays
        // pending and is announced with the then-current mode (STEER_MODE above already
        // carries it either way).
        if (lastSteerModeAnnounced_ == 0xFF) {
            lastSteerModeAnnounced_ = mode;
        } else if (mode != lastSteerModeAnnounced_ &&
                   (now - lastStatustextTx_ >= MAVLINK_STATUSTEXT_MIN_MS)) {
            lastStatustextTx_ = now;
            lastSteerModeAnnounced_ = mode;
            if (mode == 1) {
                sendStatusText(MAV_SEVERITY_WARNING, "Steer: RATE mode (no sensor)");
            } else if (mode == 2) {
                sendStatusText(MAV_SEVERITY_WARNING, "Steer: blocked (no sensor)");
            } else {
                sendStatusText(MAV_SEVERITY_INFO, "Steer: position mode");
            }
        }
    }

    // Speed governor STATUSTEXT (change add-speed-governor, design D11). WARNING on the rising
    // edge of the vehicle layer's no-speed flag and every GOV_NOSPEED_WARN_REPEAT_MS while it
    // holds; INFO once when it falls because the governor became ACTIVE or LOWSPEED, i.e. the
    // speed became valid in the governed conditions (not when the stick was
    // released, the switch turned off or the limit went away). Both through the shared
    // MAVLINK_STATUSTEXT_MIN_MS limiter: a message held back stays pending, never lost.
    {
        const bool warn = state.govNoSpeed;
        if (warn && !govWarnPrev_) {
            govWarnPending_ = true;
            govInfoPending_ = false;
        } else if (warn && govWarnLastTx_ != 0 && (now - govWarnLastTx_) >= GOV_NOSPEED_WARN_REPEAT_MS) {
            govWarnPending_ = true;
        } else if (!warn && govWarnPrev_) {
            const bool wasAnnounced = (govWarnLastTx_ != 0);
            govWarnPending_ = false;
            govWarnLastTx_ = 0;
            govInfoPending_ = wasAnnounced && state.govSpeedOk;
        }
        govWarnPrev_ = warn;
        if ((govWarnPending_ || govInfoPending_) &&
            (now - lastStatustextTx_ >= MAVLINK_STATUSTEXT_MIN_MS)) {
            lastStatustextTx_ = now;
            if (govWarnPending_) {
                govWarnPending_ = false;
                govWarnLastTx_ = now ? now : 1;
                sendStatusText(MAV_SEVERITY_WARNING, "Gov: NO SPEED - direct throttle");
            } else {
                govInfoPending_ = false;
                sendStatusText(MAV_SEVERITY_INFO, "Gov: speed OK - governing");
            }
        }
    }

    // Service brake STATUSTEXT (aztec iBooster, change replace-aztec-brake-with-ibooster D10):
    // WARNING on entry into LOST / FAULT, INFO "Brake: OK" on READY after an announced one. At
    // most one per IB_STATUSTEXT_MIN_MS (latest state wins, a recovery cancelling an unsent
    // warning sends nothing) and through the shared MAVLINK_STATUSTEXT_MIN_MS limiter: a text held
    // back stays pending. ASLEEP / STARTING are silent.
    {
        uint8_t code = state.brakeState;
        if (code > (uint8_t)IbState::FAULT) code = (uint8_t)IbState::ASLEEP;
        const bool sharedReady = (now - lastStatustextTx_ >= MAVLINK_STATUSTEXT_MIN_MS);
        const IbText t = ibStatustextStep(brakeText_, (IbState)code, now, sharedReady);
        if (t != IbText::NONE) {
            lastStatustextTx_ = now;
            if (t == IbText::LOST) {
                sendStatusText(MAV_SEVERITY_WARNING, "Brake: LOST (no iBooster)");
            } else if (t == IbText::FAULT) {
                sendStatusText(MAV_SEVERITY_WARNING, "Brake: FAULT (iBooster)");
            } else {
                sendStatusText(MAV_SEVERITY_INFO, "Brake: OK");
            }
        }
    }

    // QB_CAPS (NAMED_VALUE_INT 252): the GCS vehicle-command capabilities, mask (bits 0-15) |
    // control-protocol version << 24, every VCMD_CAPS_TX_MS — the safety net for a lost caps
    // query answer. Only once a vehicle-command sink is registered: without one every
    // MAV_CMD_USER_2 is UNSUPPORTED and the clients must show nothing new.
    if (vcmdSink_ != nullptr && (!capsSentOnce_ || now - lastCapsTx_ >= VCMD_CAPS_TX_MS)) {
        capsSentOnce_ = true;
        lastCapsTx_ = now;
        sendNamedInt(now, NV_QB_CAPS, qbCapsValue(vcmdCaps_, VCMD_PROTOCOL_VERSION));
    }

    // IGN_STATE (NAMED_VALUE_INT 252): the APPLIED ignition state, 0 OFF, 1 ACC, 2 ON,
    // 3 CRANKING (pre-crank dwell + starter). On the 1 Hz slow tick and once immediately on every
    // change, whatever the link or input source. Reporting only.
    {
        uint8_t ign = state.ignState;
        if (ign > 3) ign = 3;
        if (steerSlowTick || ign != lastIgnStateTx_) {
            lastIgnStateTx_ = ign;
            sendNamedInt(now, NV_IGN_STATE, (int32_t)ign);
        }
    }

    // STATUSTEXT on gear / ignition / fail-safe transitions (rate-limited).
    // Uses the current step / assumed gear (gearTo).
    const char* gear = state.gearTo ? state.gearTo : "?";
    const char* ign  = state.ignition ? state.ignition : "?";
    bool changed = !stateInitialized_ ||
                   strncmp(gear, lastGear_, sizeof(lastGear_)) != 0 ||
                   strncmp(ign, lastIgnition_, sizeof(lastIgnition_)) != 0 ||
                   state.failsafe != lastFailsafe_;

    if (changed && (now - lastStatustextTx_ >= MAVLINK_STATUSTEXT_MIN_MS)) {
        lastStatustextTx_ = now;
        char text[50];
        snprintf(text, sizeof(text), "gear=%s ign=%s%s",
                 gear, ign, state.failsafe ? " FAILSAFE" : "");
        uint8_t severity = state.failsafe ? MAV_SEVERITY_WARNING : MAV_SEVERITY_INFO;
        sendStatusText(severity, text);

        strncpy(lastGear_, gear, sizeof(lastGear_) - 1);
        lastGear_[sizeof(lastGear_) - 1] = '\0';
        strncpy(lastIgnition_, ign, sizeof(lastIgnition_) - 1);
        lastIgnition_[sizeof(lastIgnition_) - 1] = '\0';
        lastFailsafe_ = state.failsafe;
        stateInitialized_ = true;
    }
}

// Wheel speed as EKF3-fusable BODY-FRAME odometry (VISION_POSITION_DELTA, msg 11011).
//
// WHY THIS MESSAGE AND NOT VISION_SPEED_ESTIMATE: on 2026-08-21 the earth-frame velocity path was
// falsified in source and on the bench. EKF3 never STARTS aiding from extnav velocity —
// readyToUseExtNav() is position-only, and while the filter sits in constant-position mode the
// velocity observation carries EK3_NOAID_M_NSE noise and is discarded. VISION_POSITION_DELTA is
// the one MAVLink message that feeds writeBodyFrameOdom(), which readyToUseBodyOdm() accepts with
// EK3_SRC1_VELXY=6 — that is what actually moved the filter to AID_RELATIVE on the bench. Full
// citations in openspec/changes/add-extnav-velocity/design.md.
//
// The delta is measured along the vehicle's OWN longitudinal axis, so there is no rotation to do
// and no yaw to go stale: EKF3 rotates it with its own attitude. The sign still comes from the
// PHYSICAL gear (state.travelDirection) — the sensor counts pulses and cannot tell forward from
// reverse.
//
// Policy is SILENCE OVER ZEROS: whenever validity or sign is in doubt the message is skipped
// entirely, because a zero the autopilot fuses as "stopped" is far worse than a gap it simply
// coasts through. The one deliberate exception is a HEALTHY zero — a genuine standstill
// (including idling in neutral) is sent, since with no reliable GPS a zero-motion update is the
// strongest constraint on estimator drift available to this vehicle.
void MavlinkInterface::sendVisionPositionDelta(const StateReport& state) {
    // Gate 1: nobody is listening.
    if (!isLinkUp()) {
        lastOdomTimeUs_ = 0;
        return;
    }
    // Gate 2: sensor health. This covers the speed sensor's wire-fault (suspicious) latch —
    // a cut signal wire decays to 0 m/s and looks exactly like "stopped" while the vehicle
    // is still rolling. That is the single most dangerous zero in the system.
    if (!state.speedValid) {
        lastOdomTimeUs_ = 0;
        return;
    }
    // Gate 3: rolling with no recoverable sign (neutral, or gear unknown mid-shift). A wrong
    // sign injects an error of TWICE the speed; a skipped sample costs nothing. Note the
    // comparison lets a genuine standstill through as a zero-motion update.
    if (state.travelDirection == 0 && state.speedMs > MAVLINK_VISO_NEUTRAL_ZERO_MS) {
        lastOdomTimeUs_ = 0;
        return;
    }

    // A DELTA is an integral, so it is only meaningful over an interval we actually observed.
    // Every gate above invalidates the baseline on the way out, and a stall of the report loop
    // trips MAVLINK_VISO_MAX_DT_US, so the first send after any break re-baselines and skips one
    // interval rather than multiplying the current speed by a long-dead dt — which would present
    // as one enormous jump in distance and blow the EKF's innovation gate.
    const int64_t nowUs = esp_timer_get_time();
    const int64_t dtUs = nowUs - lastOdomTimeUs_;
    if (lastOdomTimeUs_ == 0 || dtUs <= 0 || dtUs > MAVLINK_VISO_MAX_DT_US) {
        lastOdomTimeUs_ = nowUs;
        return;
    }
    lastOdomTimeUs_ = nowUs;
    lastOdomDtMs_ = (uint32_t)(dtUs / 1000);

    // Signed longitudinal speed (m/s) integrated over the MEASURED interval — never an assumed
    // 200 ms, because the cooperative loop's tick jitters and ArduPilot divides by exactly the
    // time_delta_usec we send here to recover the velocity.
    const float dtSec = (float)dtUs * 1.0e-6f;
    const float speedMs = state.speedMs * (float)state.travelDirection;

    // Body frame, x forward. y (right) and z (down) are exactly 0: the wheel measures only the
    // longitudinal axis, and a ground rover has no body-frame lateral or vertical travel to
    // report. angle_delta is likewise 0 — an honest "this sensor measures no rotation". The
    // vehicle's rotation is the autopilot's own gyros' job; there is no independent rotation
    // sensor here to report instead.
    float positionDelta[3] = { speedMs * dtSec, 0.0f, 0.0f };
    float angleDelta[3]    = { 0.0f, 0.0f, 0.0f };

    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    mavlink_msg_vision_position_delta_pack(
        MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &msg,
        (uint64_t)nowUs,            // time_usec — 64-bit monotonic boot µs. NEVER micros():
                                    // its 32-bit wrap (~71 min) would date the sample.
        (uint64_t)dtUs,             // time_delta_usec — the interval the delta was integrated over
        angleDelta,
        positionDelta,
        MAVLINK_VISO_CONFIDENCE);   // confidence 0-100 → EKF3 velErr = EK3_VIS_VERR_MIN..MAX
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    serial_->write(buf, len);
    odomTxCount_++;
}

void MavlinkInterface::sendStatusText(uint8_t severity, const char* text) {
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    mavlink_msg_statustext_pack(
        MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &msg,
        severity, text, 0 /*id*/, 0 /*chunk_seq*/);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    serial_->write(buf, len);
}

void MavlinkInterface::sendNamedFloat(uint32_t nowMs, const char* name, float value) {
    // The library's pack helper copies EXACTLY 10 bytes out of `name` (mav_array_memcpy over
    // the fixed-width field), so a shorter string literal would be read past its terminator and
    // put whatever follows it in .rodata on the wire. Zero-pad into a local buffer first; this
    // copy is not an optimisation target and must not be "simplified" away. A 10-character name
    // legally fills the field with NO terminator, which is why the consumer trims on length.
    char name10[10] = {0};
    strncpy(name10, name, sizeof(name10));

    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    mavlink_msg_named_value_float_pack(
        MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &msg,
        nowMs,      // time_boot_ms <- the report tick's own millis(). Wraps at 49.7 days, which
                    //                 is what this field is DEFINED as; not a defect to "fix".
        name10,     // name[10]     <- zero-padded above
        value);     // value        <- NaN means "this source is unhealthy", never "zero"
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    serial_->write(buf, len);
}

void MavlinkInterface::sendNamedInt(uint32_t nowMs, const char* name, int32_t value) {
    // Same 10-byte zero-padding rule as sendNamedFloat(): the pack helper copies exactly 10 bytes.
    char name10[10] = {0};
    strncpy(name10, name, sizeof(name10));

    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    mavlink_msg_named_value_int_pack(
        MAVLINK_SYSTEM_ID, MAVLINK_COMPONENT_ID, &msg,
        nowMs,      // time_boot_ms <- the report tick's own millis()
        name10,     // name[10]     <- zero-padded above
        value);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    serial_->write(buf, len);
}

float MavlinkInterface::encodeGear(const char* gear, float unknownValue) {
    // Physical sequence position [R, N, H, L] = [-1, 0, 1, 2].
    // A null or unrecognised name (notably "?" = UNKNOWN) yields unknownValue: 0.0f
    // for the ASSUMED gear (its historical behaviour), NAN for the PHYSICAL gear —
    // "cannot tell" must never be reported as NEUTRAL.
    if (!gear) return unknownValue;
    switch (gear[0]) {
        case 'R': return -1.0f;
        case 'N': return  0.0f;
        case 'H': return  1.0f;
        case 'L': return  2.0f;
        default:  return unknownValue;
    }
}

// ============================================================================
// RAW CHANNEL ACCESS
// ============================================================================

uint16_t MavlinkInterface::getChannel(uint8_t channel) const {
    if (channel < 1 || channel > 16) {
        return 0;
    }
    return channels_[channel - 1];
}

void MavlinkInterface::getRawChannels(uint16_t* channels) const {
    for (uint8_t i = 0; i < 16; i++) {
        channels[i] = channels_[i];
    }
}

// ============================================================================
// MAPPED VEHICLE COMMANDS  (identical mapping to the former S-bus path)
// ============================================================================

float MavlinkInterface::getSteering() const {
    uint16_t valueUs = getChannel(ServoChannelConfig::STEERING);
    float percentage = mapToPercentageBidirectional(valueUs, RC_US_MIN, RC_US_CENTER, RC_US_MAX);
    return applyDeadband(percentage, 0.0f, RC_STEERING_DEADBAND);
}

float MavlinkInterface::getThrottle() const {
    uint16_t valueUs = getChannel(ServoChannelConfig::THROTTLE);
    if (valueUs <= RC_US_CENTER) {
        return 0.0f;
    }
    float percentage = mapToPercentage(valueUs, RC_US_CENTER, RC_US_MAX);
    if (percentage < RC_THROTTLE_DEADBAND) {
        percentage = 0.0f;
    }
    return percentage;
}

float MavlinkInterface::getBrake() const {
    uint16_t valueUs = getChannel(ServoChannelConfig::THROTTLE);
    if (valueUs >= RC_US_CENTER) {
        return 0.0f;
    }
    // Invert: center→0%, min→100%
    uint16_t inverted = RC_US_CENTER - (valueUs - RC_US_MIN);
    return mapToPercentage(inverted, RC_US_MIN, RC_US_CENTER);
}

// ============================================================================
// LINK MONITORING
// ============================================================================

bool MavlinkInterface::isSignalValid() const {
    if (lastCmdTime_ == 0) {
        return false;  // no command frame yet
    }
    return (millis() - lastCmdTime_) < MAVLINK_CMD_TIMEOUT_MS;
}

uint32_t MavlinkInterface::getSignalAge() const {
    if (lastCmdTime_ == 0) {
        return MAVLINK_CMD_TIMEOUT_MS;  // treat as stale
    }
    return millis() - lastCmdTime_;
}

bool MavlinkInterface::isLinkUp() const {
    if (!heartbeatSeen_) {
        return false;
    }
    return (millis() - lastHeartbeatTime_) < MAVLINK_HEARTBEAT_TIMEOUT_MS;
}

MavlinkInterface::LinkQuality MavlinkInterface::getLinkQuality() const {
    LinkQuality q;
    q.commandRate = lastCmdRate_;
    q.signalAge = getSignalAge();
    q.heartbeatAge = heartbeatSeen_ ? (millis() - lastHeartbeatTime_) : 0;
    return q;
}

// ============================================================================
// MAPPING HELPERS
// ============================================================================

uint16_t MavlinkInterface::clampUs(uint16_t valueUs) const {
    if (valueUs < RC_US_MIN) return RC_US_MIN;
    if (valueUs > RC_US_MAX) return RC_US_MAX;
    return valueUs;
}

float MavlinkInterface::applyDeadband(float value, float center, float deadband) const {
    if (abs(value - center) < deadband) {
        return center;
    }
    return value;
}

float MavlinkInterface::mapToPercentage(uint16_t valueUs, uint16_t minUs, uint16_t maxUs) const {
    if (valueUs < minUs) valueUs = minUs;
    if (valueUs > maxUs) valueUs = maxUs;
    float percentage = (float)(valueUs - minUs) / (float)(maxUs - minUs) * 100.0f;
    if (percentage < 0.0f) percentage = 0.0f;
    if (percentage > 100.0f) percentage = 100.0f;
    return percentage;
}

float MavlinkInterface::mapToPercentageBidirectional(uint16_t valueUs, uint16_t minUs,
                                                     uint16_t centerUs, uint16_t maxUs) const {
    if (valueUs < minUs) valueUs = minUs;
    if (valueUs > maxUs) valueUs = maxUs;
    float percentage;
    if (valueUs < centerUs) {
        percentage = (float)(valueUs - centerUs) / (float)(centerUs - minUs) * 100.0f;
    } else {
        percentage = (float)(valueUs - centerUs) / (float)(maxUs - centerUs) * 100.0f;
    }
    if (percentage < -100.0f) percentage = -100.0f;
    if (percentage > 100.0f) percentage = 100.0f;
    return percentage;
}
