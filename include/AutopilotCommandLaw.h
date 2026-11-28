// AutopilotCommandLaw.h — one outbound COMMAND_LONG to the learned autopilot with COMMAND_ACK
// tracking (change add-rc-channels-remote-buttons, design D6). Used for
// MAV_CMD_COMPONENT_ARM_DISARM from the pulse remote's CH5.
//
// NO Arduino / Constants.h / mavlink dependency: this header is compiled by the native unit
// tests (test/test_ap_command_law). Time is passed in (millis(), wrap-safe unsigned
// differences). MavlinkInterface owns one tracker, does the sending and logs the end; this file
// is only the decisions. The literals below MUST match include/Constants.h and the MAVLink
// common dialect (static_assert'ed in src/MavlinkInterface.cpp):
//   MAVLINK_AP_CMD_ACK_TIMEOUT_MS 500, MAVLINK_AP_CMD_MAX_ATTEMPTS 3,
//   MAVLINK_AP_CMD_IN_PROGRESS_MAX_MS 3000, MAVLINK_SYSTEM_ID 1, MAVLINK_COMPONENT_ID 25,
//   MAV_RESULT_* 0..6.
#pragma once

#include <stdint.h>

static const uint32_t AP_LAW_ACK_TIMEOUT_MS      = 500;    // MAVLINK_AP_CMD_ACK_TIMEOUT_MS
static const uint8_t  AP_LAW_MAX_ATTEMPTS        = 3;      // MAVLINK_AP_CMD_MAX_ATTEMPTS
static const uint32_t AP_LAW_IN_PROGRESS_MAX_MS  = 3000;   // MAVLINK_AP_CMD_IN_PROGRESS_MAX_MS
static const uint8_t  AP_LAW_OWN_SYSID           = 1;      // MAVLINK_SYSTEM_ID
static const uint8_t  AP_LAW_OWN_COMPID          = 25;     // MAVLINK_COMPONENT_ID

// MAV_RESULT values (common.xml)
static const uint8_t AP_LAW_MAV_RESULT_ACCEPTED             = 0;
static const uint8_t AP_LAW_MAV_RESULT_TEMPORARILY_REJECTED = 1;
static const uint8_t AP_LAW_MAV_RESULT_DENIED               = 2;
static const uint8_t AP_LAW_MAV_RESULT_UNSUPPORTED          = 3;
static const uint8_t AP_LAW_MAV_RESULT_FAILED               = 4;
static const uint8_t AP_LAW_MAV_RESULT_IN_PROGRESS          = 5;
static const uint8_t AP_LAW_MAV_RESULT_CANCELLED            = 6;

// How a tracked command ended.
enum class ApCmdResult : uint8_t {
  ACCEPTED, DENIED, TEMP_REJECTED, FAILED, UNSUPPORTED, CANCELLED, TIMEOUT
};

// Journal / log token (lower case, no spaces).
inline const char* apCmdResultToken(ApCmdResult r) {
  switch (r) {
    case ApCmdResult::ACCEPTED:      return "accepted";
    case ApCmdResult::DENIED:        return "denied";
    case ApCmdResult::TEMP_REJECTED: return "temp_rejected";
    case ApCmdResult::FAILED:        return "failed";
    case ApCmdResult::UNSUPPORTED:   return "unsupported";
    case ApCmdResult::CANCELLED:     return "cancelled";
    case ApCmdResult::TIMEOUT:
    default:                         return "timeout";
  }
}

// Serial log name (upper case, like the other [MAV] result names).
inline const char* apCmdResultName(ApCmdResult r) {
  switch (r) {
    case ApCmdResult::ACCEPTED:      return "ACCEPTED";
    case ApCmdResult::DENIED:        return "DENIED";
    case ApCmdResult::TEMP_REJECTED: return "TEMP_REJECTED";
    case ApCmdResult::FAILED:        return "FAILED";
    case ApCmdResult::UNSUPPORTED:   return "UNSUPPORTED";
    case ApCmdResult::CANCELLED:     return "CANCELLED";
    case ApCmdResult::TIMEOUT:
    default:                         return "TIMEOUT";
  }
}

// The end of one tracked command, handed to the vehicle layer (journal).
struct ApCmdOutcome {
  uint16_t command = 0;
  uint8_t token = 0;           // caller's tag (arm/disarm: 1 = arm, 0 = disarm)
  ApCmdResult result = ApCmdResult::TIMEOUT;
  uint8_t tries = 0;           // number of sends
};

enum class ApCmdStep : uint8_t { NONE, RESEND, DONE };

// One slot. start() → the caller sends with confirmation() = 0; tick() → RESEND (send again with
// the incremented confirmation()) or DONE; onAck() → DONE (or NONE when it does not match / is
// IN_PROGRESS). After DONE, outcome() describes the end and the slot is IDLE again.
struct ApCmdTracker {
  bool waiting = false;
  uint16_t command = 0;
  uint8_t token = 0;
  uint8_t sends = 0;
  uint32_t firstSendMs = 0;
  uint32_t attemptMs = 0;      // last send, or the last IN_PROGRESS
  bool inProgress = false;     // an IN_PROGRESS was received
  ApCmdOutcome last;

  bool busy() const { return waiting; }
  // MAVLink COMMAND_LONG confirmation field for the send about to go out (0, 1, 2 …).
  uint8_t confirmation() const { return sends == 0 ? 0 : (uint8_t)(sends - 1); }

  // Refused while a command is outstanding (nothing to send). On true the caller sends once.
  bool start(uint16_t cmd, uint8_t tok, uint32_t nowMs) {
    if (waiting) return false;
    waiting = true;
    command = cmd;
    token = tok;
    sends = 1;
    firstSendMs = nowMs;
    attemptMs = nowMs;
    inProgress = false;
    return true;
  }

  // senderOk: the ACK came from the learned autopilot (sysid AND compid).
  ApCmdStep onAck(bool senderOk, uint16_t ackCommand, uint8_t targetSys, uint8_t targetComp,
                  uint8_t mavResult, uint32_t nowMs) {
    if (!waiting || !senderOk || ackCommand != command) return ApCmdStep::NONE;
    const bool targetOk = (targetSys == 0 && targetComp == 0) ||
                          (targetSys == AP_LAW_OWN_SYSID && targetComp == AP_LAW_OWN_COMPID);
    if (!targetOk) return ApCmdStep::NONE;
    ApCmdResult r;
    switch (mavResult) {
      case AP_LAW_MAV_RESULT_ACCEPTED:             r = ApCmdResult::ACCEPTED; break;
      case AP_LAW_MAV_RESULT_TEMPORARILY_REJECTED: r = ApCmdResult::TEMP_REJECTED; break;
      case AP_LAW_MAV_RESULT_DENIED:               r = ApCmdResult::DENIED; break;
      case AP_LAW_MAV_RESULT_UNSUPPORTED:          r = ApCmdResult::UNSUPPORTED; break;
      case AP_LAW_MAV_RESULT_CANCELLED:            r = ApCmdResult::CANCELLED; break;
      case AP_LAW_MAV_RESULT_IN_PROGRESS:
        inProgress = true;
        attemptMs = nowMs;   // the per-attempt timer restarts; bounded by tick()
        return ApCmdStep::NONE;
      case AP_LAW_MAV_RESULT_FAILED:
      default:                                     r = ApCmdResult::FAILED; break;   // unknown → no retry
    }
    finish(r);
    return ApCmdStep::DONE;
  }

  // Every loop. linkUp = an autopilot heartbeat within the heartbeat timeout.
  ApCmdStep tick(uint32_t nowMs, bool linkUp) {
    if (!waiting) return ApCmdStep::NONE;
    if (!linkUp) {
      finish(ApCmdResult::TIMEOUT);
      return ApCmdStep::DONE;
    }
    if (inProgress && (uint32_t)(nowMs - firstSendMs) >= AP_LAW_IN_PROGRESS_MAX_MS) {
      finish(ApCmdResult::TIMEOUT);
      return ApCmdStep::DONE;
    }
    if ((uint32_t)(nowMs - attemptMs) < AP_LAW_ACK_TIMEOUT_MS) return ApCmdStep::NONE;
    if (sends >= AP_LAW_MAX_ATTEMPTS) {
      finish(ApCmdResult::TIMEOUT);
      return ApCmdStep::DONE;
    }
    sends++;
    attemptMs = nowMs;
    return ApCmdStep::RESEND;
  }

  const ApCmdOutcome& outcome() const { return last; }

private:
  void finish(ApCmdResult r) {
    last.command = command;
    last.token = token;
    last.result = r;
    last.tries = sends;
    waiting = false;
  }
};
