// RcRemoteLaw.h — remote buttons and switches from RC_CHANNELS (change add-rc-channels-remote-buttons):
// the validity window, the active-remote classification from chancount, the band decoders
// (moved here from VehicleCommandLaw.h), the pulse-remote button decoder (DS-650 CH3-CH6), the
// level-remote switch decoder (TX12 CH9 / CH10 / CH12), the toggle rules and the baseline.
//
// NO Arduino / Constants.h / mavlink dependency: this header is compiled by the native unit
// tests (test/test_rc_remote_law). MavlinkInterface stores the raw RC_CHANNELS values,
// VehicleController fills an RcSample from them (channel numbers: RcChannelConfig) and executes
// the events; this file is only the decisions. The literals below MUST match include/Constants.h
// (static_assert'ed in src/MavlinkInterface.cpp):
//   RC_CHANNEL_VALID_MIN_US 880 / _MAX_US 2160, RC_GEAR_LOW_MAX 1306, RC_GEAR_NEUTRAL_MAX 1733,
//   RC_IGNITION_OFF_MAX 1200, RC_IGNITION_ACC_MAX 1520, RC_FRONT_LIGHT_THRESHOLD 1520,
//   RC_BUTTON_THRESHOLD_US 1520, RC_BUTTON_CONFIRM_SAMPLES 2, RC_SWITCH_CONFIRM_SAMPLES 2,
//   RC_REMOTE_LEVEL_MIN_CHANCOUNT 9.
#pragma once

#include <stdint.h>
#include "VehicleCommandLaw.h"   // VCMD_GEAR_* / VCMD_IGN_* value codes (no Arduino either)

// ---- Constants (mirrors) -------------------------------------------------------------------
static const int8_t   RC_LAW_ABSENT              = -128;   // "no position" (absent / never seen)
static const int8_t   RC_LAW_GEAR_UNKNOWN        = -127;   // destination gear not known (not initialised)
static const uint16_t RC_LAW_VALID_MIN_US        = 880;    // RC_CHANNEL_VALID_MIN_US
static const uint16_t RC_LAW_VALID_MAX_US        = 2160;   // RC_CHANNEL_VALID_MAX_US
static const uint16_t RC_LAW_GEAR_LOW_MAX        = 1306;   // RC_GEAR_LOW_MAX
static const uint16_t RC_LAW_GEAR_NEUTRAL_MAX    = 1733;   // RC_GEAR_NEUTRAL_MAX
static const uint16_t RC_LAW_IGN_OFF_MAX         = 1200;   // RC_IGNITION_OFF_MAX
static const uint16_t RC_LAW_IGN_ACC_MAX         = 1520;   // RC_IGNITION_ACC_MAX
static const uint16_t RC_LAW_LIGHT_THRESHOLD     = 1520;   // RC_FRONT_LIGHT_THRESHOLD
static const uint16_t RC_LAW_BUTTON_THRESHOLD_US = 1520;   // RC_BUTTON_THRESHOLD_US
static const uint8_t  RC_LAW_BUTTON_CONFIRM      = 2;      // RC_BUTTON_CONFIRM_SAMPLES
static const uint8_t  RC_LAW_SWITCH_CONFIRM      = 2;      // RC_SWITCH_CONFIRM_SAMPLES
static const uint8_t  RC_LAW_LEVEL_MIN_CHANCOUNT = 9;      // RC_REMOTE_LEVEL_MIN_CHANCOUNT

// ---- Validity window and band decoders -----------------------------------------------------
// Outside 880-2160 µs (incl. 0 and UINT16_MAX = "no RC input") a channel is ABSENT.
inline bool rcInWindow(uint16_t us) { return us >= RC_LAW_VALID_MIN_US && us <= RC_LAW_VALID_MAX_US; }

// Gear: L 880-1306, N 1307-1733, R 1734-2160 → VCMD_GEAR_L / _N / _R; else ABSENT. No H on RC.
inline int8_t rcDecodeGear(uint16_t us) {
  if (!rcInWindow(us)) return RC_LAW_ABSENT;
  if (us <= RC_LAW_GEAR_LOW_MAX) return (int8_t)VCMD_GEAR_L;
  if (us <= RC_LAW_GEAR_NEUTRAL_MAX) return (int8_t)VCMD_GEAR_N;
  return (int8_t)VCMD_GEAR_R;
}

// Ignition: OFF 880-1200, ACC 1201-1520, ON 1521-2160 → VCMD_IGN_*; else ABSENT.
inline int8_t rcDecodeIgnition(uint16_t us) {
  if (!rcInWindow(us)) return RC_LAW_ABSENT;
  if (us <= RC_LAW_IGN_OFF_MAX) return (int8_t)VCMD_IGN_OFF;
  if (us <= RC_LAW_IGN_ACC_MAX) return (int8_t)VCMD_IGN_ACC;
  return (int8_t)VCMD_IGN_ON;
}

// On/off switch (headlight): > 1520 = 1; else 0; outside the window = ABSENT.
inline int8_t rcDecodeSwitch(uint16_t us) {
  if (!rcInWindow(us)) return RC_LAW_ABSENT;
  return (us > RC_LAW_LIGHT_THRESHOLD) ? 1 : 0;
}

// ---- Active remote -------------------------------------------------------------------------
enum class RcRemoteKind : uint8_t { NONE = 0, PULSE = 1, LEVEL = 2 };   // = telemetry rc_remote

inline RcRemoteKind rcRemoteKind(uint8_t chancount) {
  if (chancount == 0) return RcRemoteKind::NONE;
  if (chancount < RC_LAW_LEVEL_MIN_CHANCOUNT) return RcRemoteKind::PULSE;
  return RcRemoteKind::LEVEL;
}

inline const char* rcRemoteToken(RcRemoteKind k) {
  return (k == RcRemoteKind::PULSE) ? "pulse" : (k == RcRemoteKind::LEVEL) ? "level" : "none";
}

// ---- Pulse-remote button (design D4) -------------------------------------------------------
// stable = the confirmed level. A level differing from it must repeat RC_LAW_BUTTON_CONFIRM
// consecutive samples to become stable; an absent sample resets the candidate and leaves stable
// unchanged. Event ⇔ stable goes RELEASED → PRESSED. UNKNOWN → PRESSED is not an event, so a
// button held (or frozen) at the baseline needs a confirmed release first.
enum class RcButtonLevel : uint8_t { UNKNOWN, RELEASED, PRESSED };

inline int8_t rcButtonDecode(uint16_t us) {   // 1 pressed, 0 released, ABSENT
  if (!rcInWindow(us)) return RC_LAW_ABSENT;
  return (us > RC_LAW_BUTTON_THRESHOLD_US) ? 1 : 0;
}

struct RcButton {
  RcButtonLevel stable = RcButtonLevel::UNKNOWN;
  RcButtonLevel candidate = RcButtonLevel::UNKNOWN;
  uint8_t count = 0;

  void baseline(uint16_t us) {
    const int8_t d = rcButtonDecode(us);
    stable = (d == RC_LAW_ABSENT) ? RcButtonLevel::UNKNOWN : (d ? RcButtonLevel::PRESSED : RcButtonLevel::RELEASED);
    candidate = RcButtonLevel::UNKNOWN;
    count = 0;
  }
  // One fresh sample. Returns true exactly on a press event.
  bool step(uint16_t us) {
    const int8_t d = rcButtonDecode(us);
    if (d == RC_LAW_ABSENT) {
      candidate = RcButtonLevel::UNKNOWN;
      count = 0;
      return false;
    }
    const RcButtonLevel lv = d ? RcButtonLevel::PRESSED : RcButtonLevel::RELEASED;
    if (lv == stable) {
      candidate = RcButtonLevel::UNKNOWN;
      count = 0;
      return false;
    }
    if (lv != candidate) {
      candidate = lv;
      count = 0;
    }
    if (count < 255) count++;
    if (count < RC_LAW_BUTTON_CONFIRM) return false;
    const bool event = (stable == RcButtonLevel::RELEASED && lv == RcButtonLevel::PRESSED);
    stable = lv;
    candidate = RcButtonLevel::UNKNOWN;
    count = 0;
    return event;
  }
};

// ---- Level-remote switch (design D8) -------------------------------------------------------
// stored = the last acted-on (or baselined) position, ABSENT when none. A decoded position that
// differs from it must repeat RC_LAW_SWITCH_CONFIRM consecutive samples, then it is stored and
// reported as a change. An absent sample resets the candidate and changes nothing. The first
// valid position while stored is ABSENT (absent at the baseline, or a channel appearing late) is
// stored WITHOUT a change: a channel appearing never acts.
struct RcLevel {
  int8_t stored = RC_LAW_ABSENT;
  int8_t candidate = RC_LAW_ABSENT;
  uint8_t count = 0;

  void baseline(int8_t pos) {
    stored = pos;
    candidate = RC_LAW_ABSENT;
    count = 0;
  }
  // One fresh decoded sample. Returns true on a confirmed change (stored = the new position).
  bool step(int8_t pos) {
    if (pos == RC_LAW_ABSENT) {
      candidate = RC_LAW_ABSENT;
      count = 0;
      return false;
    }
    if (stored == RC_LAW_ABSENT) {   // first valid position after "none": baseline, no action
      baseline(pos);
      return false;
    }
    if (pos == stored) {
      candidate = RC_LAW_ABSENT;
      count = 0;
      return false;
    }
    if (pos != candidate) {
      candidate = pos;
      count = 0;
    }
    if (count < 255) count++;
    if (count < RC_LAW_SWITCH_CONFIRM) return false;
    stored = pos;
    candidate = RC_LAW_ABSENT;
    count = 0;
    return true;
  }
};

// ---- Toggle rules (design D5) ---------------------------------------------------------------
// Pulse-remote gear press, from the transmission's DESTINATION gear (VCMD_GEAR_* code, or
// RC_LAW_GEAR_UNKNOWN): L → R, R → L, N → L, H → R, UNKNOWN → L (treated like N).
inline int8_t rcGearToggleTarget(int8_t destGear) {
  switch (destGear) {
    case (int8_t)VCMD_GEAR_L: return (int8_t)VCMD_GEAR_R;
    case (int8_t)VCMD_GEAR_R: return (int8_t)VCMD_GEAR_L;
    case (int8_t)VCMD_GEAR_H: return (int8_t)VCMD_GEAR_R;
    case (int8_t)VCMD_GEAR_N:
    default:                  return (int8_t)VCMD_GEAR_L;
  }
}

// Pulse-remote ignition press: "on" = relay state IGNITION or CRANKING, or ACC with a crank armed
// (the pre-crank dwell). RelayController::IgnitionState order: OFF 0, ACC 1, IGNITION 2,
// CRANKING 3. On → the press switches OFF; otherwise it requests ON with the auto-crank.
inline bool rcIgnitionIsOn(uint8_t relayState, bool crankPending) {
  if (relayState >= 2) return true;
  return relayState == 1 && crankPending;
}

// ---- One sample and the whole state (design D3) ---------------------------------------------
enum : uint8_t { RC_BTN_GEAR = 0, RC_BTN_IGNITION = 1, RC_BTN_ARM = 2, RC_BTN_LIGHT = 3, RC_BTN_COUNT = 4 };
enum : uint8_t { RC_LVL_GEAR = 0, RC_LVL_IGNITION = 1, RC_LVL_LIGHT = 2, RC_LVL_COUNT = 3 };

// Raw µs of one accepted RC_CHANNELS message, picked by the caller with RcChannelConfig:
// pulse[] = CH3 / CH4 / CH5 / CH6, level[] = CH9 / CH10 / CH12.
struct RcSample {
  uint8_t chancount = 0;
  uint16_t pulse[RC_BTN_COUNT] = {0, 0, 0, 0};
  uint16_t level[RC_LVL_COUNT] = {0, 0, 0};
};

struct RcRemoteEvents {
  RcRemoteKind kind = RcRemoteKind::NONE;   // remote classified from this sample
  bool baseline = false;                    // this sample was a baseline: no action
  bool press[RC_BTN_COUNT] = {false, false, false, false};     // pulse remote: confirmed presses
  bool changed[RC_LVL_COUNT] = {false, false, false};          // level remote: confirmed changes
  int8_t value[RC_LVL_COUNT] = {RC_LAW_ABSENT, RC_LAW_ABSENT, RC_LAW_ABSENT};   // the new positions
};

// Baseline causes (design D3): boot (baselinePending starts true), a change of the classified
// remote (incl. NONE → PULSE / LEVEL), the first sample after the stream was stale (onStale()),
// and every loop in which MAVLink was not in control (rebaseline(): fail-safe, web portal, or an
// invalid command stream). A baseline also clears the pending level gear and every counter.
struct RcRemoteState {
  RcRemoteKind kind = RcRemoteKind::NONE;
  bool baselinePending = true;
  RcButton buttons[RC_BTN_COUNT];
  RcLevel levels[RC_LVL_COUNT];
  bool gearPending = false;     // level-remote gear waiting for the engine / the transmission
  int8_t pendingGear = 0;

  void rebaseline() {
    baselinePending = true;
    gearPending = false;
  }
  void onStale() {
    kind = RcRemoteKind::NONE;
    rebaseline();
  }
  // The pending level gear was applied (or the target already equals it).
  void gearDone() { gearPending = false; }
  // An accepted GCS gear command or an accepted pulse-remote gear press supersedes it.
  void onGearAccepted() { gearPending = false; }

  RcRemoteEvents step(const RcSample& s) {
    RcRemoteEvents ev;
    const RcRemoteKind k = rcRemoteKind(s.chancount);
    ev.kind = k;
    if (k != kind) {
      kind = k;
      rebaseline();
    }
    if (k == RcRemoteKind::NONE) {
      rebaseline();          // nothing runs; the next remote's first sample is a baseline anyway
      return ev;
    }
    if (baselinePending) {
      baselinePending = false;
      gearPending = false;
      for (uint8_t i = 0; i < RC_BTN_COUNT; i++) buttons[i].baseline(s.pulse[i]);
      levels[RC_LVL_GEAR].baseline(rcDecodeGear(s.level[RC_LVL_GEAR]));
      levels[RC_LVL_IGNITION].baseline(rcDecodeIgnition(s.level[RC_LVL_IGNITION]));
      levels[RC_LVL_LIGHT].baseline(rcDecodeSwitch(s.level[RC_LVL_LIGHT]));
      ev.baseline = true;
      return ev;
    }
    if (k == RcRemoteKind::PULSE) {
      for (uint8_t i = 0; i < RC_BTN_COUNT; i++) ev.press[i] = buttons[i].step(s.pulse[i]);
    } else {
      const int8_t pos[RC_LVL_COUNT] = {rcDecodeGear(s.level[RC_LVL_GEAR]),
                                        rcDecodeIgnition(s.level[RC_LVL_IGNITION]),
                                        rcDecodeSwitch(s.level[RC_LVL_LIGHT])};
      for (uint8_t i = 0; i < RC_LVL_COUNT; i++) {
        ev.changed[i] = levels[i].step(pos[i]);
        if (ev.changed[i]) ev.value[i] = pos[i];
      }
      if (ev.changed[RC_LVL_GEAR]) {   // becomes (or replaces) the pending level gear
        gearPending = true;
        pendingGear = pos[RC_LVL_GEAR];
      }
    }
    return ev;
  }
};
