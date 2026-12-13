// SpeedGovernorLaw.h — speed governor law: the throttle input is a speed setpoint, a PI loop on
// the wheel-speed error computes the throttle (change add-speed-governor, design D2–D8, D13–D15).
//
// NO Arduino / Constants.h dependency: this header is compiled by the native unit tests
// (test/test_speed_governor). Callers pass the constants in through SpeedGovernorParams.
//
// Units: speeds m/s, gains % per m/s (Kp) and %/s per m/s (Ki), throttle 0–100 % (0 = idle).
//
//  stop    : stick ≤ dead-band or stop requested → setpoint 0, integrator 0, output 0 at once
//  target  : v* = vMin + (s − db)/(100 − db) × (L − vMin),  vMin = min(minSetpoint, 0.5 × L)
//  ramp    : vr → v* by at most acc × dt upward, dec × dt downward
//  PI      : e = vr − v;  u = clamp(Kp × e + I, 0, uMax);  uMax = start cap while v < standstill
//  windup  : then I += Ki × e × dt only if not (P + I ≥ uMax, e > 0) and not (P + I ≤ 0, e < 0);
//            I clamped to [0, uMax] (u uses the integrator as it stood before this step)
//  output  : moves toward u by at most outSlew × dt
//  prime   : vr = measured speed, output = last commanded throttle, I = min(that, start cap)
// The speed is used as read (no filter, no error dead-band, design D15).
//
// Low-speed direct zone (change add-governor-low-speed-direct-zone, design D2–D4): in the governed
// conditions the mode is LOWSPEED (stick = direct throttle) below an engage speed and ACTIVE at and
// above it, with hysteresis:
//  thresholds : engageEff = min(eng, 0.75 × L);  releaseEff = max(0, min(rel, 0.75 × vMin, engageEff − q))
//  entry      : from any other mode (or after a gap) → LOWSPEED if v < engageEff, else ACTIVE
//  engage     : LOWSPEED → ACTIVE on the first reading ≥ engageEff
//  release    : ACTIVE → LOWSPEED after v < releaseEff continuously for the hold, or at once on a
//               stop request (stick in the dead-band / brake) with v < engageEff
//  zone off   : eng = 0 → never LOWSPEED (exactly the governor without the zone)
#pragma once

#include <stdint.h>
#include <math.h>

struct SpeedGovernorParams {
  float kpPctPerMs;        // proportional gain, % per m/s
  float kiPctSPerMs;       // integral gain, %/s per m/s
  float accelMs2;          // setpoint ramp upward, m/s²
  float decelMs2;          // setpoint ramp downward, m/s²
  float startCapPct;       // take-over throttle limit (formerly start throttle limit): cap on the
                           // integrator inherited at a take-over, and uMax while the wheels do not turn, %
  float stickDeadbandPct;  // stick at or below this = stop, %
  float minSetpointMs;     // lowest non-zero setpoint (halved for very low limits), m/s
  float standstillMs;      // reading below this = the wheels do not turn, m/s
  float outSlewPctS;       // output rate limit (the limiter's thr_slew), %/s
};

struct SpeedGovernorState {
  float spMs;      // ramped setpoint, m/s
  float integPct;  // integrator, %
  float outPct;    // last output, %
  bool primed;     // false = the next evaluation must prime (bumpless entry)

  SpeedGovernorState() { reset(); }
  void reset() {
    spMs = 0.0f;
    integPct = 0.0f;
    outPct = 0.0f;
    primed = false;
  }
};

enum class GovMode : uint8_t { OFF, NOLIMIT, BYPASS, NOSPEED, LOWSPEED, ACTIVE };

static inline float govClamp(float x, float lo, float hi) {
  return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/**
 * @brief Mode selection, first match wins (design D3). ACTIVE here means "governed conditions";
 * the caller refines it to LOWSPEED / ACTIVE with govZoneStep() (direct zone, design D2).
 */
static inline GovMode govModeSelect(bool enabled, float limitMs, bool bypass, bool speedValid) {
  if (!enabled) return GovMode::OFF;
  if (!(limitMs > 0.0f)) return GovMode::NOLIMIT;
  if (bypass) return GovMode::BYPASS;
  if (!speedValid) return GovMode::NOSPEED;
  return GovMode::ACTIVE;
}

/**
 * @brief True when the caller must take today's throttle path untouched, evaluating nothing of
 * the governor: the switch is off, the last mode was OFF and no hand-over blend is pending. This
 * is what makes "switch OFF" bit-for-bit the firmware without the governor.
 */
static inline bool govPassThrough(bool enabled, GovMode lastMode, bool blendActive) {
  return !enabled && lastMode == GovMode::OFF && !blendActive;
}

/** @brief Static telemetry token of a mode. */
static inline const char* govModeToken(GovMode m) {
  switch (m) {
    case GovMode::OFF:     return "off";
    case GovMode::NOLIMIT: return "nolimit";
    case GovMode::BYPASS:  return "bypass";
    case GovMode::NOSPEED: return "nospeed";
    case GovMode::LOWSPEED: return "lowspeed";
    case GovMode::ACTIVE:  return "active";
  }
  return "off";
}

/** @brief Target speed (m/s) for a stick position (%) under limit L (m/s); 0 in the dead-band. */
static inline float govTargetMs(float stickPct, float limitMs, const SpeedGovernorParams& p) {
  if (!(limitMs > 0.0f) || !(stickPct > p.stickDeadbandPct)) return 0.0f;
  const float s = govClamp(stickPct, p.stickDeadbandPct, 100.0f);
  float vMin = p.minSetpointMs;
  if (vMin > 0.5f * limitMs) vMin = 0.5f * limitMs;
  const float span = 100.0f - p.stickDeadbandPct;
  if (span <= 0.0f) return limitMs;
  return vMin + (s - p.stickDeadbandPct) / span * (limitMs - vMin);
}

/**
 * @brief Bumpless entry (design D8): setpoint = measured speed, output = the throttle last
 * commanded, integrator = that throttle but not above the take-over throttle limit (formerly start
 * throttle limit). The same at the direct-zone hand-over (design D6): no step, and only a direct
 * throttle above the limit closes toward the governor's value at outSlew.
 */
static inline void govPrime(SpeedGovernorState& s, float lastThrottlePct, float speedMs,
                            float startCapPct) {
  const float u0 = govClamp(isnan(lastThrottlePct) ? 0.0f : lastThrottlePct, 0.0f, 100.0f);
  s.spMs = (speedMs > 0.0f) ? speedMs : 0.0f;
  s.outPct = u0;
  s.integPct = (u0 < startCapPct) ? u0 : startCapPct;
  if (s.integPct < 0.0f) s.integPct = 0.0f;
  s.primed = true;
}

/**
 * @brief One governor evaluation (design D2). Primes from idle if not primed (callers prime
 * explicitly with the real throttle first).
 * @param dtS seconds since the previous evaluation, clamped to 0..1
 * @return the throttle output, %
 */
static inline float govStep(SpeedGovernorState& s, const SpeedGovernorParams& p, float stickPct,
                            bool stopRequested, float speedMs, float limitMs, float dtS) {
  if (!s.primed) govPrime(s, 0.0f, speedMs, p.startCapPct);
  const float dt = govClamp(isnan(dtS) ? 0.0f : dtS, 0.0f, 1.0f);

  // 1. Stop: idle at once, ramp and integrator reset.
  if (stopRequested || !(stickPct > p.stickDeadbandPct)) {
    s.spMs = 0.0f;
    s.integPct = 0.0f;
    s.outPct = 0.0f;
    return 0.0f;
  }

  // 2–3. Target and setpoint ramp.
  const float target = govTargetMs(stickPct, limitMs, p);
  if (s.spMs < target) {
    s.spMs += p.accelMs2 * dt;
    if (s.spMs > target) s.spMs = target;
  } else if (s.spMs > target) {
    s.spMs -= p.decelMs2 * dt;
    if (s.spMs < target) s.spMs = target;
  }

  // 4–5. PI with the take-over (start) throttle limit at standstill and conditional integration.
  const float e = s.spMs - speedMs;
  const float P = p.kpPctPerMs * e;
  const float uMax = (speedMs < p.standstillMs) ? govClamp(p.startCapPct, 0.0f, 100.0f) : 100.0f;
  // Output from the integrator as it stood (design D2 step 4), then integrate (step 5).
  const float sum = P + s.integPct;
  const float u = govClamp(sum, 0.0f, uMax);
  if (!((sum >= uMax && e > 0.0f) || (sum <= 0.0f && e < 0.0f))) {
    s.integPct += p.kiPctSPerMs * e * dt;
  }
  s.integPct = govClamp(s.integPct, 0.0f, uMax);

  // 6. Output rate.
  const float maxStep = p.outSlewPctS * dt;
  s.outPct += govClamp(u - s.outPct, -maxStep, maxStep);
  s.outPct = govClamp(s.outPct, 0.0f, 100.0f);
  return s.outPct;
}

/** @brief Hand-over blend (design D8): move toward the target at ≤ slew × dt. */
static inline float govBlendStep(float blendPct, float targetPct, float slewPctS, float dtS) {
  const float dt = govClamp(isnan(dtS) ? 0.0f : dtS, 0.0f, 1.0f);
  const float maxStep = slewPctS * dt;
  return blendPct + govClamp(targetPct - blendPct, -maxStep, maxStep);
}

/** @brief The blend has reached today's value (within 0.5 %). */
static inline bool govBlendDone(float blendPct, float targetPct) {
  return fabsf(targetPct - blendPct) < 0.5f;
}

// ── Hand-over blend at a mode change (design D8; direct zone review B1 / B2) ──────────────────
// Shared by VehicleController::govSetMode() / commandThrottlePct() and the native tests' GlueSim,
// so the transition rules cannot drift between production and the tests.

enum class GovBlendAction : uint8_t { KEEP, CANCEL, START };

struct GovBlendDecision {
  GovBlendAction action;
  float fromPct;   // START: the blend's first value, %
  bool riseOnly;   // START: the blend only limits a rise (into BYPASS: the clip applies at once)
};

/**
 * @brief What a mode change does to the hand-over blend.
 *  - no evaluation this loop (shift lock, calibration, fail-safe) or into ACTIVE → CANCEL (the
 *    closures apply at once / the governor primes from the throttle the blend left);
 *  - out of ACTIVE → START from the governor's last output, either direction; into BYPASS → CANCEL
 *    (unchanged from add-speed-governor);
 *  - out of LOWSPEED (into OFF / NOLIMIT / NOSPEED / BYPASS) → START from the throttle last
 *    commanded, so the stick capped at the direct-zone ceiling, or idle held under a brake, does
 *    not step up to the new mode's value (review B1 / B2); into BYPASS rise-only, so the 8.5 %
 *    gear-change clip is never exceeded and still cuts at once;
 *  - any other change → KEEP a pending blend, except into BYPASS → CANCEL.
 */
static inline GovBlendDecision govBlendOnModeChange(GovMode from, GovMode to, bool evaluated,
                                                    float govOutPct, float lastCommandedPct) {
  GovBlendDecision d = {GovBlendAction::KEEP, 0.0f, false};
  if (!evaluated || to == GovMode::ACTIVE) {
    d.action = GovBlendAction::CANCEL;
  } else if (from == GovMode::ACTIVE) {
    if (to == GovMode::BYPASS) {
      d.action = GovBlendAction::CANCEL;
    } else {
      d.action = GovBlendAction::START;
      d.fromPct = govOutPct;
    }
  } else if (from == GovMode::LOWSPEED) {
    d.action = GovBlendAction::START;
    d.fromPct = govClamp(isnan(lastCommandedPct) ? 0.0f : lastCommandedPct, 0.0f, 100.0f);
    d.riseOnly = (to == GovMode::BYPASS);
  } else if (to == GovMode::BYPASS) {
    d.action = GovBlendAction::CANCEL;
  }
  return d;
}

/** @brief Output of one blend evaluation; reachedTarget = it ended on the new mode's value. */
struct GovBlendOut {
  float pct;
  bool reachedTarget;
};

/**
 * @brief One evaluation of a pending blend on the direct path (design D8). todayPct = the current
 * mode's own value (after its brake hold). A stick in the dead-band ends the blend at once (today's
 * value is the stop value); a brake holds idle and the blend continues from there, so releasing it
 * does not step the throttle up; a rise-only blend ends at once when today's value is not above
 * it (a reduction the mode requires is not delayed); otherwise the blend moves toward today's value
 * at slew × dt and ends within 0.5 %. Clears `active` when the blend ends.
 */
static inline GovBlendOut govBlendEval(bool& active, float& blendPct, bool riseOnly,
                                       float todayPct, float stickPct, float deadbandPct,
                                       bool brakeCommanded, float slewPctS, float dtS) {
  GovBlendOut r = {todayPct, false};
  if (!(stickPct > deadbandPct)) {
    active = false;
    return r;
  }
  if (brakeCommanded) {
    blendPct = 0.0f;
    r.pct = 0.0f;
    return r;
  }
  if (riseOnly && !(todayPct > blendPct)) {
    active = false;
    return r;
  }
  blendPct = govBlendStep(blendPct, todayPct, slewPctS, dtS);
  if (govBlendDone(blendPct, todayPct)) {
    active = false;
    r.reachedTarget = true;
    return r;
  }
  r.pct = blendPct;
  return r;
}

// ── Low-speed direct zone (change add-governor-low-speed-direct-zone, design D2–D4) ──────────

/** @brief Effective direct-zone thresholds (m/s) after the use-time clamp; 0 / 0 = zone not in use. */
struct GovZoneThresholds {
  float engageMs;
  float releaseMs;
};

/**
 * @brief Use-time clamp of the direct-zone thresholds (design D4). Never rewrites a setting.
 * engageEff = min(engageSet, engageFrac × L); releaseEff = max(0, min(releaseSet,
 * releaseFrac × vMin, engageEff − q)), vMin = min(minSetpoint, 0.5 × L). Zone off (engageSet ≤ 0)
 * or no limit → 0 / 0.
 * @param quantumMs speed quantum q = mm per pulse / sample interval (m/s)
 */
static inline GovZoneThresholds govZoneThresholds(float engageSetMs, float releaseSetMs,
                                                  float limitMs, float minSetpointMs,
                                                  float quantumMs, float engageFrac,
                                                  float releaseFrac) {
  GovZoneThresholds t = {0.0f, 0.0f};
  if (!(engageSetMs > 0.0f) || !(limitMs > 0.0f)) return t;
  float vMin = minSetpointMs;
  if (vMin > 0.5f * limitMs) vMin = 0.5f * limitMs;
  float eng = engageSetMs;
  if (eng > engageFrac * limitMs) eng = engageFrac * limitMs;
  float rel = isnan(releaseSetMs) ? 0.0f : releaseSetMs;
  if (rel > releaseFrac * vMin) rel = releaseFrac * vMin;
  const float q = (quantumMs > 0.0f) ? quantumMs : 0.0f;
  if (rel > eng - q) rel = eng - q;
  if (rel < 0.0f) rel = 0.0f;
  t.engageMs = eng;
  t.releaseMs = rel;
  return t;
}

/** @brief Direct-zone selection state: direct = LOWSPEED, lowForS = time below the release. */
struct GovZoneState {
  bool direct;
  float lowForS;

  GovZoneState() { reset(); }
  void reset() {
    direct = true;
    lowForS = 0.0f;
  }
};

/**
 * @brief One direct-zone decision (design D2), called only in the governed conditions.
 * @param entering   first evaluation after another mode or a gap: entry rule
 * @param stopRequested stick in the dead-band or a brake command
 * @param holdS      release hold (GOV_DZ_RELEASE_HOLD_MS / 1000)
 * @param dtS        seconds since the previous call, clamped to 0..1; the reading of this call is
 *                   taken to hold over that interval (a reading reports the window just ended)
 * @return true = LOWSPEED (direct throttle), false = ACTIVE
 */
static inline bool govZoneStep(GovZoneState& z, bool zoneEnabled, bool entering, float speedMs,
                               bool stopRequested, float engageEffMs, float releaseEffMs,
                               float holdS, float dtS) {
  if (!zoneEnabled || !(engageEffMs > 0.0f)) {
    z.direct = false;
    z.lowForS = 0.0f;
    return false;
  }
  const float v = isnan(speedMs) ? 0.0f : speedMs;
  if (entering) {
    z.direct = (v < engageEffMs);
    z.lowForS = 0.0f;
    return z.direct;
  }
  if (z.direct) {
    if (v >= engageEffMs) z.direct = false;   // engage on the first reading at or above
    z.lowForS = 0.0f;
    return z.direct;
  }
  // ACTIVE: a stop request below the engage speed returns at once (next nudge is direct).
  if (stopRequested && v < engageEffMs) {
    z.direct = true;
    z.lowForS = 0.0f;
    return true;
  }
  if (v < releaseEffMs) {
    z.lowForS += govClamp(isnan(dtS) ? 0.0f : dtS, 0.0f, 1.0f);
    // 1e-4 s tolerance: three 0.2 s windows summed in float must reach a 0.6 s hold.
    if (z.lowForS >= holdS - 1e-4f) {
      z.direct = true;
      z.lowForS = 0.0f;
    }
  } else {
    z.lowForS = 0.0f;
  }
  return z.direct;
}

/**
 * @brief Throttle input of the direct (non-ACTIVE) path (design D5): in LOWSPEED the stick capped at
 * the direct-zone ceiling, in every other mode the stick untouched. The caller feeds it to the
 * ceiling limiter; the same value is the target of a blend that ends in the zone.
 */
static inline float govDirectInputPct(GovMode mode, float demandPct, float dzMaxPct) {
  if (mode == GovMode::LOWSPEED && demandPct > dzMaxPct) return dzMaxPct;
  return demandPct;
}

/**
 * @brief A brake command holds the direct path at idle only in LOWSPEED (design D8), as it stops
 * the governor in ACTIVE; OFF / NOLIMIT / BYPASS / NOSPEED keep today's behaviour.
 */
static inline bool govDirectHoldsIdle(GovMode mode, bool brakeCommanded) {
  return mode == GovMode::LOWSPEED && brakeCommanded;
}

/** @brief Raw at-idle saturation condition (design D6), before the hold timers. */
static inline bool govSatRaw(float outPct, float speedMs, float spMs, float marginMs) {
  return (outPct <= 0.5f) && (speedMs > spMs + marginMs);
}

// ── Settings validation (ranges common to every vehicle, design D5 / D12) ─────
// Mirrored literals: Constants.h static_asserts that GOV_*_MIN / _MAX match these.
#define GOV_LAW_KP_MIN      0.2f
#define GOV_LAW_KP_MAX      10.0f
#define GOV_LAW_KI_MIN      0.0f
#define GOV_LAW_KI_MAX      5.0f
#define GOV_LAW_ACC_MIN     0.3f
#define GOV_LAW_ACC_MAX     3.0f
#define GOV_LAW_DEC_MIN     0.5f
#define GOV_LAW_DEC_MAX     5.0f
#define GOV_LAW_LAUNCH_MIN  1.0f   // take-over throttle limit (formerly start throttle limit), %
#define GOV_LAW_LAUNCH_MAX  40.0f
#define GOV_LAW_DZ_ENG_MIN  0.5f   // direct-zone engage, m/s (0 = zone off, also valid)
#define GOV_LAW_DZ_ENG_MAX  4.0f
#define GOV_LAW_DZ_REL_MIN  0.0f   // direct-zone release, m/s
#define GOV_LAW_DZ_REL_MAX  3.0f
#define GOV_LAW_DZ_MAX_MIN  5.0f   // direct-zone throttle ceiling, %
#define GOV_LAW_DZ_MAX_MAX  100.0f

static inline bool govInRange(float v, float lo, float hi) {
  return !isnan(v) && v >= lo && v <= hi;
}
static inline bool govKpValid(float v) { return govInRange(v, GOV_LAW_KP_MIN, GOV_LAW_KP_MAX); }
static inline bool govKiValid(float v) { return govInRange(v, GOV_LAW_KI_MIN, GOV_LAW_KI_MAX); }
static inline bool govAccValid(float v) { return govInRange(v, GOV_LAW_ACC_MIN, GOV_LAW_ACC_MAX); }
static inline bool govDecValid(float v) { return govInRange(v, GOV_LAW_DEC_MIN, GOV_LAW_DEC_MAX); }
static inline bool govLaunchValid(float v) {
  return govInRange(v, GOV_LAW_LAUNCH_MIN, GOV_LAW_LAUNCH_MAX);
}
static inline bool govDzEngValid(float v) {
  return v == 0.0f || govInRange(v, GOV_LAW_DZ_ENG_MIN, GOV_LAW_DZ_ENG_MAX);
}
static inline bool govDzRelValid(float v) {
  return govInRange(v, GOV_LAW_DZ_REL_MIN, GOV_LAW_DZ_REL_MAX);
}
static inline bool govDzMaxValid(float v) {
  return govInRange(v, GOV_LAW_DZ_MAX_MIN, GOV_LAW_DZ_MAX_MAX);
}

/** @brief A stored value if valid, else the build's default. */
static inline float govOrDefault(float value, bool (*valid)(float), float def) {
  return valid(value) ? value : def;
}
