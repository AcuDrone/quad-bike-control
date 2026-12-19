// BrakeLaw.h — brake full travel time / hold drive arithmetic and validation
// (change add-brake-tuning-card) and the retract time bound (change
// add-brake-current-contact-control, stage 1).
//
// NO Arduino / Constants.h dependency: this header is compiled by the native unit
// tests (test/test_brake_law). VehicleController owns the brake estimate, the timing
// and the per-vehicle values (NVS "brake"); this file is only the arithmetic.
// The literals below MUST match include/Constants.h:
//   BRAKE_TRAVEL_MS_MIN 1000, BRAKE_TRAVEL_MS_MAX 3000, BRAKE_FULL_TRAVEL_TIME 1500,
//   BRAKE_HOLD_PWM_MIN 0, BRAKE_HOLD_PWM_MAX 100, BRAKE_HOLD_SPEED 30,
//   BRAKE_RETRACT_LIMIT_FACTOR 2.
#pragma once

#include <stdint.h>

static const int32_t BRAKE_LAW_TRAVEL_MS_MIN     = 1000;   // BRAKE_TRAVEL_MS_MIN
static const int32_t BRAKE_LAW_TRAVEL_MS_MAX     = 3000;   // BRAKE_TRAVEL_MS_MAX
static const int32_t BRAKE_LAW_TRAVEL_MS_DEFAULT = 1500;   // BRAKE_FULL_TRAVEL_TIME
static const int32_t BRAKE_LAW_HOLD_PWM_MIN      = 0;      // BRAKE_HOLD_PWM_MIN
static const int32_t BRAKE_LAW_HOLD_PWM_MAX      = 100;    // BRAKE_HOLD_PWM_MAX
static const int32_t BRAKE_LAW_HOLD_PWM_DEFAULT  = 30;     // BRAKE_HOLD_SPEED

// Estimate rate at full drive (±255): 100 % over the full travel time, in %/ms.
// The caller multiplies by |speed| / 255. A non-positive travel time falls back to the default
// (never a division by zero).
inline float brakeRatePctPerMs(int32_t travelMs) {
  if (travelMs <= 0) travelMs = BRAKE_LAW_TRAVEL_MS_DEFAULT;
  return 100.0f / (float)travelMs;
}

inline bool brakeTravelMsValid(int32_t ms) {
  return ms >= BRAKE_LAW_TRAVEL_MS_MIN && ms <= BRAKE_LAW_TRAVEL_MS_MAX;
}

inline bool brakeHoldPwmValid(int32_t pwm) {
  return pwm >= BRAKE_LAW_HOLD_PWM_MIN && pwm <= BRAKE_LAW_HOLD_PWM_MAX;
}

// NVS load helpers: a stored value outside its range is replaced by the default
// (the caller logs it and never rewrites the stored value).
inline int32_t brakeTravelMsOrDefault(int32_t stored) {
  return brakeTravelMsValid(stored) ? stored : BRAKE_LAW_TRAVEL_MS_DEFAULT;
}

inline int32_t brakeHoldPwmOrDefault(int32_t stored) {
  return brakeHoldPwmValid(stored) ? stored : BRAKE_LAW_HOLD_PWM_DEFAULT;
}

// Retract time bound (change add-brake-current-contact-control, design D15, owner decision 9):
// every retraction toward target 0 ends at the latest BRAKE_LAW_RETRACT_LIMIT_FACTOR × travel_ms
// after it started, without relying on the In5 sensor (broken on the quad). The literal MUST
// match include/Constants.h BRAKE_RETRACT_LIMIT_FACTOR (static_assert in VehicleController.cpp).
static const int32_t BRAKE_LAW_RETRACT_LIMIT_FACTOR = 2;   // BRAKE_RETRACT_LIMIT_FACTOR

// Bound in ms for a travel time; a non-positive travel time uses the default (as the rate does).
inline uint32_t brakeRetractLimitMs(int32_t travelMs) {
  if (travelMs <= 0) travelMs = BRAKE_LAW_TRAVEL_MS_DEFAULT;
  return (uint32_t)BRAKE_LAW_RETRACT_LIMIT_FACTOR * (uint32_t)travelMs;
}

// True once the retraction started at startMs has run for the whole bound. Wrap-safe: the
// unsigned difference stays correct across the 32-bit millis() rollover.
inline bool brakeRetractTimedOut(uint32_t startMs, uint32_t nowMs, int32_t travelMs) {
  return (uint32_t)(nowMs - startMs) >= brakeRetractLimitMs(travelMs);
}
