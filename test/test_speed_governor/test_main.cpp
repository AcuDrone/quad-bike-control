// Native unit tests for the speed governor law (include/SpeedGovernorLaw.h), changes
// add-speed-governor and add-governor-low-speed-direct-zone. Run: pio test -e native
//
// The closed-loop tests drive the law against a test-only vehicle plant (add-speed-governor design
// D13): first-order speed response toward a static throttle → speed map with a clutch take-up, a
// pure dead time, the throttle quantised exactly as ThrottleController::percentToUs() + the 14-bit
// LEDC duty do, and the speed measured as SpeedSensor does (SensorSim below: pulses counted over
// ≈ 200 ms windows plus jitter). The original plant tests measure with the quad bike's 28.4 mm
// pulses (1990 mm / 70); the direct-zone tests also use the Aztec's 138 mm pulses (2070 mm / 15,
// q = 0.69 m/s). It mirrors the design's scratchpad/twin_sim.py.
//
// The buggy's compiled defaults (kBuggy) are the pilot's FIELD values (add-governor-low-speed-
// direct-zone design D12), not derived from this plant model: the model's buggy plants put the
// ultimate gain at Ku ≈ 3–6 % per m/s and predict hunting at Kp 7.0, which the field does not show.
// The model-based buggy design checks therefore run on kBuggyDesign, the archived design set;
// re-fitting the plant to field data is a follow-up.
#include <unity.h>
#include <math.h>
#include <stdint.h>
#include <vector>
#include "SpeedGovernorLaw.h"

// ── Both vehicles' default sets, as literals ──────────────────────────────────
// kBuggy / kQuad MUST match GOV_*_DEFAULT in aztec's (buggy) and master's (quad bike)
// include/Constants.h. The suite runs on every branch, so both vehicles' plant tests run everywhere
// (design D12). start = the take-over throttle limit (formerly start throttle limit, gov_launch).
struct GovSet { float kp, ki, acc, dec, start; };
static const GovSet kBuggy = {7.0f, 2.0f, 3.0f, 0.5f, 40.0f};    // aztec: field tuning (D12)
static const GovSet kQuad  = {3.0f, 1.0f, 1.0f, 2.5f, 10.0f};    // master, old-board
// The archived buggy MODEL-design set (add-speed-governor D13; the aztec defaults until 1.6.7).
// Kept for the plant-model design checks, which the field values contradict (see the header).
static const GovSet kBuggyDesign = {1.0f, 0.35f, 1.0f, 2.5f, 4.0f};

// Fixed constants mirrored from Constants.h (GOV_STICK_DEADBAND_PCT, GOV_MIN_SETPOINT_MS,
// GOV_STANDSTILL_MS) and the per-vehicle limiter throttle rate default (thr_slew 80 %/s).
static SpeedGovernorParams params(const GovSet& g, float slew = 80.0f) {
    SpeedGovernorParams p;
    p.kpPctPerMs = g.kp;
    p.kiPctSPerMs = g.ki;
    p.accelMs2 = g.acc;
    p.decelMs2 = g.dec;
    p.startCapPct = g.start;
    p.stickDeadbandPct = 5.0f;
    p.minSetpointMs = 1.4f;
    p.standstillMs = 0.05f;
    p.outSlewPctS = slew;
    return p;
}

static const float L10 = 10.0f / 3.6f;

void setUp() {}
void tearDown() {}

// ── Target mapping ────────────────────────────────────────────────────────────
static void test_target_mapping() {
    const SpeedGovernorParams p = params(kQuad);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, govTargetMs(0.0f, L10, p));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, govTargetMs(5.0f, L10, p));
    // 6 % → just above vMin = 1.4 m/s
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 1.4f + (L10 - 1.4f) / 95.0f, govTargetMs(6.0f, L10, p));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, L10, govTargetMs(100.0f, L10, p));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, L10, govTargetMs(150.0f, L10, p));   // never above L
    // Low limit: vMin halves to 0.5 × L
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 1.0f, govTargetMs(5.01f, 2.0f, p));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.0f, govTargetMs(100.0f, 2.0f, p));
    // No limit → 0
    TEST_ASSERT_EQUAL_FLOAT(0.0f, govTargetMs(100.0f, 0.0f, p));
}

// ── Setpoint ramp ─────────────────────────────────────────────────────────────
static void test_ramp_up_down() {
    SpeedGovernorParams p = params(kQuad);
    p.kpPctPerMs = 0.2f; p.kiPctSPerMs = 0.0f;
    SpeedGovernorState s;
    govPrime(s, 0.0f, 2.0f, p.startCapPct);
    govStep(s, p, 100.0f, false, 2.0f, L10, 0.2f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.2f, s.spMs);            // +acc × dt
    govPrime(s, 0.0f, 2.78f, p.startCapPct);
    govStep(s, p, 50.0f, false, 2.78f, L10, 0.2f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.28f, s.spMs);           // −dec × dt
    // A lowered limit only lowers the target; the setpoint follows at dec.
    govPrime(s, 0.0f, 5.0f, p.startCapPct);
    govStep(s, p, 100.0f, false, 5.0f, L10, 0.2f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 4.5f, s.spMs);
    for (int i = 0; i < 20; i++) govStep(s, p, 100.0f, false, 5.0f, L10, 0.2f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, L10, s.spMs);
}

// ── Bumpless prime ────────────────────────────────────────────────────────────
static void test_prime_bumpless() {
    const SpeedGovernorParams p = params(kQuad);
    SpeedGovernorState s;
    govPrime(s, 5.0f, 4.0f, p.startCapPct);
    TEST_ASSERT_TRUE(s.primed);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 4.0f, s.spMs);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 5.0f, s.integPct);
    // First evaluation (dt = 0): output equals the throttle at take-over.
    const float out = govStep(s, p, 100.0f, false, 4.0f, 6.0f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 5.0f, out);
}

// ── Stop ──────────────────────────────────────────────────────────────────────
static void test_stop_immediate() {
    const SpeedGovernorParams p = params(kQuad);
    SpeedGovernorState s;
    govPrime(s, 40.0f, 2.0f, p.startCapPct);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, govStep(s, p, 3.0f, false, 2.0f, L10, 0.04f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, s.integPct);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, s.spMs);
    govPrime(s, 40.0f, 2.0f, p.startCapPct);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, govStep(s, p, 100.0f, true, 2.0f, L10, 0.04f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, s.integPct);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, s.spMs);
}

// ── P and I ───────────────────────────────────────────────────────────────────
static void test_p_and_i() {
    const GovSet g = {1.5f, 0.5f, 1.0f, 2.5f, 10.0f};   // test values
    const SpeedGovernorParams p = params(g, 1000.0f);
    SpeedGovernorState s;
    govPrime(s, 0.0f, 1.78f, p.startCapPct);
    s.spMs = L10;   // setpoint at the target: constant error 1 m/s
    const float v = L10 - 1.0f;
    // First step: output = Kp × e at once (the output rate 1000 %/s does not bind)
    float out = govStep(s, p, 100.0f, false, v, L10, 0.04f);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.5f, out);
    for (int i = 0; i < 24; i++) out = govStep(s, p, 100.0f, false, v, L10, 0.04f);
    // After 1 s: I = 0.5 (the output uses the integrator before each step: one step behind)
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 1.5f + 0.5f, out);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.5f, s.integPct);
}

// ── Speed quantum ─────────────────────────────────────────────────────────────
// One reading step of `quantum` moves the output by Kp × quantum (the output uses the integrator
// as it stood): bound g.kp × quantum + margin. slew = 80 %/s as on the vehicle, or a large value
// to see the unslewed figure.
static float quantumDelta(const GovSet& g, float quantum, float slew = 80.0f) {
    const SpeedGovernorParams p = params(g, slew);
    SpeedGovernorState a, b;
    govPrime(a, 5.0f, 2.70f, p.startCapPct); a.spMs = L10;
    b = a;
    const float oa = govStep(a, p, 100.0f, false, 2.70f, L10, 0.04f);
    const float ob = govStep(b, p, 100.0f, false, 2.70f + quantum, L10, 0.04f);
    return fabsf(oa - ob);
}
static void quantumCheck(const GovSet& g, float quantum) {
    TEST_ASSERT_TRUE(quantumDelta(g, quantum) <= g.kp * quantum + 0.03f);
}
static void test_quantum_step() {
    quantumCheck(kBuggy, 0.142f);         // ≈ 1.0 % with Kp 7.0
    quantumCheck(kBuggyDesign, 0.142f);   // ≈ 0.14 %
    quantumCheck(kQuad, 0.142f);          // ≈ 0.43 %
    // Documented figure (D12 caveat): the Aztec quantum 0.69 m/s is ≈ 4.8 % of throttle at
    // Kp 7.0 (unslewed; at 80 %/s one 40 ms step moves at most 3.2 %).
    const float aztec = quantumDelta(kBuggy, 0.69f, 1000.0f);
    printf("  Aztec quantum 0.69 m/s at Kp %.1f: %.2f %% throttle\n", kBuggy.kp, aztec);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 7.0f * 0.69f, aztec);
    quantumCheck(kBuggy, 0.69f);
}

// ── Anti-windup ───────────────────────────────────────────────────────────────
static void test_antiwindup_high() {
    const SpeedGovernorParams p = params(kQuad, 1000.0f);
    SpeedGovernorState s;
    govPrime(s, 0.0f, 1.0f, p.startCapPct);
    s.integPct = 95.0f; s.spMs = 20.0f;
    float out = 0.0f;
    for (int i = 0; i < 100; i++) out = govStep(s, p, 100.0f, false, 1.0f, 20.0f, 0.04f);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 100.0f, out);
    const float i0 = s.integPct;
    for (int i = 0; i < 100; i++) govStep(s, p, 100.0f, false, 1.0f, 20.0f, 0.04f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, i0, s.integPct);
    TEST_ASSERT_TRUE(s.integPct <= 100.0f);
}

static void test_antiwindup_low() {
    const SpeedGovernorParams p = params(kQuad, 1000.0f);
    SpeedGovernorState s;
    govPrime(s, 0.0f, L10, p.startCapPct);
    s.spMs = L10;
    // Downhill: 1.5 m/s too fast for 10 s → output 0, integrator not below 0
    float out = 1.0f;
    for (int i = 0; i < 250; i++) out = govStep(s, p, 100.0f, false, L10 + 1.5f, L10, 0.04f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, s.integPct);
    // Error turns positive (0.5 m/s): output back at once to Kp × e (one Kp step)
    out = govStep(s, p, 100.0f, false, L10 - 0.5f, L10, 0.04f);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 3.0f * 0.5f, out);
}

// ── Take-over throttle limit (formerly start throttle limit) ──────────────────
static void startCapCheck(const GovSet& g) {
    const SpeedGovernorParams p = params(g);
    SpeedGovernorState s;
    govPrime(s, 0.0f, 0.0f, p.startCapPct);
    float out = 0.0f;
    for (int i = 0; i < 250; i++) {   // 10 s, speed 0, large error
        out = govStep(s, p, 100.0f, false, 0.0f, 30.0f / 3.6f, 0.04f);
        TEST_ASSERT_TRUE(out <= g.start + 1e-4f);
        TEST_ASSERT_TRUE(s.integPct <= g.start + 1e-4f);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, g.start, out);
    // The wheels turn (0.2 m/s): the cap lifts
    for (int i = 0; i < 25; i++) out = govStep(s, p, 100.0f, false, 0.2f, 30.0f / 3.6f, 0.04f);
    TEST_ASSERT_TRUE(out > g.start + 1.0f);
}
static void test_start_cap_standstill() {
    startCapCheck(kBuggy);         // 40 %: after the wheels turn the output exceeds 41 % within 1 s
    startCapCheck(kBuggyDesign);
    startCapCheck(kQuad);
}

static void primeCappedCheck(const GovSet& g) {
    const SpeedGovernorParams p = params(g);
    SpeedGovernorState s;
    govPrime(s, 100.0f, 0.3f, p.startCapPct);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, g.start, s.integPct);
    float prev = govStep(s, p, 100.0f, false, 0.3f, L10, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 100.0f, prev);
    for (int i = 0; i < 50; i++) {
        const float out = govStep(s, p, 100.0f, false, 0.3f, L10, 0.04f);
        TEST_ASSERT_TRUE(prev - out <= 80.0f * 0.04f + 1e-3f);   // falls at ≤ thr_slew
        prev = out;
    }
    // ...and arrives at P + I, bounded by the integrator primed at the take-over limit (not at the
    // inherited 100 %): ≤ start + Kp × e + Ki × e × 2 s with e ≤ L − 0.3 m/s, well below 100 %.
    const float e = L10 - 0.3f;
    TEST_ASSERT_TRUE(prev <= g.start + g.kp * e + g.ki * e * 2.0f + 1.0f);
    TEST_ASSERT_TRUE(prev < 90.0f);
}
static void test_prime_capped() {
    primeCappedCheck(kBuggy);
    primeCappedCheck(kBuggyDesign);
    primeCappedCheck(kQuad);
}

static void test_output_slew() {
    SpeedGovernorParams p = params(kQuad);
    SpeedGovernorState s;
    govPrime(s, 10.0f, 1.0f, p.startCapPct);
    s.spMs = L10;
    govStep(s, p, 100.0f, false, 1.0f, L10, 0.04f);
    const float before = s.outPct;
    p.kpPctPerMs = 10.0f;   // Kp jump → P jumps by ~12 %
    const float after = govStep(s, p, 100.0f, false, 1.0f, L10, 0.04f);
    TEST_ASSERT_TRUE(after - before <= 80.0f * 0.04f + 1e-4f);
    TEST_ASSERT_TRUE(after > before + 3.0f);
}

static void test_dt_cap() {
    const SpeedGovernorParams p = params(kQuad);
    SpeedGovernorState a, b;
    govPrime(a, 0.0f, 2.0f, p.startCapPct);
    b = a;
    govStep(a, p, 100.0f, false, 2.0f, L10, 5.0f);
    govStep(b, p, 100.0f, false, 2.0f, L10, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, b.spMs, a.spMs);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, b.integPct, a.integPct);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, b.outPct, a.outPct);
}

// ── Modes ─────────────────────────────────────────────────────────────────────
static void test_mode_precedence() {
    for (int en = 0; en < 2; en++)
    for (int lim = 0; lim < 2; lim++)
    for (int byp = 0; byp < 2; byp++)
    for (int val = 0; val < 2; val++) {
        const GovMode m = govModeSelect(en, lim ? 2.78f : 0.0f, byp, val);
        GovMode want;
        if (!en) want = GovMode::OFF;
        else if (!lim) want = GovMode::NOLIMIT;
        else if (byp) want = GovMode::BYPASS;
        else if (!val) want = GovMode::NOSPEED;
        else want = GovMode::ACTIVE;
        TEST_ASSERT_EQUAL_UINT8((uint8_t)want, (uint8_t)m);
    }
    TEST_ASSERT_EQUAL_STRING("off", govModeToken(GovMode::OFF));
    TEST_ASSERT_EQUAL_STRING("nolimit", govModeToken(GovMode::NOLIMIT));
    TEST_ASSERT_EQUAL_STRING("bypass", govModeToken(GovMode::BYPASS));
    TEST_ASSERT_EQUAL_STRING("nospeed", govModeToken(GovMode::NOSPEED));
    TEST_ASSERT_EQUAL_STRING("lowspeed", govModeToken(GovMode::LOWSPEED));
    TEST_ASSERT_EQUAL_STRING("active", govModeToken(GovMode::ACTIVE));
    TEST_ASSERT_EQUAL_UINT8((uint8_t)GovMode::NOLIMIT, (uint8_t)govModeSelect(true, NAN, false, true));
}

// Switch OFF = today's path untouched: with the switch off the mode is OFF whatever the limit,
// bypass and speed, and once it is OFF with no blend pending the caller takes the pass-through
// (VehicleController::commandThrottlePct() returns applySpeedLimit(demand) and evaluates nothing
// else). Only a blend out of an earlier ACTIVE, or the first evaluation after the switch went off
// while governing, keeps the governor path.
static void test_switch_off_pass_through() {
    for (int lim = 0; lim < 3; lim++)
    for (int byp = 0; byp < 2; byp++)
    for (int val = 0; val < 2; val++) {
        const float L = (lim == 0) ? 0.0f : (lim == 1 ? 2.78f : NAN);
        TEST_ASSERT_EQUAL_UINT8((uint8_t)GovMode::OFF, (uint8_t)govModeSelect(false, L, byp, val));
    }
    TEST_ASSERT_TRUE(govPassThrough(false, GovMode::OFF, false));     // untouched board: always
    TEST_ASSERT_FALSE(govPassThrough(false, GovMode::OFF, true));     // blend after switching off
    TEST_ASSERT_FALSE(govPassThrough(false, GovMode::ACTIVE, false)); // first call after switch-off
    TEST_ASSERT_FALSE(govPassThrough(true, GovMode::OFF, false));     // switched on
    for (int m = 1; m <= (int)GovMode::ACTIVE; m++) TEST_ASSERT_FALSE(govPassThrough(false, (GovMode)m, false));
}

// ── Hand-over blend ───────────────────────────────────────────────────────────
static float blendTime(float from, float to) {
    float b = from; float t = 0.0f;
    while (!govBlendDone(b, to) && t < 10.0f) { b = govBlendStep(b, to, 80.0f, 0.005f); t += 0.005f; }
    return t;
}
static void test_blend_both_directions() {
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.875f, blendTime(30.0f, 100.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.5f, blendTime(60.0f, 20.0f));
    TEST_ASSERT_TRUE(govBlendDone(50.0f, 50.4f));
    TEST_ASSERT_FALSE(govBlendDone(50.0f, 50.6f));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 33.2f, govBlendStep(30.0f, 100.0f, 80.0f, 0.04f));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 56.8f, govBlendStep(60.0f, 20.0f, 80.0f, 0.04f));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 30.0f + 80.0f, govBlendStep(30.0f, 200.0f, 80.0f, 5.0f));   // dt cap
}

static void test_sat_raw() {
    TEST_ASSERT_TRUE(govSatRaw(0.0f, 3.2f, 2.8f, 0.3f));
    TEST_ASSERT_FALSE(govSatRaw(0.0f, 3.0f, 2.8f, 0.3f));
    TEST_ASSERT_FALSE(govSatRaw(5.0f, 3.2f, 2.8f, 0.3f));
}

static void test_validators() {
    TEST_ASSERT_TRUE(govKpValid(0.2f));  TEST_ASSERT_TRUE(govKpValid(10.0f));
    TEST_ASSERT_FALSE(govKpValid(0.19f)); TEST_ASSERT_FALSE(govKpValid(10.01f)); TEST_ASSERT_FALSE(govKpValid(NAN));
    TEST_ASSERT_TRUE(govKiValid(0.0f));  TEST_ASSERT_TRUE(govKiValid(5.0f));
    TEST_ASSERT_FALSE(govKiValid(-0.01f)); TEST_ASSERT_FALSE(govKiValid(5.01f)); TEST_ASSERT_FALSE(govKiValid(NAN));
    TEST_ASSERT_TRUE(govAccValid(0.3f)); TEST_ASSERT_TRUE(govAccValid(3.0f));
    TEST_ASSERT_FALSE(govAccValid(0.29f)); TEST_ASSERT_FALSE(govAccValid(3.01f)); TEST_ASSERT_FALSE(govAccValid(NAN));
    TEST_ASSERT_TRUE(govDecValid(0.5f)); TEST_ASSERT_TRUE(govDecValid(5.0f));
    TEST_ASSERT_FALSE(govDecValid(0.49f)); TEST_ASSERT_FALSE(govDecValid(5.01f)); TEST_ASSERT_FALSE(govDecValid(NAN));
    TEST_ASSERT_TRUE(govLaunchValid(1.0f)); TEST_ASSERT_TRUE(govLaunchValid(40.0f));
    TEST_ASSERT_FALSE(govLaunchValid(0.5f)); TEST_ASSERT_FALSE(govLaunchValid(41.0f)); TEST_ASSERT_FALSE(govLaunchValid(NAN));
    TEST_ASSERT_EQUAL_FLOAT(3.0f, govOrDefault(NAN, govKpValid, 3.0f));
    TEST_ASSERT_EQUAL_FLOAT(3.0f, govOrDefault(11.0f, govKpValid, 3.0f));
    TEST_ASSERT_EQUAL_FLOAT(2.0f, govOrDefault(2.0f, govKpValid, 3.0f));
    // Every default set passes its validators (the buggy's acc 3.0 / dec 0.5 / limit 40 sit on a
    // range end; the ranges are inclusive).
    const GovSet sets[] = {kBuggy, kQuad, kBuggyDesign};
    for (const GovSet& g : sets) {
        TEST_ASSERT_TRUE(govKpValid(g.kp));
        TEST_ASSERT_TRUE(govKiValid(g.ki));
        TEST_ASSERT_TRUE(govAccValid(g.acc));
        TEST_ASSERT_TRUE(govDecValid(g.dec));
        TEST_ASSERT_TRUE(govLaunchValid(g.start));
    }
    // Direct-zone settings (spec "Direct-zone setting ranges"); defaults 1.8 / 1.0 / 100 both vehicles.
    TEST_ASSERT_TRUE(govDzEngValid(0.0f)); TEST_ASSERT_TRUE(govDzEngValid(0.5f)); TEST_ASSERT_TRUE(govDzEngValid(4.0f));
    TEST_ASSERT_TRUE(govDzEngValid(1.8f));
    TEST_ASSERT_FALSE(govDzEngValid(0.3f)); TEST_ASSERT_FALSE(govDzEngValid(4.1f));
    TEST_ASSERT_FALSE(govDzEngValid(-0.1f)); TEST_ASSERT_FALSE(govDzEngValid(NAN));
    TEST_ASSERT_TRUE(govDzRelValid(0.0f)); TEST_ASSERT_TRUE(govDzRelValid(3.0f)); TEST_ASSERT_TRUE(govDzRelValid(1.0f));
    TEST_ASSERT_FALSE(govDzRelValid(-0.1f)); TEST_ASSERT_FALSE(govDzRelValid(3.1f)); TEST_ASSERT_FALSE(govDzRelValid(NAN));
    TEST_ASSERT_TRUE(govDzMaxValid(5.0f)); TEST_ASSERT_TRUE(govDzMaxValid(100.0f));
    TEST_ASSERT_FALSE(govDzMaxValid(4.0f)); TEST_ASSERT_FALSE(govDzMaxValid(101.0f)); TEST_ASSERT_FALSE(govDzMaxValid(NAN));
}

// ── Defaults at a 10 km/h limit (spec scenario "Default gains at a 10 km/h limit") ──
static void defaultsAt10(const GovSet& g, float pWant) {
    const SpeedGovernorParams p = params(g, 1000.0f);
    SpeedGovernorState s;
    govPrime(s, 0.0f, 0.0f, p.startCapPct);
    s.spMs = L10;
    const float out = govStep(s, p, 100.0f, false, 0.0f, L10, 0.04f);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, pWant, g.kp * L10);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, (pWant < g.start) ? pWant : g.start, out);
}
static void test_defaults_at_10() {
    defaultsAt10(kBuggy, 19.44f);   // 7.0 × 2.78: ≈ 19.5 %, below the 40 % take-over limit
    defaultsAt10(kBuggyDesign, 2.78f);
    defaultsAt10(kQuad, 8.33f);
}

// ══ Closed-loop plant (test only, design D13; mirrors scratchpad/twin_sim.py) ══════════════
struct Pt { float u, v; };
struct Plant { Pt p[6]; };
// take-up, throttle % for 10 / 20 / 30 km/h, then flattening to 25 m/s at 100 %
static Plant mkPlant(float u0, float u10, float u20, float u30) {
    float u45 = u30 + 2.0f * (u30 - u20);
    if (u45 > 90.0f) u45 = 90.0f;
    Plant pl = {{{u0, 0.0f}, {u10, 2.78f}, {u20, 5.56f}, {u30, 8.33f}, {u45, 12.5f}, {100.0f, 25.0f}}};
    return pl;
}
static const Plant BUGGY_DESIGN = mkPlant(1, 3, 6, 10);
static const Plant BUGGY_SHARP  = mkPlant(1, 2, 3.5f, 5.5f);
static const Plant QUAD_DESIGN  = mkPlant(3, 9, 16, 25);
static const Plant QUAD_STEEP   = mkPlant(2, 6, 12, 20);
static const Plant QUAD_SOFT    = mkPlant(3, 15, 26, 38);

static float interp(const Plant& pl, float u) {
    if (u <= pl.p[0].u) return 0.0f;
    for (int i = 0; i < 5; i++) {
        if (u <= pl.p[i + 1].u) {
            return pl.p[i].v + (pl.p[i + 1].v - pl.p[i].v) * (u - pl.p[i].u) / (pl.p[i + 1].u - pl.p[i].u);
        }
    }
    return pl.p[5].v;
}

// Speed measurement as src/SpeedSensor.cpp:128-223 does it (no suspicious-latch): every window of
// 200 ms plus loop jitter, k pulses read k × mm-per-pulse / (time since the last window that saw
// pulses), i.e. divide-by-gap below one pulse per window; after a stale zero the window is the
// sample interval; empty windows decay along lastMoving − 2.2 m/s² × silence, 0 after 2 s.
struct SensorSim {
    double mmPerPulse;
    long lastTotal = 0;
    double lastPulseT = 0.0;
    float meas = 0.0f, lastMoving = 0.0f;
    bool stale = true;
    explicit SensorSim(double mmpp, float v0 = 0.0f)
        : mmPerPulse(mmpp), meas(v0), lastMoving(v0), stale(v0 == 0.0f) {}
    // One sample at time t (s) with the pulse total cnt; dtS = time since the previous sample.
    float sample(double t, long cnt, double dtS) {
        const long delta = cnt - lastTotal; lastTotal = cnt;
        if (delta > 0) {
            double w = t - lastPulseT;
            if (stale || w <= 0) w = dtS;
            meas = (float)(delta * mmPerPulse / 1000.0 / w); lastPulseT = t; stale = false; lastMoving = meas;
        } else if (!stale) {
            const double sil = t - lastPulseT;
            float dec = lastMoving - 2.2f * (float)sil; if (dec < 0) dec = 0;
            if (dec < meas) meas = dec;
            if (sil >= 2.0) { stale = true; meas = 0.0f; }
        }
        return meas;
    }
};
// Float division as the original model had it (bit-identical plant runs).
static const double MMPP_QUAD  = 1990.0f / 70.0f;  // 28.4 mm, q = 0.142 m/s
static const double MMPP_AZTEC = 2070.0f / 15.0f;  // 138 mm,  q = 0.69 m/s
static float quantumOf(double mmpp) { return (float)(mmpp / 200.0); }   // mm per 200 ms = m/s

// Test model of the glue VehicleController::commandThrottlePct() / govSetMode() run (low-speed
// direct zone, add-governor-low-speed-direct-zone D2 / D5–D8): zone selection, prime on entry into
// ACTIVE from the throttle last commanded, the direct path capped at the ceiling with the brake
// hold, and the hand-over blend at thr_slew. The blend decisions and steps are the production
// functions govBlendOnModeChange() / govBlendEval(); as in production the blend's first step (the
// mode change's own evaluation) has dt = 0. `sel` is govModeSelect()'s result (ACTIVE = governed
// conditions, refined by the zone). The ceiling limiter is not modelled: in the zone it is at
// 100 % at the 10 / 20 km/h limits used here (its taper starts at L − 0.56 m/s ≥ 2.2 m/s, above
// the engage speed); in NOSPEED production fails it open, as here.
struct GlueSim {
    GovSet set;
    float slew = 80.0f, eng = 1.8f, rel = 1.0f, dzMax = 100.0f;
    float quantum = 0.69f;
    GovZoneState zone;
    SpeedGovernorState gov;
    GovMode cur = GovMode::OFF;
    bool first = true, active = false, blend = false, blendRise = false;
    float blendPct = 0.0f, lastCmd = 0.0f;
    explicit GlueSim(const GovSet& g) : set(g) {}
    GovMode mode() const { return cur; }
    float step(float stick, bool brake, float speed, float L, float dt, GovMode sel = GovMode::ACTIVE) {
        const SpeedGovernorParams p = params(set, slew);
        GovMode m = sel;
        if (m == GovMode::ACTIVE) {
            const GovZoneThresholds th = govZoneThresholds(eng, rel, L, 1.4f, quantum, 0.75f, 0.75f);
            const bool governed = (cur == GovMode::ACTIVE || cur == GovMode::LOWSPEED);
            const bool entering = first || !governed;
            const bool stop = brake || !(stick > 5.0f);
            if (govZoneStep(zone, eng > 0.0f, entering, speed, stop, th.engageMs, th.releaseMs, 0.6f,
                            entering ? 0.0f : dt))
                m = GovMode::LOWSPEED;
        }
        first = false;
        bool blendStarted = false;
        if (m != cur) {   // govSetMode()
            const GovBlendDecision d = govBlendOnModeChange(cur, m, true, gov.outPct, lastCmd);
            if (d.action == GovBlendAction::CANCEL) {
                blend = false;
            } else if (d.action == GovBlendAction::START) {
                blend = true; blendPct = d.fromPct; blendRise = d.riseOnly; blendStarted = true;
            }
            gov.reset();
            if (m != GovMode::ACTIVE && m != GovMode::LOWSPEED) zone.reset();
            cur = m;
        }
        active = (m == GovMode::ACTIVE);
        float out;
        if (active) {
            float dtg = dt;
            if (!gov.primed) { govPrime(gov, lastCmd, speed, set.start); dtg = 0.0f; }
            out = govStep(gov, p, stick, brake, speed, L, dtg);
        } else {
            float today = govDirectInputPct(m, stick, dzMax);
            if (govDirectHoldsIdle(m, brake)) today = 0.0f;
            out = today;
            if (blend) {
                out = govBlendEval(blend, blendPct, blendRise, today, stick, 5.0f, brake, slew,
                                   blendStarted ? 0.0f : dt).pct;
            }
        }
        lastCmd = out;
        return out;
    }
};

struct SimCfg {
    float limitKmh = 10.0f;
    GovSet set = kQuad;
    Plant plant = QUAD_DESIGN;
    float tau = 3.0f;
    float theta = 0.6f;
    float T = 60.0f;
    float load = 0.0f;            // slope: extra throttle %, whole run
    float stepAtS = -1.0f;        // stick 100 → stepTo at this time (< 0 = never)
    float stepTo = 50.0f;
    float primePct = NAN;         // NaN = start from idle; else take-over throttle
    float v0 = 0.0f;
    float stick = 100.0f;         // stick before stepAtS
    double mmPerPulse = MMPP_QUAD;
    bool zone = false;            // true: GlueSim (direct zone) instead of the bare governor
    float dzEng = 1.8f, dzRel = 1.0f, dzMax = 100.0f;
};
struct Sample { float t, v, meas, sp, out; };
struct SimResult {
    std::vector<Sample> s;   // every 0.1 s
    float maxOutWhileStill = 0.0f;
    float firstOut = NAN;         // output of the first control evaluation
    float maxOutStep = 0.0f;      // largest change of the output between two evaluations
    int modeChanges = 0;          // LOWSPEED <-> ACTIVE changes (zone runs)
    float takeoverT = -1.0f;      // first LOWSPEED -> ACTIVE (zone runs)
};

static SimResult simulate(const SimCfg& c) {
    const double MMPP = c.mmPerPulse;
    const float L = c.limitKmh / 3.6f;
    const double dt = 0.001;
    const SpeedGovernorParams p = params(c.set);
    SpeedGovernorState gs;
    if (isnan(c.primePct)) { gs.reset(); gs.primed = true; }
    bool needPrime = !isnan(c.primePct);
    GlueSim glue(c.set);
    glue.eng = c.dzEng; glue.rel = c.dzRel; glue.dzMax = c.dzMax; glue.quantum = quantumOf(MMPP);
    if (!isnan(c.primePct)) glue.lastCmd = c.primePct;
    double v = c.v0, posMm = 0.0;
    double nextSample = 0.2, lastSampleT = 0.0, ctrlNext = 0.0;
    SensorSim sensor(MMPP, c.v0);
    float meas = c.v0;
    const int delayN = (int)(c.theta / dt + 1);
    std::vector<float> buf(delayN, 0.0f);
    size_t head = 0;
    float servoUs = NAN, uq = 0.0f, lastOut = 0.0f;
    bool haveOut = false, wasActive = false;
    uint32_t rng = 1;
    SimResult r;
    const long steps = (long)(c.T / dt);
    for (long k = 0; k < steps; k++) {
        const double t = k * dt;
        if (t >= ctrlNext) {
            ctrlNext += 0.04;
            const float stick = (c.stepAtS >= 0.0f && t >= c.stepAtS) ? c.stepTo : c.stick;
            float out;
            if (c.zone) {
                out = glue.step(stick, false, meas, L, 0.04f);
                if (glue.active != wasActive) {
                    r.modeChanges++;
                    if (glue.active && r.takeoverT < 0.0f) r.takeoverT = (float)t;
                    wasActive = glue.active;
                }
            } else {
                if (needPrime) { govPrime(gs, c.primePct, meas, p.startCapPct); needPrime = false; }
                out = govStep(gs, p, stick, false, meas, L, 0.04f);
            }
            if (!haveOut) { r.firstOut = out; haveOut = true; }
            else if (fabsf(out - lastOut) > r.maxOutStep) r.maxOutStep = fabsf(out - lastOut);
            lastOut = out;
            const int us = (int)(443.0f * out / 100.0f);
            const int duty = (int)((901 + us) * 16383L / 20000L) - (int)(901 * 16383L / 20000L);
            const float cmdUs = duty * 20000.0f / 16383.0f;
            if (isnan(servoUs)) servoUs = cmdUs;
            servoUs = cmdUs;   // servo dead-band 0 µs
            uq = servoUs / 443.0f * 100.0f;
        }
        // dead time: ring buffer of delayN samples
        const float ua = buf[head];
        buf[head] = (k > 0) ? uq : 0.0f;
        head = (head + 1) % buf.size();
        const float vss = interp(c.plant, ua - c.load);
        v += (vss - v) / c.tau * dt;
        if (v < 0) v = 0;
        posMm += v * dt * 1000.0;
        const long cnt = (long)(posMm / MMPP);
        if (t >= nextSample) {
            // The first window after a stale zero is 0.2 s here, as the original model had it.
            meas = sensor.sample(t, cnt, sensor.stale ? 0.2 : t - lastSampleT);
            lastSampleT = t;
            rng = rng * 1103515245u + 12345u;
            nextSample = t + 0.2 + 0.01 * ((rng >> 16) & 0x7FFF) / 32768.0;
        }
        const float spNow = c.zone ? glue.gov.spMs : gs.spMs;
        if (v <= 0.0 && lastOut > r.maxOutWhileStill) r.maxOutWhileStill = lastOut;
        if (k % 100 == 0) r.s.push_back({(float)t, (float)v, meas, spNow, lastOut});
    }
    return r;
}

struct Summary { float peak, rip, mean, thrpp, t90; };
static Summary summarise(const SimResult& r, float limitKmh, float tail = 25.0f) {
    const float T = r.s.back().t;
    Summary m = {0, 0, 0, 0, -1};
    float vmin = 1e9f, vmax = -1e9f, umin = 1e9f, umax = -1e9f, sum = 0; int n = 0;
    for (const Sample& x : r.s) {
        const float kmh = x.v * 3.6f;
        if (kmh > m.peak) m.peak = kmh;
        if (m.t90 < 0 && kmh >= 0.9f * limitKmh) m.t90 = x.t;
        if (x.t >= T - tail) {
            if (kmh < vmin) vmin = kmh;
            if (kmh > vmax) vmax = kmh;
            if (x.out < umin) umin = x.out;
            if (x.out > umax) umax = x.out;
            sum += kmh; n++;
        }
    }
    m.rip = vmax - vmin; m.mean = sum / n; m.thrpp = umax - umin;
    return m;
}

static Summary run(const SimCfg& c, const char* name) {
    const Summary m = summarise(simulate(c), c.limitKmh);
    printf("  %-40s L%2.0f: peak %5.2f mean %5.2f rip %4.2f thrpp %4.2f t90 %5.1f\n",
           name, c.limitKmh, m.peak, m.mean, m.rip, m.thrpp, m.t90);
    return m;
}

static void designCheck(const GovSet& g, const Plant& pl, float L, float tau, float ripMax,
                        float thrppMax, bool checkMean, const char* name) {
    SimCfg c; c.set = g; c.plant = pl; c.limitKmh = L; c.tau = tau;
    const Summary m = run(c, name);
    TEST_ASSERT_TRUE_MESSAGE(m.peak <= L + 1.0f, name);
    TEST_ASSERT_TRUE_MESSAGE(m.rip <= ripMax, name);
    if (checkMean) TEST_ASSERT_TRUE_MESSAGE(fabsf(m.mean - L) <= 0.3f, name);
    if (thrppMax > 0) TEST_ASSERT_TRUE_MESSAGE(m.thrpp <= thrppMax, name);
}

// Buggy model-design checks: on kBuggyDesign, the set the model was designed for (D12 above).
static void test_cl_buggy_design_10() { designCheck(kBuggyDesign, BUGGY_DESIGN, 10, 3, 1.0f, 1.0f, true, "buggy design set/buggy design"); }
static void test_cl_buggy_design_20() { designCheck(kBuggyDesign, BUGGY_DESIGN, 20, 3, 1.0f, 1.0f, true, "buggy design set/buggy design"); }
static void test_cl_buggy_design_30() { designCheck(kBuggyDesign, BUGGY_DESIGN, 30, 3, 1.0f, 1.0f, true, "buggy design set/buggy design"); }
static void test_cl_buggy_sharp_10() { designCheck(kBuggyDesign, BUGGY_SHARP, 10, 3, 1.0f, -1, false, "buggy design set/buggy sharp"); }
static void test_cl_buggy_sharp_30() { designCheck(kBuggyDesign, BUGGY_SHARP, 30, 3, 1.0f, -1, false, "buggy design set/buggy sharp"); }
static void test_cl_buggy_sharp_fast_10() { designCheck(kBuggyDesign, BUGGY_SHARP, 10, 1.5f, 1.5f, -1, false, "buggy design set/buggy sharp tau1.5"); }

// MODEL-ONLY: the buggy's field defaults (Kp 7.0 / Ki 2.0 / acc 3.0 / dec 0.5 / 40 %) on the buggy
// plant model. Printed, not asserted: the model predicts hunting here (Ku ≈ 3–6 % per m/s), the
// field does not show it (0 → 20 km/h in ≈ 2.5 s, holds 19–22 km/h). Assert once the plant is
// re-fitted to field data (follow-up, add-governor-low-speed-direct-zone D12).
static void test_cl_buggy_field_defaults_model_only() {
    const Plant plants[] = {BUGGY_DESIGN, BUGGY_SHARP};
    const char* names[] = {"buggy field set/buggy design (model only)", "buggy field set/buggy sharp (model only)"};
    for (int i = 0; i < 2; i++) {
        for (float L : {10.0f, 20.0f}) {
            SimCfg c; c.set = kBuggy; c.plant = plants[i]; c.limitKmh = L;
            run(c, names[i]);
        }
    }
    SimCfg z; z.set = kBuggy; z.plant = BUGGY_DESIGN; z.limitKmh = 20.0f; z.zone = true;
    z.mmPerPulse = MMPP_AZTEC;
    run(z, "buggy field set/buggy design, zone, Aztec q (model only)");
}
static void test_cl_quad_design_10() { designCheck(kQuad, QUAD_DESIGN, 10, 3, 1.0f, 1.5f, true, "quad/quad design"); }
static void test_cl_quad_design_20() { designCheck(kQuad, QUAD_DESIGN, 20, 3, 1.0f, 1.5f, true, "quad/quad design"); }
static void test_cl_quad_design_30() { designCheck(kQuad, QUAD_DESIGN, 30, 3, 1.0f, 1.5f, true, "quad/quad design"); }

static void test_cl_quad_steep_fast_10() {
    SimCfg c; c.set = kQuad; c.plant = QUAD_STEEP; c.tau = 1.5f;
    const Summary m = run(c, "quad/quad steep tau1.5");
    TEST_ASSERT_TRUE(m.peak <= 11.0f);
    TEST_ASSERT_TRUE(m.rip <= 1.0f);
}

static void test_cl_quad_soft_10() {
    SimCfg c; c.set = kQuad; c.plant = QUAD_SOFT;
    const Summary m = run(c, "quad/quad soft");
    TEST_ASSERT_TRUE(fabsf(m.mean - 10.0f) <= 0.3f);
    TEST_ASSERT_TRUE(m.t90 >= 0.0f && m.t90 <= 20.0f);
}

static void test_cl_dead_time_0_9() {
    SimCfg c; c.theta = 0.9f;
    c.set = kBuggyDesign; c.plant = BUGGY_DESIGN;
    Summary m = run(c, "buggy design set/buggy design theta0.9");
    TEST_ASSERT_TRUE(m.peak <= 11.0f);
    TEST_ASSERT_TRUE(m.rip <= 1.0f);
    c.set = kQuad; c.plant = QUAD_DESIGN;
    m = run(c, "quad/quad design theta0.9");
    TEST_ASSERT_TRUE(m.peak <= 11.0f);
    TEST_ASSERT_TRUE(m.rip <= 1.0f);
}

// Cross-defaults: the quad's numbers on a sharp buggy hunt — why the D12 build guard exists.
// Note: this is the archived plant model's verdict. The buggy's field defaults (Kp 7.0, above the
// quad's 3.0) hold the speed on the real Aztec, which contradicts the model (add-governor-low-
// speed-direct-zone D12); the assertion documents the model, not the vehicle.
static void test_cl_quad_defaults_on_sharp_buggy() {
    SimCfg c; c.set = kQuad; c.plant = BUGGY_SHARP;
    const Summary m = run(c, "quad set on buggy sharp (cross)");
    TEST_ASSERT_TRUE(m.rip >= 2.5f);
}

// Cross-defaults, the safe direction: the buggy's archived design set (Kp 1.0) on the quad is only
// sluggish. Kept on kBuggyDesign: with the buggy's field set (Kp 7.0, above the quad's own 3.0)
// "only sluggish" no longer holds — on this model it peaks ≈ 11.05 km/h at the 10 km/h limit, just
// over the 11 km/h bound — so the field set is printed, not asserted (D12: model, not field data).
static void test_cl_buggy_defaults_on_quad() {
    SimCfg c; c.set = kBuggyDesign; c.plant = QUAD_DESIGN;
    const Summary m = run(c, "buggy design set on quad design (cross)");
    TEST_ASSERT_TRUE(m.peak <= 11.0f);
    TEST_ASSERT_TRUE(m.rip <= 1.0f);
    TEST_ASSERT_TRUE(fabsf(m.mean - 10.0f) <= 0.5f);
    SimCfg f; f.set = kBuggy; f.plant = QUAD_DESIGN;
    run(f, "buggy field set on quad design (model only)");
}

// Regression documentation: the first draft's Kp 10 / Ki 5 hunts on the buggy design plant.
// Note: the buggy's field defaults Kp 7.0 / Ki 2.0 do not hunt on the real Aztec although this
// model predicts it (add-governor-low-speed-direct-zone D12): the model, not the field, is wrong.
static void test_cl_old_defaults_hunt() {
    SimCfg c; c.set = {10.0f, 5.0f, 1.0f, 2.5f, 30.0f}; c.plant = BUGGY_DESIGN;
    const Summary m = run(c, "old draft 10/5 on buggy design");
    TEST_ASSERT_TRUE(m.rip >= 3.0f);
}

static void takeoverCheck(const GovSet& g, const Plant& pl, float peakMax, const char* name) {
    SimCfg c; c.set = g; c.plant = pl; c.primePct = 100.0f; c.v0 = 0.3f;
    const SimResult r = simulate(c);
    const Summary m = summarise(r, 10.0f);
    printf("  %-40s L10: peak %5.2f\n", name, m.peak);
    TEST_ASSERT_TRUE_MESSAGE(m.peak <= peakMax, name);
    for (const Sample& x : r.s) {
        if (x.t >= 15.0f) TEST_ASSERT_TRUE_MESSAGE(fabsf(x.v * 3.6f - 10.0f) <= 1.0f, name);
    }
}
static void test_cl_takeover_high_throttle() {
    takeoverCheck(kBuggyDesign, BUGGY_DESIGN, 25.0f, "take-over 100 % buggy design set/buggy design");
    takeoverCheck(kQuad, QUAD_DESIGN, 20.0f, "take-over 100 % quad/quad design");
}

static void slopeCheck(const GovSet& g, const Plant& pl, float load, bool moves, const char* name) {
    SimCfg c; c.set = g; c.plant = pl; c.load = load; c.T = 40.0f;
    const SimResult r = simulate(c);
    const Summary m = summarise(r, 10.0f);
    float vmax = 0; for (const Sample& x : r.s) if (x.v > vmax) vmax = x.v;
    printf("  %-40s load +%.0f%%: peak %5.2f, max out still %4.2f\n", name, load, m.peak, r.maxOutWhileStill);
    if (moves) {
        TEST_ASSERT_TRUE_MESSAGE(vmax > 0.05f, name);
        TEST_ASSERT_TRUE_MESSAGE(m.peak <= 11.0f, name);
    } else {
        TEST_ASSERT_TRUE_MESSAGE(vmax == 0.0f, name);
        TEST_ASSERT_TRUE_MESSAGE(r.maxOutWhileStill <= g.start + 1e-3f, name);
    }
}
static void test_cl_slope_start_cap() {
    slopeCheck(kBuggyDesign, BUGGY_DESIGN, 2.0f, true, "slope buggy design set/buggy design");
    slopeCheck(kBuggyDesign, BUGGY_DESIGN, 3.0f, false, "slope buggy design set/buggy design");
    slopeCheck(kQuad, QUAD_DESIGN, 6.0f, true, "slope quad/quad design");
    slopeCheck(kQuad, QUAD_DESIGN, 9.0f, false, "slope quad/quad design");
}

static void stepDownCheck(const GovSet& g, const Plant& pl, const char* name) {
    SimCfg c; c.set = g; c.plant = pl; c.stepAtS = 30.0f; c.stepTo = 50.0f;
    const SimResult r = simulate(c);
    const float L = 10.0f / 3.6f;
    const float vMin = (1.4f < 0.5f * L) ? 1.4f : 0.5f * L;
    const float tgtKmh = (vMin + 45.0f / 95.0f * (L - vMin)) * 3.6f;
    float lo = 1e9f;
    for (const Sample& x : r.s) if (x.t > 30.0f && x.v * 3.6f < lo) lo = x.v * 3.6f;
    printf("  %-40s step 100->50: target %5.2f min %5.2f\n", name, tgtKmh, lo);
    TEST_ASSERT_TRUE_MESSAGE(lo >= tgtKmh - 0.5f, name);
}
static void test_cl_step_down() {
    stepDownCheck(kBuggyDesign, BUGGY_DESIGN, "buggy design set/buggy design");
    stepDownCheck(kQuad, QUAD_DESIGN, "quad/quad design");
}

// ══ Low-speed direct zone (change add-governor-low-speed-direct-zone) ═════════════════════════
static const float L20 = 20.0f / 3.6f;
static const float Q_AZTEC = 2070.0f / 15.0f / 200.0f;   // 0.69 m/s
static const float Q_QUAD  = 1990.0f / 70.0f / 200.0f;   // 0.142 m/s

static GovZoneThresholds zoneTh(float eng, float rel, float limitKmh, float q) {
    return govZoneThresholds(eng, rel, limitKmh / 3.6f, 1.4f, q, 0.75f, 0.75f);
}
// Aztec reading of a window with k pulses lasting windowMs, exactly as SpeedSensor computes it.
static float aztecReading(int k, float windowMs) { return (k * (2070.0f / 15.0f)) / windowMs; }

// Feeds readings one 200 ms window at a time (each reading holds for dt = 0.2 s) at the buggy
// defaults and a 20 km/h limit; returns true = LOWSPEED after the last one.
struct ZoneFeed {
    GovZoneState z;
    bool first = true;
    GovZoneThresholds th = zoneTh(1.8f, 1.0f, 20.0f, Q_AZTEC);
    bool feed(float v, bool stop = false, float dt = 0.2f) {
        const bool d = govZoneStep(z, th.engageMs > 0.0f, first, v, stop, th.engageMs, th.releaseMs,
                                   0.6f, first ? 0.0f : dt);
        first = false;
        return d;
    }
};

// 4.2 Mode selection: entry rule, and zone off = the governor as before.
static void test_zone_entry_rule() {
    const GovZoneThresholds th = zoneTh(1.8f, 1.0f, 20.0f, Q_AZTEC);
    const float below[] = {0.0f, 0.23f, 0.69f, 1.38f, 1.79f};
    const float above[] = {1.8f, 2.07f, 5.0f, 7.0f};   // e.g. a limit appearing at 25 km/h
    for (float v : below) {
        GovZoneState z; z.direct = false;   // whatever was left: entry ignores it
        TEST_ASSERT_TRUE(govZoneStep(z, true, true, v, false, th.engageMs, th.releaseMs, 0.6f, 0.0f));
        GovZoneState z2;
        TEST_ASSERT_TRUE(govZoneStep(z2, true, true, v, true, th.engageMs, th.releaseMs, 0.6f, 0.0f));
    }
    for (float v : above) {
        GovZoneState z;
        TEST_ASSERT_FALSE(govZoneStep(z, true, true, v, false, th.engageMs, th.releaseMs, 0.6f, 0.0f));
        GovZoneState z2;   // a stop request at entry above the engage stays ACTIVE (stop in ACTIVE)
        TEST_ASSERT_FALSE(govZoneStep(z2, true, true, v, true, th.engageMs, th.releaseMs, 0.6f, 0.0f));
    }
    // From every other mode the governed conditions are what govModeSelect() calls ACTIVE; the
    // first pulse after boot (NOSPEED → governed) reads at most one quantum → LOWSPEED.
    TEST_ASSERT_EQUAL_UINT8((uint8_t)GovMode::ACTIVE, (uint8_t)govModeSelect(true, L20, false, true));
    GovZoneState z;
    TEST_ASSERT_TRUE(govZoneStep(z, true, true, aztecReading(1, 200.0f), false, th.engageMs, th.releaseMs, 0.6f, 0.0f));
}

static void test_zone_off_is_previous_behaviour() {
    // eng 0: thresholds 0 / 0 and never direct, whatever the speed, stop, entry or history, so
    // the mode is exactly govModeSelect()'s (ACTIVE in the governed conditions).
    const GovZoneThresholds th = zoneTh(0.0f, 1.0f, 20.0f, Q_AZTEC);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, th.engageMs);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, th.releaseMs);
    GovZoneState z;   // reset() = direct
    const float speeds[] = {0.0f, 0.3f, 0.69f, 1.0f, 2.07f, 8.0f};
    for (int entering = 0; entering < 2; entering++)
    for (int stop = 0; stop < 2; stop++)
    for (float v : speeds) {
        TEST_ASSERT_FALSE(govZoneStep(z, false, entering, v, stop, 1.8f, 1.0f, 0.6f, 0.2f));
        TEST_ASSERT_FALSE(govZoneStep(z, true, entering, v, stop, th.engageMs, th.releaseMs, 0.6f, 0.2f));
    }
    // No limit → 0 / 0 as well (telemetry reports 0).
    const GovZoneThresholds none = zoneTh(1.8f, 1.0f, 0.0f, Q_AZTEC);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, none.engageMs);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, none.releaseMs);
}

// 4.3 Hysteresis without chatter (spec "No chatter on quantised buggy readings").
static void test_zone_no_chatter_quantised() {
    ZoneFeed f;
    const float lowPart[] = {0.0f, 0.69f, 1.38f, 0.69f, 1.38f, 1.38f};
    for (float v : lowPart) TEST_ASSERT_TRUE(f.feed(v));
    TEST_ASSERT_FALSE(f.feed(2.07f));                       // ≥ 3 pulses: ACTIVE
    const float governed[] = {1.38f, 0.69f, 1.38f, 1.38f, 0.69f, 1.38f};
    for (float v : governed) TEST_ASSERT_FALSE(f.feed(v));  // never three in a row below 1.0
    TEST_ASSERT_FALSE(f.feed(0.69f));
    TEST_ASSERT_FALSE(f.feed(0.69f));
    TEST_ASSERT_TRUE(f.feed(0.69f));                        // third consecutive ≤ 1 pulse: 600 ms
    TEST_ASSERT_TRUE(f.feed(1.38f));                        // and LOWSPEED holds below the engage
}

static void test_zone_jitter_between_quanta() {
    // Spec "Thresholds placed between speed quanta": 3 pulses in 200..230 ms engage, 2 never.
    for (float w = 200.0f; w <= 230.01f; w += 5.0f) {
        ZoneFeed f;
        TEST_ASSERT_TRUE(f.feed(0.0f));
        TEST_ASSERT_TRUE_MESSAGE(aztecReading(3, w) >= 1.8f, "3 pulses must reach 1.8");
        TEST_ASSERT_FALSE(f.feed(aztecReading(3, w)));
        ZoneFeed g;
        TEST_ASSERT_TRUE(g.feed(0.0f));
        for (int i = 0; i < 20; i++) TEST_ASSERT_TRUE(g.feed(aztecReading(2, w)));
    }
    // Release side: 2 pulses read ≥ 1.0 up to a 276 ms window (never count), 1 pulse ≤ 0.69 (counts).
    ZoneFeed f;
    f.feed(0.0f); TEST_ASSERT_FALSE(f.feed(2.07f));
    for (int i = 0; i < 30; i++) TEST_ASSERT_FALSE(f.feed(aztecReading(2, 200.0f + (i % 16) * 5.0f)));
    TEST_ASSERT_TRUE(aztecReading(2, 276.0f) >= 1.0f);
    TEST_ASSERT_TRUE(aztecReading(1, 200.0f) <= 0.69f + 1e-6f);
}

static void test_zone_crawl_stays_direct() {
    // Sub-quantum readings at a crawl (0.69 / n: 0.35, 0.23, …) and the decay envelope.
    ZoneFeed f;
    const float crawl[] = {0.0f, 0.69f, 0.35f, 0.23f, 0.17f, 0.35f, 0.69f, 0.46f, 0.0f, 0.23f};
    for (float v : crawl) TEST_ASSERT_TRUE(f.feed(v));
}

static void test_zone_governed_hold_at_vmin_never_releases() {
    // The governor holding ≈ vMin 1.4 m/s reads 1-/2-pulse windows alternately (and 2-pulse runs);
    // with the stick held this must never release, for a long time.
    ZoneFeed f;
    f.feed(0.0f); TEST_ASSERT_FALSE(f.feed(2.07f));
    for (int i = 0; i < 600; i++) {   // 120 s
        const float v = (i % 3 == 2) ? 1.38f : ((i % 2) ? 0.69f : 1.38f);
        TEST_ASSERT_FALSE(f.feed(v));
    }
}

static void test_zone_release_hold() {
    // Three consecutive ≤ 1-pulse windows release (600 ms); two do not. Also with the firmware's
    // finer evaluation rate (40 ms ticks): the hold counts time, not evaluations.
    ZoneFeed f;
    f.feed(0.0f); TEST_ASSERT_FALSE(f.feed(2.07f));
    TEST_ASSERT_FALSE(f.feed(0.69f));
    TEST_ASSERT_FALSE(f.feed(0.25f));    // decay envelope
    TEST_ASSERT_TRUE(f.feed(0.0f));
    ZoneFeed g;
    g.feed(0.0f); TEST_ASSERT_FALSE(g.feed(2.07f, false, 0.04f));
    int ticks = 0;
    while (!g.feed(0.69f, false, 0.04f) && ticks < 100) ticks++;
    TEST_ASSERT_INT_WITHIN(1, 14, ticks);   // ≈ 15 × 40 ms = 600 ms
    // An interruption restarts the hold.
    ZoneFeed h;
    h.feed(0.0f); TEST_ASSERT_FALSE(h.feed(2.07f));
    TEST_ASSERT_FALSE(h.feed(0.69f)); TEST_ASSERT_FALSE(h.feed(0.69f));
    TEST_ASSERT_FALSE(h.feed(1.38f));
    TEST_ASSERT_FALSE(h.feed(0.69f)); TEST_ASSERT_FALSE(h.feed(0.69f));
    TEST_ASSERT_TRUE(h.feed(0.69f));
}

// 4.7 Stop request (stick in the dead-band or brake) in each zone.
static void test_zone_stop_request() {
    // ACTIVE above the engage: stays ACTIVE (the governor stops: idle at once).
    ZoneFeed f;
    f.feed(0.0f); TEST_ASSERT_FALSE(f.feed(2.07f));
    TEST_ASSERT_FALSE(f.feed(2.07f, true));
    const SpeedGovernorParams p = params(kBuggy);
    SpeedGovernorState s; govPrime(s, 30.0f, 2.07f, p.startCapPct);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, govStep(s, p, 0.0f, false, 2.07f, L20, 0.04f));
    // ...and returns to direct at once once the reading is below the engage.
    TEST_ASSERT_TRUE(f.feed(1.63f, true));
    // ACTIVE below the engage: LOWSPEED at once (no hold).
    ZoneFeed g;
    g.feed(0.0f); TEST_ASSERT_FALSE(g.feed(2.07f));
    TEST_ASSERT_FALSE(g.feed(1.38f));
    TEST_ASSERT_TRUE(g.feed(1.38f, true));
    // The next nudge is direct until the engage speed.
    TEST_ASSERT_TRUE(g.feed(0.69f)); TEST_ASSERT_TRUE(g.feed(1.38f)); TEST_ASSERT_FALSE(g.feed(2.07f));
}

// 4.4 Effective thresholds (design D4 / D13 tables).
static void test_zone_thresholds_buggy_table() {
    struct Row { float kmh, eng, rel; };
    const Row rows[] = {{20, 1.80f, 1.00f}, {10, 1.80f, 1.00f}, {7, 1.458f, 0.729f},
                        {5, 1.042f, 0.352f}, {3, 0.625f, 0.0f}};
    for (const Row& r : rows) {
        const GovZoneThresholds t = zoneTh(1.8f, 1.0f, r.kmh, Q_AZTEC);
        TEST_ASSERT_FLOAT_WITHIN(0.005f, r.eng, t.engageMs);
        TEST_ASSERT_FLOAT_WITHIN(0.005f, r.rel, t.releaseMs);
        TEST_ASSERT_TRUE(t.releaseMs <= t.engageMs - Q_AZTEC + 1e-5f || t.releaseMs == 0.0f);
    }
    // Reverse R: the 20 km/h gear ceiling is just another limit — the same thresholds as L / H.
    const GovZoneThresholds r = zoneTh(1.8f, 1.0f, 20.0f, Q_AZTEC);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.8f, r.engageMs);
    // Very low limit (3 km/h): release 0 → no reading returns ACTIVE to direct, only a stop.
    const GovZoneThresholds lo = zoneTh(1.8f, 1.0f, 3.0f, Q_AZTEC);
    GovZoneState z;
    TEST_ASSERT_FALSE(govZoneStep(z, true, true, 0.69f, false, lo.engageMs, lo.releaseMs, 0.6f, 0.0f));
    for (int i = 0; i < 50; i++)
        TEST_ASSERT_FALSE(govZoneStep(z, true, false, 0.0f, false, lo.engageMs, lo.releaseMs, 0.6f, 0.2f));
    TEST_ASSERT_TRUE(govZoneStep(z, true, false, 0.0f, true, lo.engageMs, lo.releaseMs, 0.6f, 0.2f));
}

static void test_zone_thresholds_clamps() {
    // Stored release above the engage / above vMin (spec "Release stays below the governor's
    // lowest setpoint"): clamped at use, the settings are inputs only (never rewritten).
    float storedRel = 3.0f;
    const GovZoneThresholds t = zoneTh(1.8f, storedRel, 10.0f, Q_AZTEC);
    TEST_ASSERT_FLOAT_WITHIN(0.005f, 0.75f * (10.0f / 3.6f) * 0.5f, t.releaseMs);   // 0.75 × vMin 1.39
    TEST_ASSERT_TRUE(t.releaseMs <= t.engageMs - Q_AZTEC + 1e-5f);
    TEST_ASSERT_EQUAL_FLOAT(3.0f, storedRel);
    const GovZoneThresholds u = zoneTh(1.0f, 2.0f, 20.0f, Q_AZTEC);   // release > engage stored
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, u.engageMs);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f - Q_AZTEC, u.releaseMs);
    // A changed calibration (30 pulses/rev: q = 0.345 m/s) moves only the engageEff − q term.
    const float q30 = 2070.0f / 30.0f / 200.0f;
    const GovZoneThresholds a = zoneTh(1.8f, 1.0f, 5.0f, Q_AZTEC);
    const GovZoneThresholds b = zoneTh(1.8f, 1.0f, 5.0f, q30);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, a.engageMs, b.engageMs);
    TEST_ASSERT_FLOAT_WITHIN(0.005f, 0.352f, a.releaseMs);   // engageEff − q bound
    TEST_ASSERT_FLOAT_WITHIN(0.005f, 0.521f, b.releaseMs);   // now 0.75 × vMin binds
    const GovZoneThresholds c20 = zoneTh(1.8f, 1.0f, 20.0f, q30);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, c20.releaseMs);
    TEST_ASSERT_FLOAT_WITHIN(0.005f, 0.28f, zoneTh(1.8f, 1.0f, 3.0f, q30).releaseMs);
}

static void test_zone_thresholds_quad_table() {
    // Design D13 table, q = 0.142 m/s (shared test file: ported as-is).
    struct Row { float kmh, eng, rel; };
    const Row rows[] = {{30, 1.80f, 1.00f}, {20, 1.80f, 1.00f}, {10, 1.80f, 1.00f},
                        {7, 1.458f, 0.729f}, {5, 1.042f, 0.521f}, {3, 0.625f, 0.3125f}};
    for (const Row& r : rows) {
        const GovZoneThresholds t = zoneTh(1.8f, 1.0f, r.kmh, Q_QUAD);
        TEST_ASSERT_FLOAT_WITHIN(0.005f, r.eng, t.engageMs);
        TEST_ASSERT_FLOAT_WITHIN(0.005f, r.rel, t.releaseMs);
    }
}

static void test_zone_quad_quantum() {
    // Quad readings k × 0.142: 12 pulses (1.71) stay direct, 13 (1.85) engage at 200 ms; 8 pulses
    // (1.14) never count toward the release, 7 (0.995) do — three windows of them release.
    GovZoneState z;
    const GovZoneThresholds th = zoneTh(1.8f, 1.0f, 20.0f, Q_QUAD);
    TEST_ASSERT_TRUE(govZoneStep(z, true, true, 0.0f, false, th.engageMs, th.releaseMs, 0.6f, 0.0f));
    TEST_ASSERT_TRUE(govZoneStep(z, true, false, 12 * Q_QUAD, false, th.engageMs, th.releaseMs, 0.6f, 0.2f));
    TEST_ASSERT_FALSE(govZoneStep(z, true, false, 13 * Q_QUAD, false, th.engageMs, th.releaseMs, 0.6f, 0.2f));
    for (int i = 0; i < 30; i++)
        TEST_ASSERT_FALSE(govZoneStep(z, true, false, 8 * Q_QUAD, false, th.engageMs, th.releaseMs, 0.6f, 0.2f));
    TEST_ASSERT_FALSE(govZoneStep(z, true, false, 7 * Q_QUAD, false, th.engageMs, th.releaseMs, 0.6f, 0.2f));
    TEST_ASSERT_FALSE(govZoneStep(z, true, false, 7 * Q_QUAD, false, th.engageMs, th.releaseMs, 0.6f, 0.2f));
    TEST_ASSERT_TRUE(govZoneStep(z, true, false, 7 * Q_QUAD, false, th.engageMs, th.releaseMs, 0.6f, 0.2f));
}

// 4.5 Bumpless hand-over both directions (GlueSim = the commandThrottlePct() glue).
static void handoverInCheck(float stick, const GovSet& g) {
    GlueSim m(g);
    float prev = m.step(stick, false, 0.0f, L20, 0.04f);
    TEST_ASSERT_EQUAL_FLOAT(stick, prev);                     // direct from the first evaluation
    TEST_ASSERT_EQUAL_FLOAT(stick, m.step(stick, false, 1.38f, L20, 0.04f));
    const float first = m.step(stick, false, 2.07f, L20, 0.04f);
    TEST_ASSERT_TRUE(m.active);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, stick, first);            // first output = u0: no step
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, (stick < g.start) ? stick : g.start, m.gov.integPct);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.07f, m.gov.spMs);       // setpoint = measured speed
    prev = first;
    for (int i = 0; i < 100; i++) {
        const float out = m.step(stick, false, 2.07f, L20, 0.04f);
        TEST_ASSERT_TRUE(fabsf(out - prev) <= 80.0f * 0.04f + 1e-3f);
        prev = out;
    }
}
static void test_zone_handover_in_bumpless() {
    handoverInCheck(20.0f, kBuggy);   // below the 40 % take-over limit: integrator = 20
    handoverInCheck(60.0f, kBuggy);   // above it: integrator = 40, output closes at ≤ thr_slew
    handoverInCheck(30.0f, kQuad);    // the quad's 10 %: the accepted sag, still ≤ thr_slew
}

static void test_zone_handover_out_bumpless() {
    // ACTIVE → LOWSPEED on the release hold with the stick held: blend from the governor's output
    // to the direct value at thr_slew, no step; the blend ends on the direct value.
    GlueSim m(kBuggy);
    m.step(50.0f, false, 0.0f, L20, 0.04f);
    m.step(50.0f, false, 2.07f, L20, 0.04f);
    float prev = 0.0f;
    for (int i = 0; i < 50; i++) prev = m.step(50.0f, false, 2.76f, L20, 0.04f);   // governor runs
    TEST_ASSERT_TRUE(m.active);
    bool released = false;
    for (int i = 0; i < 200; i++) {
        const float out = m.step(50.0f, false, 0.69f, L20, 0.04f);
        if (!m.active) released = true;
        TEST_ASSERT_TRUE(fabsf(out - prev) <= 80.0f * 0.04f + 1e-3f);
        prev = out;
    }
    TEST_ASSERT_TRUE(released);
    TEST_ASSERT_FALSE(m.blend);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 50.0f, prev);
    // A stop request below the engage ends ACTIVE at once; a stick in the dead-band ends the
    // blend at once (idle, the operator's closing).
    GlueSim n(kBuggy);
    n.step(30.0f, false, 0.0f, L20, 0.04f);
    n.step(30.0f, false, 2.07f, L20, 0.04f);
    TEST_ASSERT_TRUE(n.active);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, n.step(0.0f, false, 1.38f, L20, 0.04f));
    TEST_ASSERT_FALSE(n.active);
    TEST_ASSERT_EQUAL_FLOAT(25.0f, n.step(25.0f, false, 1.38f, L20, 0.04f));   // next nudge direct
}

// 4.6 Direct-zone ceiling.
static void test_zone_ceiling() {
    TEST_ASSERT_EQUAL_FLOAT(30.0f, govDirectInputPct(GovMode::LOWSPEED, 100.0f, 30.0f));
    TEST_ASSERT_EQUAL_FLOAT(20.0f, govDirectInputPct(GovMode::LOWSPEED, 20.0f, 30.0f));
    TEST_ASSERT_EQUAL_FLOAT(35.0f, govDirectInputPct(GovMode::LOWSPEED, 35.0f, 100.0f));
    const GovMode others[] = {GovMode::OFF, GovMode::NOLIMIT, GovMode::BYPASS, GovMode::NOSPEED, GovMode::ACTIVE};
    for (GovMode m : others) {
        TEST_ASSERT_EQUAL_FLOAT(100.0f, govDirectInputPct(m, 100.0f, 30.0f));
        TEST_ASSERT_FALSE(govDirectHoldsIdle(m, true));
    }
    TEST_ASSERT_TRUE(govDirectHoldsIdle(GovMode::LOWSPEED, true));
    TEST_ASSERT_FALSE(govDirectHoldsIdle(GovMode::LOWSPEED, false));
    // In the glue: 100 % stick, 30 % ceiling → 30 % in LOWSPEED; the governor takes over from 30 %
    // and is not capped by the ceiling in ACTIVE.
    GlueSim m(kBuggy); m.dzMax = 30.0f;
    TEST_ASSERT_EQUAL_FLOAT(30.0f, m.step(100.0f, false, 0.69f, L20, 0.04f));
    const float first = m.step(100.0f, false, 2.07f, L20, 0.04f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 30.0f, first);
    float out = first;
    for (int i = 0; i < 50; i++) out = m.step(100.0f, false, 2.07f, L20, 0.04f);
    TEST_ASSERT_TRUE(out > 30.0f + 5.0f);
}

// 4.7 Brake inside the zone.
static void test_zone_brake_holds_idle() {
    GlueSim m(kBuggy);
    TEST_ASSERT_EQUAL_FLOAT(20.0f, m.step(20.0f, false, 0.69f, L20, 0.04f));
    for (int i = 0; i < 10; i++) TEST_ASSERT_EQUAL_FLOAT(0.0f, m.step(20.0f, true, 0.69f, L20, 0.04f));
    TEST_ASSERT_FALSE(m.active);
    TEST_ASSERT_EQUAL_FLOAT(20.0f, m.step(20.0f, false, 0.69f, L20, 0.04f));   // standing demand returns
    // ACTIVE + brake below the engage → LOWSPEED and idle at once; the web throttle stays closed
    // while the brake lasts.
    GlueSim n(kBuggy);
    n.step(20.0f, false, 0.0f, L20, 0.04f);
    n.step(20.0f, false, 2.07f, L20, 0.04f);
    TEST_ASSERT_TRUE(n.active);
    for (int i = 0; i < 10; i++) TEST_ASSERT_EQUAL_FLOAT(0.0f, n.step(20.0f, true, 1.38f, L20, 0.04f));
    TEST_ASSERT_FALSE(n.active);
}

// Review B1 / B2: leaving LOWSPEED for a non-governed mode blends from the throttle last commanded.
static void test_blend_decision_table() {
    const GovMode exits[] = {GovMode::OFF, GovMode::NOLIMIT, GovMode::NOSPEED};
    for (GovMode to : exits) {
        GovBlendDecision d = govBlendOnModeChange(GovMode::ACTIVE, to, true, 42.0f, 10.0f);
        TEST_ASSERT_EQUAL_UINT8((uint8_t)GovBlendAction::START, (uint8_t)d.action);
        TEST_ASSERT_EQUAL_FLOAT(42.0f, d.fromPct);                    // governor output, unchanged
        TEST_ASSERT_FALSE(d.riseOnly);
        d = govBlendOnModeChange(GovMode::LOWSPEED, to, true, 42.0f, 10.0f);
        TEST_ASSERT_EQUAL_UINT8((uint8_t)GovBlendAction::START, (uint8_t)d.action);
        TEST_ASSERT_EQUAL_FLOAT(10.0f, d.fromPct);                    // throttle last commanded
        TEST_ASSERT_FALSE(d.riseOnly);
        TEST_ASSERT_EQUAL_UINT8((uint8_t)GovBlendAction::KEEP,
                                (uint8_t)govBlendOnModeChange(GovMode::OFF, to == GovMode::OFF ? GovMode::NOSPEED : to, true, 0, 0).action);
    }
    GovBlendDecision d = govBlendOnModeChange(GovMode::ACTIVE, GovMode::LOWSPEED, true, 42.0f, 10.0f);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)GovBlendAction::START, (uint8_t)d.action);
    TEST_ASSERT_EQUAL_FLOAT(42.0f, d.fromPct);
    d = govBlendOnModeChange(GovMode::LOWSPEED, GovMode::BYPASS, true, 42.0f, 10.0f);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)GovBlendAction::START, (uint8_t)d.action);
    TEST_ASSERT_EQUAL_FLOAT(10.0f, d.fromPct);
    TEST_ASSERT_TRUE(d.riseOnly);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)GovBlendAction::CANCEL,
                            (uint8_t)govBlendOnModeChange(GovMode::ACTIVE, GovMode::BYPASS, true, 42, 10).action);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)GovBlendAction::CANCEL,
                            (uint8_t)govBlendOnModeChange(GovMode::OFF, GovMode::BYPASS, true, 42, 10).action);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)GovBlendAction::CANCEL,
                            (uint8_t)govBlendOnModeChange(GovMode::LOWSPEED, GovMode::ACTIVE, true, 42, 10).action);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)GovBlendAction::CANCEL,
                            (uint8_t)govBlendOnModeChange(GovMode::NOSPEED, GovMode::ACTIVE, true, 42, 10).action);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)GovBlendAction::CANCEL,     // govNotEvaluated()
                            (uint8_t)govBlendOnModeChange(GovMode::LOWSPEED, GovMode::OFF, false, 42, 10).action);
}

// Crawl in LOWSPEED at 0.69 m/s (engage 1.8 m/s at L20) for a few evaluations.
static void crawlLowspeed(GlueSim& m, float stick, bool brake = false) {
    for (int i = 0; i < 5; i++) m.step(stick, brake, 0.69f, L20, 0.04f);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)GovMode::LOWSPEED, (uint8_t)m.mode());
}

// Leave LOWSPEED (ceiling 30 %, stick 80 %) for `to`: no upward step, reaches 80 % at thr_slew.
static void exitCeilingCheck(GovMode to) {
    GlueSim m(kBuggy); m.dzMax = 30.0f;
    crawlLowspeed(m, 80.0f);
    TEST_ASSERT_EQUAL_FLOAT(30.0f, m.lastCmd);
    float prev = m.step(80.0f, false, 0.69f, L20, 0.04f, to);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)to, (uint8_t)m.mode());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 30.0f, prev);             // first step dt = 0, as production
    TEST_ASSERT_TRUE(m.blend);
    int n = 0;
    while (m.blend && n < 100) {
        const float out = m.step(80.0f, false, 0.69f, L20, 0.04f, to);
        TEST_ASSERT_TRUE(out >= prev - 1e-4f);
        TEST_ASSERT_TRUE(out - prev <= 80.0f * 0.04f + 1e-3f);
        prev = out; n++;
    }
    TEST_ASSERT_FALSE(m.blend);
    TEST_ASSERT_EQUAL_FLOAT(80.0f, prev);
    TEST_ASSERT_TRUE(n >= 15 && n <= 17);                     // 50 % at 80 %/s = 0.625 s
}
static void test_zone_exit_off_ceiling_blends() { exitCeilingCheck(GovMode::OFF); }
static void test_zone_exit_nospeed_ceiling_blends() { exitCeilingCheck(GovMode::NOSPEED); }
static void test_zone_exit_nolimit_ceiling_blends() { exitCeilingCheck(GovMode::NOLIMIT); }

// Ceiling 100 %: nothing to blend, the new mode's value at once (as before the fix).
static void test_zone_exit_ceiling_100_unchanged() {
    const GovMode exits[] = {GovMode::OFF, GovMode::NOSPEED, GovMode::NOLIMIT};
    for (GovMode to : exits) {
        GlueSim m(kBuggy);
        crawlLowspeed(m, 80.0f);
        TEST_ASSERT_EQUAL_FLOAT(80.0f, m.step(80.0f, false, 0.69f, L20, 0.04f, to));
        TEST_ASSERT_FALSE(m.blend);
        TEST_ASSERT_EQUAL_FLOAT(60.0f, m.step(60.0f, false, 0.69f, L20, 0.04f, to));
    }
}

// Into BYPASS (caller clips the demand to 8.5 %): never above the clip; a clip below the last
// throttle cuts at once; a rise toward it (ceiling 5 %) is at thr_slew.
static void test_zone_exit_bypass_clip() {
    GlueSim m(kBuggy); m.dzMax = 30.0f;
    crawlLowspeed(m, 80.0f);
    TEST_ASSERT_EQUAL_FLOAT(8.5f, m.step(8.5f, false, 0.69f, L20, 0.04f, GovMode::BYPASS));
    TEST_ASSERT_FALSE(m.blend);
    GlueSim n(kBuggy); n.dzMax = 5.0f;
    crawlLowspeed(n, 80.0f);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, n.lastCmd);
    float prev = n.step(8.5f, false, 0.69f, L20, 0.04f, GovMode::BYPASS);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 5.0f, prev);
    for (int i = 0; i < 20; i++) {
        const float out = n.step(8.5f, false, 0.69f, L20, 0.04f, GovMode::BYPASS);
        TEST_ASSERT_TRUE(out <= 8.5f);
        TEST_ASSERT_TRUE(out - prev <= 80.0f * 0.04f + 0.5f);    // + the 0.5 % end snap (govBlendDone)
        prev = out;
    }
    TEST_ASSERT_EQUAL_FLOAT(8.5f, prev);
    TEST_ASSERT_FALSE(n.blend);
    // A lower clip mid-blend cuts at once.
    GlueSim k(kBuggy); k.dzMax = 5.0f;
    crawlLowspeed(k, 80.0f);
    k.step(8.5f, false, 0.69f, L20, 0.04f, GovMode::BYPASS);
    TEST_ASSERT_EQUAL_FLOAT(3.0f, k.step(3.0f, false, 0.69f, L20, 0.04f, GovMode::BYPASS));
    TEST_ASSERT_FALSE(k.blend);
}

// Brake held in LOWSPEED, standing 20 % demand, then the governor goes off / the speed is lost:
// idle while the brake lasts, then back to 20 % at thr_slew (as leaving ACTIVE under a brake did).
static void test_zone_exit_under_brake_holds_idle() {
    const GovMode exits[] = {GovMode::OFF, GovMode::NOSPEED, GovMode::NOLIMIT, GovMode::BYPASS};
    for (GovMode to : exits) {
        GlueSim m(kBuggy);
        crawlLowspeed(m, 20.0f, true);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, m.lastCmd);
        for (int i = 0; i < 10; i++) TEST_ASSERT_EQUAL_FLOAT(0.0f, m.step(20.0f, true, 0.69f, L20, 0.04f, to));
        float prev = 0.0f;
        int n = 0;
        while (n < 50) {
            const float out = m.step(20.0f, false, 0.69f, L20, 0.04f, to);
            TEST_ASSERT_TRUE(out >= prev - 1e-4f);
            TEST_ASSERT_TRUE(out - prev <= 80.0f * 0.04f + 1e-3f);
            prev = out; n++;
            if (!m.blend) break;
        }
        TEST_ASSERT_FALSE(m.blend);
        TEST_ASSERT_EQUAL_FLOAT(20.0f, prev);
        TEST_ASSERT_TRUE(n >= 6);                                  // 20 % at 80 %/s = 0.25 s
    }
}

// Regression: the blend out of ACTIVE into NOSPEED / OFF starts from the governor's last output,
// first step dt = 0, then at thr_slew to the direct value.
static void test_active_exit_blend_unchanged() {
    const GovMode exits[] = {GovMode::NOSPEED, GovMode::OFF};
    for (GovMode to : exits)
    for (float exitStick : {90.0f, 20.0f}) {   // both directions, slewed (add-speed-governor D8)
        GlueSim m(kBuggy);
        m.step(50.0f, false, 0.0f, L20, 0.04f);
        m.step(50.0f, false, 2.07f, L20, 0.04f);
        for (int i = 0; i < 50; i++) m.step(50.0f, false, 2.76f, L20, 0.04f);
        TEST_ASSERT_TRUE(m.active);
        const float govOut = m.gov.outPct;
        TEST_ASSERT_TRUE(fabsf(govOut - exitStick) > 10.0f);      // something to blend
        const float first = m.step(exitStick, false, 2.76f, L20, 0.04f, to);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, govOut, first);            // dt = 0 on the first step
        TEST_ASSERT_TRUE(m.blend);
        float prev = first;
        int n = 0;
        while (m.blend && n < 100) {
            const float out = m.step(exitStick, false, 2.76f, L20, 0.04f, to);
            TEST_ASSERT_FLOAT_WITHIN(80.0f * 0.04f + 0.5f, prev, out);
            prev = out; n++;
        }
        TEST_ASSERT_FALSE(m.blend);
        TEST_ASSERT_EQUAL_FLOAT(exitStick, prev);
        TEST_ASSERT_TRUE(n >= (int)(fabsf(govOut - exitStick) / 3.2f));
    }
}

// 4.8 Closed loop on the buggy plant at Aztec resolution.
static void test_cl_zone_launch_buggy() {
    // From rest, 30 % stick, 20 km/h limit: the throttle is the stick from the first evaluation,
    // the take-over moves the throttle at ≤ thr_slew, no chatter, and the speed settles. Asserted
    // on the model-design set (the plant model's own set, D12); the field set is printed.
    const GovSet sets[] = {kBuggyDesign, kBuggy};
    const char* names[] = {"zone launch 30 % buggy design set (Aztec q)", "zone launch 30 % buggy field set (model only)"};
    for (int i = 0; i < 2; i++) {
        SimCfg c; c.set = sets[i]; c.plant = BUGGY_DESIGN; c.limitKmh = 20.0f; c.stick = 30.0f;
        c.zone = true; c.mmPerPulse = MMPP_AZTEC; c.T = 60.0f;
        const SimResult r = simulate(c);
        const Summary m = summarise(r, c.limitKmh);
        const float tgtKmh = (1.4f + 25.0f / 95.0f * (L20 - 1.4f)) * 3.6f;
        printf("  %-40s first %5.1f take-over %4.2f s, changes %d, max step %4.2f, mean %5.2f (target %5.2f) rip %4.2f\n",
               names[i], r.firstOut, r.takeoverT, r.modeChanges, r.maxOutStep, m.mean, tgtKmh, m.rip);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(30.0f, r.firstOut, names[i]);
        TEST_ASSERT_TRUE_MESSAGE(r.takeoverT > 0.0f, names[i]);
        TEST_ASSERT_TRUE_MESSAGE(r.maxOutStep <= 80.0f * 0.04f + 1e-3f, names[i]);
        if (i == 0) {
            TEST_ASSERT_EQUAL_INT_MESSAGE(1, r.modeChanges, names[i]);   // one take-over, no chatter
            TEST_ASSERT_TRUE_MESSAGE(m.rip <= 1.0f, names[i]);
            TEST_ASSERT_TRUE_MESSAGE(fabsf(m.mean - tgtKmh) <= 0.5f, names[i]);
        }
    }
}

static void test_cl_zone_overshoot_10_documented() {
    // Documentation (design D9): 100 % stick from rest at a 10 km/h limit — the governor takes over
    // at 6.5 km/h from up to 100 % and closes at thr_slew, so the speed can exceed the limit.
    // Peak recorded, not asserted (the field check 6.4 measures it on the vehicle).
    const GovSet sets[] = {kBuggy, kBuggyDesign};
    const char* names[] = {"zone 100 % at L10, buggy field set", "zone 100 % at L10, buggy design set"};
    for (int i = 0; i < 2; i++) {
        for (float dzMax : {100.0f, 30.0f}) {
            SimCfg c; c.set = sets[i]; c.plant = BUGGY_DESIGN; c.limitKmh = 10.0f; c.stick = 100.0f;
            c.zone = true; c.mmPerPulse = MMPP_AZTEC; c.T = 30.0f; c.dzMax = dzMax;
            const SimResult r = simulate(c);
            const Summary m = summarise(r, c.limitKmh);
            float above = 0.0f;
            for (const Sample& x : r.s) if (x.v * 3.6f > 10.0f) above += 0.1f;
            printf("  %-40s ceiling %3.0f %%: peak %5.2f km/h, %4.1f s above 10 km/h\n", names[i], dzMax, m.peak, above);
            // Only the bumpless property is asserted: no throttle step at the take-over.
            TEST_ASSERT_TRUE(r.maxOutStep <= 80.0f * 0.04f + 1e-3f);
        }
    }
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_target_mapping);
    RUN_TEST(test_ramp_up_down);
    RUN_TEST(test_prime_bumpless);
    RUN_TEST(test_stop_immediate);
    RUN_TEST(test_p_and_i);
    RUN_TEST(test_quantum_step);
    RUN_TEST(test_antiwindup_high);
    RUN_TEST(test_antiwindup_low);
    RUN_TEST(test_start_cap_standstill);
    RUN_TEST(test_prime_capped);
    RUN_TEST(test_output_slew);
    RUN_TEST(test_dt_cap);
    RUN_TEST(test_mode_precedence);
    RUN_TEST(test_switch_off_pass_through);
    RUN_TEST(test_blend_both_directions);
    RUN_TEST(test_sat_raw);
    RUN_TEST(test_validators);
    RUN_TEST(test_defaults_at_10);
    RUN_TEST(test_cl_buggy_design_10);
    RUN_TEST(test_cl_buggy_design_20);
    RUN_TEST(test_cl_buggy_design_30);
    RUN_TEST(test_cl_buggy_sharp_10);
    RUN_TEST(test_cl_buggy_sharp_30);
    RUN_TEST(test_cl_buggy_sharp_fast_10);
    RUN_TEST(test_cl_quad_design_10);
    RUN_TEST(test_cl_quad_design_20);
    RUN_TEST(test_cl_quad_design_30);
    RUN_TEST(test_cl_quad_steep_fast_10);
    RUN_TEST(test_cl_quad_soft_10);
    RUN_TEST(test_cl_dead_time_0_9);
    RUN_TEST(test_cl_quad_defaults_on_sharp_buggy);
    RUN_TEST(test_cl_buggy_defaults_on_quad);
    RUN_TEST(test_cl_old_defaults_hunt);
    RUN_TEST(test_cl_takeover_high_throttle);
    RUN_TEST(test_cl_slope_start_cap);
    RUN_TEST(test_cl_step_down);
    RUN_TEST(test_cl_buggy_field_defaults_model_only);
    RUN_TEST(test_zone_entry_rule);
    RUN_TEST(test_zone_off_is_previous_behaviour);
    RUN_TEST(test_zone_no_chatter_quantised);
    RUN_TEST(test_zone_jitter_between_quanta);
    RUN_TEST(test_zone_crawl_stays_direct);
    RUN_TEST(test_zone_governed_hold_at_vmin_never_releases);
    RUN_TEST(test_zone_release_hold);
    RUN_TEST(test_zone_stop_request);
    RUN_TEST(test_zone_thresholds_buggy_table);
    RUN_TEST(test_zone_thresholds_clamps);
    RUN_TEST(test_zone_thresholds_quad_table);
    RUN_TEST(test_zone_quad_quantum);
    RUN_TEST(test_zone_handover_in_bumpless);
    RUN_TEST(test_zone_handover_out_bumpless);
    RUN_TEST(test_zone_ceiling);
    RUN_TEST(test_zone_brake_holds_idle);
    RUN_TEST(test_blend_decision_table);
    RUN_TEST(test_zone_exit_off_ceiling_blends);
    RUN_TEST(test_zone_exit_nospeed_ceiling_blends);
    RUN_TEST(test_zone_exit_nolimit_ceiling_blends);
    RUN_TEST(test_zone_exit_ceiling_100_unchanged);
    RUN_TEST(test_zone_exit_bypass_clip);
    RUN_TEST(test_zone_exit_under_brake_holds_idle);
    RUN_TEST(test_active_exit_blend_unchanged);
    RUN_TEST(test_cl_zone_launch_buggy);
    RUN_TEST(test_cl_zone_overshoot_10_documented);
    return UNITY_END();
}
