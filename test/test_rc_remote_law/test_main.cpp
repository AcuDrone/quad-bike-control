// Native unit tests for the remote buttons / switches law (include/RcRemoteLaw.h,
// change add-rc-channels-remote-buttons). Run: pio test -e native
#include <unity.h>
#include "RcRemoteLaw.h"

void setUp() {}
void tearDown() {}

// ---- Helpers --------------------------------------------------------------------------------

static const uint8_t N_PULSE = 6;    // DS-650 through the PPM encoder
static const uint8_t N_LEVEL = 16;   // TX12 over CRSF

// A DS-650 sample: CH3-CH6 as given, CH9/10/12 absent (the PPM encoder has 6 channels).
static RcSample pulseSample(uint16_t gear, uint16_t ign, uint16_t arm, uint16_t light) {
    RcSample s;
    s.chancount = N_PULSE;
    s.pulse[RC_BTN_GEAR] = gear;
    s.pulse[RC_BTN_IGNITION] = ign;
    s.pulse[RC_BTN_ARM] = arm;
    s.pulse[RC_BTN_LIGHT] = light;
    return s;
}
static RcSample pulseRest() { return pulseSample(1000, 1000, 1000, 1000); }

// A TX12 sample: CH9/10/12 as given, CH3-CH6 at the TX12's constant 1000 µs.
static RcSample levelSample(uint16_t gear, uint16_t ign, uint16_t light) {
    RcSample s;
    s.chancount = N_LEVEL;
    for (uint8_t i = 0; i < RC_BTN_COUNT; i++) s.pulse[i] = 1000;
    s.level[RC_LVL_GEAR] = gear;
    s.level[RC_LVL_IGNITION] = ign;
    s.level[RC_LVL_LIGHT] = light;
    return s;
}

static int anyAction(const RcRemoteEvents& e) {
    int n = 0;
    for (uint8_t i = 0; i < RC_BTN_COUNT; i++) n += e.press[i] ? 1 : 0;
    for (uint8_t i = 0; i < RC_LVL_COUNT; i++) n += e.changed[i] ? 1 : 0;
    return n;
}

// ---- Classification and window --------------------------------------------------------------

static void test_classification() {
    TEST_ASSERT_EQUAL((int)RcRemoteKind::NONE,  (int)rcRemoteKind(0));
    TEST_ASSERT_EQUAL((int)RcRemoteKind::PULSE, (int)rcRemoteKind(1));
    TEST_ASSERT_EQUAL((int)RcRemoteKind::PULSE, (int)rcRemoteKind(6));
    TEST_ASSERT_EQUAL((int)RcRemoteKind::PULSE, (int)rcRemoteKind(8));
    TEST_ASSERT_EQUAL((int)RcRemoteKind::LEVEL, (int)rcRemoteKind(9));
    TEST_ASSERT_EQUAL((int)RcRemoteKind::LEVEL, (int)rcRemoteKind(16));
    TEST_ASSERT_EQUAL((int)RcRemoteKind::LEVEL, (int)rcRemoteKind(18));
    TEST_ASSERT_EQUAL(9, RC_LAW_LEVEL_MIN_CHANCOUNT);
    TEST_ASSERT_EQUAL_STRING("none",  rcRemoteToken(RcRemoteKind::NONE));
    TEST_ASSERT_EQUAL_STRING("pulse", rcRemoteToken(RcRemoteKind::PULSE));
    TEST_ASSERT_EQUAL_STRING("level", rcRemoteToken(RcRemoteKind::LEVEL));
}

static void test_window() {
    TEST_ASSERT_FALSE(rcInWindow(0));
    TEST_ASSERT_FALSE(rcInWindow(879));
    TEST_ASSERT_TRUE(rcInWindow(880));
    TEST_ASSERT_TRUE(rcInWindow(2160));
    TEST_ASSERT_FALSE(rcInWindow(2161));
    TEST_ASSERT_FALSE(rcInWindow(65535));
    // absent is never a position — in particular 0 is never 1100 / L / OFF
    TEST_ASSERT_EQUAL(RC_LAW_ABSENT, rcDecodeGear(0));
    TEST_ASSERT_EQUAL(RC_LAW_ABSENT, rcDecodeIgnition(65535));
    TEST_ASSERT_EQUAL(RC_LAW_ABSENT, rcDecodeSwitch(0));
    TEST_ASSERT_EQUAL(RC_LAW_ABSENT, rcButtonDecode(0));
    TEST_ASSERT_EQUAL(RC_LAW_ABSENT, rcButtonDecode(65535));
}

// The bands (moved from VehicleCommandLaw.h, unchanged).
static void test_band_decode() {
    TEST_ASSERT_EQUAL(RC_LAW_ABSENT, rcDecodeGear(879));
    TEST_ASSERT_EQUAL(RC_LAW_ABSENT, rcDecodeGear(2161));
    TEST_ASSERT_EQUAL(VCMD_GEAR_L, rcDecodeGear(880));
    TEST_ASSERT_EQUAL(VCMD_GEAR_L, rcDecodeGear(1306));
    TEST_ASSERT_EQUAL(VCMD_GEAR_N, rcDecodeGear(1307));
    TEST_ASSERT_EQUAL(VCMD_GEAR_N, rcDecodeGear(1733));
    TEST_ASSERT_EQUAL(VCMD_GEAR_R, rcDecodeGear(1734));
    TEST_ASSERT_EQUAL(VCMD_GEAR_R, rcDecodeGear(2160));
    TEST_ASSERT_EQUAL(VCMD_IGN_OFF, rcDecodeIgnition(880));
    TEST_ASSERT_EQUAL(VCMD_IGN_OFF, rcDecodeIgnition(1200));
    TEST_ASSERT_EQUAL(VCMD_IGN_ACC, rcDecodeIgnition(1201));
    TEST_ASSERT_EQUAL(VCMD_IGN_ACC, rcDecodeIgnition(1520));
    TEST_ASSERT_EQUAL(VCMD_IGN_ON, rcDecodeIgnition(1521));
    TEST_ASSERT_EQUAL(VCMD_IGN_ON, rcDecodeIgnition(2160));
    TEST_ASSERT_EQUAL(RC_LAW_ABSENT, rcDecodeIgnition(870));
    TEST_ASSERT_EQUAL(0, rcDecodeSwitch(1520));
    TEST_ASSERT_EQUAL(1, rcDecodeSwitch(1521));
    TEST_ASSERT_EQUAL(RC_LAW_ABSENT, rcDecodeSwitch(2170));
    TEST_ASSERT_EQUAL(0, rcButtonDecode(1520));
    TEST_ASSERT_EQUAL(1, rcButtonDecode(1521));
    TEST_ASSERT_EQUAL(0, rcButtonDecode(1000));
    TEST_ASSERT_EQUAL(1, rcButtonDecode(2000));
}

// ---- Pulse button ---------------------------------------------------------------------------

static void test_button_press_confirmed() {
    RcButton b;
    b.baseline(1000);
    TEST_ASSERT_FALSE(b.step(2000));   // one sample: not yet
    TEST_ASSERT_TRUE(b.step(2000));    // confirmed: one event
    TEST_ASSERT_FALSE(b.step(2000));
}

static void test_button_glitch() {
    RcButton b;
    b.baseline(1000);
    TEST_ASSERT_FALSE(b.step(1000));
    TEST_ASSERT_FALSE(b.step(2000));
    TEST_ASSERT_FALSE(b.step(1000));
    TEST_ASSERT_FALSE(b.step(1000));
    TEST_ASSERT_EQUAL((int)RcButtonLevel::RELEASED, (int)b.stable);
}

static void test_button_hold_and_release() {
    RcButton b;
    b.baseline(1000);
    int events = 0;
    for (int i = 0; i < 100; i++) events += b.step(2000) ? 1 : 0;
    TEST_ASSERT_EQUAL(1, events);
    // falling edge: nothing
    for (int i = 0; i < 10; i++) TEST_ASSERT_FALSE(b.step(1000));
    TEST_ASSERT_EQUAL((int)RcButtonLevel::RELEASED, (int)b.stable);
    // a new press: one more event
    TEST_ASSERT_FALSE(b.step(2000));
    TEST_ASSERT_TRUE(b.step(2000));
}

static void test_button_absent_in_between() {
    RcButton b;
    b.baseline(1000);
    // absent between released and pressed: neither confirms nor resets the confirmed level
    TEST_ASSERT_FALSE(b.step(0));
    TEST_ASSERT_EQUAL((int)RcButtonLevel::RELEASED, (int)b.stable);
    TEST_ASSERT_FALSE(b.step(2000));
    TEST_ASSERT_FALSE(b.step(0));        // candidate reset, stable unchanged
    TEST_ASSERT_EQUAL((int)RcButtonLevel::RELEASED, (int)b.stable);
    TEST_ASSERT_FALSE(b.step(2000));     // counting again from one
    TEST_ASSERT_TRUE(b.step(2000));
    // absent while pressed: stays pressed, no event; back to 2000: still nothing
    TEST_ASSERT_FALSE(b.step(65535));
    TEST_ASSERT_EQUAL((int)RcButtonLevel::PRESSED, (int)b.stable);
    TEST_ASSERT_FALSE(b.step(2000));
    TEST_ASSERT_FALSE(b.step(2000));
}

static void test_button_baseline_pressed() {
    // Frozen at 2000 µs when the baseline is taken (e.g. a press held through a link loss)
    RcButton b;
    b.baseline(2000);
    for (int i = 0; i < 20; i++) TEST_ASSERT_FALSE(b.step(2000));
    TEST_ASSERT_FALSE(b.step(1000));
    TEST_ASSERT_FALSE(b.step(1000));     // confirmed release, no event
    TEST_ASSERT_FALSE(b.step(2000));
    TEST_ASSERT_TRUE(b.step(2000));      // new press
}

static void test_button_baseline_absent() {
    // Absent at the baseline → UNKNOWN; UNKNOWN → PRESSED is not an event
    RcButton b;
    b.baseline(0);
    TEST_ASSERT_EQUAL((int)RcButtonLevel::UNKNOWN, (int)b.stable);
    TEST_ASSERT_FALSE(b.step(2000));
    TEST_ASSERT_FALSE(b.step(2000));
    TEST_ASSERT_EQUAL((int)RcButtonLevel::PRESSED, (int)b.stable);
    TEST_ASSERT_FALSE(b.step(1000));
    TEST_ASSERT_FALSE(b.step(1000));
    TEST_ASSERT_FALSE(b.step(2000));
    TEST_ASSERT_TRUE(b.step(2000));
}

// ---- Toggle rules ---------------------------------------------------------------------------

static void test_gear_toggle_table() {
    TEST_ASSERT_EQUAL(VCMD_GEAR_R, rcGearToggleTarget((int8_t)VCMD_GEAR_L));
    TEST_ASSERT_EQUAL(VCMD_GEAR_L, rcGearToggleTarget((int8_t)VCMD_GEAR_R));
    TEST_ASSERT_EQUAL(VCMD_GEAR_L, rcGearToggleTarget((int8_t)VCMD_GEAR_N));
    TEST_ASSERT_EQUAL(VCMD_GEAR_R, rcGearToggleTarget((int8_t)VCMD_GEAR_H));
    TEST_ASSERT_EQUAL(VCMD_GEAR_L, rcGearToggleTarget(RC_LAW_GEAR_UNKNOWN));
}

static void test_ignition_is_on() {
    // RelayController::IgnitionState: OFF 0, ACC 1, IGNITION 2, CRANKING 3
    TEST_ASSERT_FALSE(rcIgnitionIsOn(0, false));
    TEST_ASSERT_FALSE(rcIgnitionIsOn(0, true));    // OFF never reads as on
    TEST_ASSERT_FALSE(rcIgnitionIsOn(1, false));   // ACC
    TEST_ASSERT_TRUE(rcIgnitionIsOn(1, true));     // ACC + crank armed = the pre-crank dwell
    TEST_ASSERT_TRUE(rcIgnitionIsOn(2, false));    // IGNITION
    TEST_ASSERT_TRUE(rcIgnitionIsOn(3, false));    // CRANKING
}

// ---- Level switch ---------------------------------------------------------------------------

static void test_level_change_only() {
    RcLevel l;
    l.baseline(rcDecodeIgnition(1000));             // OFF
    for (int i = 0; i < 100; i++) TEST_ASSERT_FALSE(l.step(rcDecodeIgnition(1000)));
    int actions = 0;
    for (int i = 0; i < 100; i++) actions += l.step(rcDecodeIgnition(1900)) ? 1 : 0;
    TEST_ASSERT_EQUAL(1, actions);                  // one change, then constant
    TEST_ASSERT_EQUAL(VCMD_IGN_ON, l.stored);
}

static void test_level_middle_glitch_filtered() {
    RcLevel l;
    l.baseline(rcDecodeGear(1000));                 // L
    TEST_ASSERT_FALSE(l.step(rcDecodeGear(1500)));  // N, one sample on the way
    TEST_ASSERT_FALSE(l.step(rcDecodeGear(2000)));  // R, first sample
    TEST_ASSERT_TRUE(l.step(rcDecodeGear(2000)));   // R confirmed
    TEST_ASSERT_EQUAL(VCMD_GEAR_R, l.stored);
}

static void test_level_absent_not_a_change() {
    RcLevel l;
    l.baseline(rcDecodeIgnition(1000));
    for (int i = 0; i < 5; i++) TEST_ASSERT_FALSE(l.step(rcDecodeIgnition(0)));
    TEST_ASSERT_FALSE(l.step(rcDecodeIgnition(1000)));
    TEST_ASSERT_FALSE(l.step(rcDecodeIgnition(1000)));
    // absent between two samples of a new position resets the confirmation
    TEST_ASSERT_FALSE(l.step(rcDecodeIgnition(1900)));
    TEST_ASSERT_FALSE(l.step(rcDecodeIgnition(0)));
    TEST_ASSERT_FALSE(l.step(rcDecodeIgnition(1900)));
    TEST_ASSERT_TRUE(l.step(rcDecodeIgnition(1900)));
}

static void test_level_first_valid_after_absent_baseline() {
    RcLevel l;
    l.baseline(rcDecodeSwitch(0));                  // absent at the baseline
    TEST_ASSERT_FALSE(l.step(rcDecodeSwitch(1900))); // first valid: stored, no action
    TEST_ASSERT_EQUAL(1, l.stored);
    TEST_ASSERT_FALSE(l.step(rcDecodeSwitch(1900)));
    TEST_ASSERT_FALSE(l.step(rcDecodeSwitch(1000)));
    TEST_ASSERT_TRUE(l.step(rcDecodeSwitch(1000)));  // a real change acts
}

// ---- Whole state: baseline causes -----------------------------------------------------------

static void test_boot_first_sample_is_baseline() {
    // Boot with the TX12 switches in ON (CH10 ON, CH12 ON): no crank, headlight stays off
    RcRemoteState st;
    RcRemoteEvents e = st.step(levelSample(1000, 1900, 1900));
    TEST_ASSERT_TRUE(e.baseline);
    TEST_ASSERT_EQUAL(0, anyAction(e));
    for (int i = 0; i < 50; i++) TEST_ASSERT_EQUAL(0, anyAction(st.step(levelSample(1000, 1900, 1900))));
    TEST_ASSERT_FALSE(st.gearPending);
    // Moving CH10 to OFF and back to ON then acts
    st.step(levelSample(1000, 1000, 1900));
    e = st.step(levelSample(1000, 1000, 1900));
    TEST_ASSERT_TRUE(e.changed[RC_LVL_IGNITION]);
    TEST_ASSERT_EQUAL(VCMD_IGN_OFF, e.value[RC_LVL_IGNITION]);
    st.step(levelSample(1000, 1900, 1900));
    e = st.step(levelSample(1000, 1900, 1900));
    TEST_ASSERT_TRUE(e.changed[RC_LVL_IGNITION]);
    TEST_ASSERT_EQUAL(VCMD_IGN_ON, e.value[RC_LVL_IGNITION]);
}

static void test_rebaseline_failsafe_and_web() {
    const char* causes[] = {"failsafe exit", "web released", "invalid command stream"};
    for (int c = 0; c < 3; c++) {
        RcRemoteState st;
        st.step(levelSample(1000, 1000, 1000));       // boot baseline: L / OFF / light off
        // CH9 L -> N with the engine stopped → pending
        st.step(levelSample(1500, 1000, 1000));
        st.step(levelSample(1500, 1000, 1000));
        TEST_ASSERT_TRUE_MESSAGE(st.gearPending, causes[c]);
        // Switches moved to ON while MAVLink was not in control (rebaseline() every such loop)
        st.rebaseline();
        st.rebaseline();
        TEST_ASSERT_FALSE_MESSAGE(st.gearPending, causes[c]);   // cleared by the baseline request
        RcRemoteEvents e = st.step(levelSample(2000, 1900, 1900));
        TEST_ASSERT_TRUE_MESSAGE(e.baseline, causes[c]);
        TEST_ASSERT_EQUAL_MESSAGE(0, anyAction(e), causes[c]);   // no re-crank, no light, no gear
        for (int i = 0; i < 20; i++) {
            TEST_ASSERT_EQUAL_MESSAGE(0, anyAction(st.step(levelSample(2000, 1900, 1900))), causes[c]);
        }
        TEST_ASSERT_FALSE_MESSAGE(st.gearPending, causes[c]);
    }
}

static void test_stale_then_fresh_is_baseline() {
    RcRemoteState st;
    st.step(pulseRest());
    // a confirmed press works before the loss
    st.step(pulseSample(1000, 1000, 1000, 2000));
    TEST_ASSERT_TRUE(st.step(pulseSample(1000, 1000, 1000, 2000)).press[RC_BTN_LIGHT]);
    st.step(pulseRest());
    st.step(pulseRest());
    st.onStale();
    TEST_ASSERT_EQUAL((int)RcRemoteKind::NONE, (int)st.kind);
    // back with CH4 frozen at 2000: baseline, then no event from the held value
    RcRemoteEvents e = st.step(pulseSample(1000, 2000, 1000, 1000));
    TEST_ASSERT_TRUE(e.baseline);
    TEST_ASSERT_EQUAL(0, anyAction(e));
    for (int i = 0; i < 20; i++) TEST_ASSERT_EQUAL(0, anyAction(st.step(pulseSample(1000, 2000, 1000, 1000))));
    // its return to 1000 causes nothing either
    for (int i = 0; i < 5; i++) TEST_ASSERT_EQUAL(0, anyAction(st.step(pulseRest())));
}

static void test_stale_clears_pending_gear() {
    RcRemoteState st;
    st.step(levelSample(1500, 1000, 1000));
    st.step(levelSample(1000, 1000, 1000));
    st.step(levelSample(1000, 1000, 1000));
    TEST_ASSERT_TRUE(st.gearPending);
    st.onStale();
    TEST_ASSERT_FALSE(st.gearPending);
}

static void test_kind_change_level_to_pulse() {
    // TX12 with CH9 in R and the gear R, then the autopilot switches to the DS-650
    RcRemoteState st;
    st.step(levelSample(2000, 1900, 1000));
    st.step(levelSample(1500, 1900, 1000));    // pending N
    st.step(levelSample(1500, 1900, 1000));
    TEST_ASSERT_TRUE(st.gearPending);
    RcRemoteEvents e = st.step(pulseRest());   // chancount 16 → 6, CH3-CH6 1000 µs
    TEST_ASSERT_EQUAL((int)RcRemoteKind::PULSE, (int)e.kind);
    TEST_ASSERT_TRUE(e.baseline);
    TEST_ASSERT_EQUAL(0, anyAction(e));
    TEST_ASSERT_FALSE(st.gearPending);         // cleared by the kind change
    for (int i = 0; i < 10; i++) TEST_ASSERT_EQUAL(0, anyAction(st.step(pulseRest())));
}

static void test_kind_change_pulse_to_level() {
    // DS-650 active, vehicle R / ignition ON / light on; TX12 appears with L / OFF / light OFF
    RcRemoteState st;
    st.step(pulseRest());
    st.step(pulseRest());
    RcRemoteEvents e = st.step(levelSample(1000, 1000, 1000));
    TEST_ASSERT_EQUAL((int)RcRemoteKind::LEVEL, (int)e.kind);
    TEST_ASSERT_TRUE(e.baseline);
    TEST_ASSERT_EQUAL(0, anyAction(e));
    for (int i = 0; i < 10; i++) TEST_ASSERT_EQUAL(0, anyAction(st.step(levelSample(1000, 1000, 1000))));
    TEST_ASSERT_FALSE(st.gearPending);
}

static void test_none_runs_nothing() {
    RcRemoteState st;
    RcSample s = pulseSample(2000, 2000, 2000, 2000);
    s.chancount = 0;
    for (int i = 0; i < 10; i++) {
        RcRemoteEvents e = st.step(s);
        TEST_ASSERT_EQUAL((int)RcRemoteKind::NONE, (int)e.kind);
        TEST_ASSERT_FALSE(e.baseline);
        TEST_ASSERT_EQUAL(0, anyAction(e));
    }
    // a remote appearing: its first sample is a baseline
    TEST_ASSERT_TRUE(st.step(pulseRest()).baseline);
}

// ---- Whole state: decoders per remote -------------------------------------------------------

static void test_pulse_press_events() {
    RcRemoteState st;
    st.step(pulseRest());   // baseline
    const uint16_t idx[RC_BTN_COUNT] = {RC_BTN_GEAR, RC_BTN_IGNITION, RC_BTN_ARM, RC_BTN_LIGHT};
    for (uint8_t b = 0; b < RC_BTN_COUNT; b++) {
        RcSample p = pulseRest();
        p.pulse[idx[b]] = 2000;
        TEST_ASSERT_EQUAL(0, anyAction(st.step(p)));
        RcRemoteEvents e = st.step(p);
        TEST_ASSERT_EQUAL(1, anyAction(e));
        TEST_ASSERT_TRUE(e.press[idx[b]]);
        TEST_ASSERT_EQUAL(0, anyAction(st.step(p)));    // hold
        TEST_ASSERT_EQUAL(0, anyAction(st.step(pulseRest())));
        TEST_ASSERT_EQUAL(0, anyAction(st.step(pulseRest())));   // falling edge
    }
}

static void test_level_remote_ignores_ch3_to_ch6() {
    RcRemoteState st;
    st.step(levelSample(1000, 1000, 1000));
    for (int i = 0; i < 20; i++) {
        RcSample s = levelSample(1000, 1000, 1000);
        const uint16_t v = (i / 2) % 2 ? 2000 : 1000;   // CH3-CH6 toggling in pairs
        for (uint8_t b = 0; b < RC_BTN_COUNT; b++) s.pulse[b] = v;
        TEST_ASSERT_EQUAL(0, anyAction(st.step(s)));
    }
}

static void test_pulse_remote_ignores_ch9_to_ch12() {
    RcRemoteState st;
    st.step(pulseRest());
    for (int i = 0; i < 20; i++) {
        RcSample s = pulseRest();
        const uint16_t v = (i / 2) % 2 ? 2000 : 1000;
        for (uint8_t l = 0; l < RC_LVL_COUNT; l++) s.level[l] = v;
        TEST_ASSERT_EQUAL(0, anyAction(st.step(s)));
    }
    TEST_ASSERT_FALSE(st.gearPending);
}

static void test_level_gear_pending() {
    RcRemoteState st;
    st.step(levelSample(1500, 1000, 1000));   // N baseline
    // N → L with the engine stopped: pending L
    st.step(levelSample(1000, 1000, 1000));
    RcRemoteEvents e = st.step(levelSample(1000, 1000, 1000));
    TEST_ASSERT_TRUE(e.changed[RC_LVL_GEAR]);
    TEST_ASSERT_TRUE(st.gearPending);
    TEST_ASSERT_EQUAL(VCMD_GEAR_L, st.pendingGear);
    // constant switch: still pending, no new change
    for (int i = 0; i < 10; i++) TEST_ASSERT_EQUAL(0, anyAction(st.step(levelSample(1000, 1000, 1000))));
    TEST_ASSERT_TRUE(st.gearPending);
    // an accepted GCS gear / pulse press cancels it
    st.onGearAccepted();
    TEST_ASSERT_FALSE(st.gearPending);
    for (int i = 0; i < 10; i++) st.step(levelSample(1000, 1000, 1000));
    TEST_ASSERT_FALSE(st.gearPending);
    // a later change re-creates / replaces it
    st.step(levelSample(2000, 1000, 1000));
    st.step(levelSample(2000, 1000, 1000));
    TEST_ASSERT_TRUE(st.gearPending);
    TEST_ASSERT_EQUAL(VCMD_GEAR_R, st.pendingGear);
    st.step(levelSample(1500, 1000, 1000));
    st.step(levelSample(1500, 1000, 1000));
    TEST_ASSERT_EQUAL(VCMD_GEAR_N, st.pendingGear);
    // absent channel keeps it
    st.step(levelSample(0, 1000, 1000));
    TEST_ASSERT_TRUE(st.gearPending);
    // applied
    st.gearDone();
    TEST_ASSERT_FALSE(st.gearPending);
    // RC never selects H
    for (uint16_t us = 880; us <= 2160; us += 8) TEST_ASSERT_NOT_EQUAL(VCMD_GEAR_H, rcDecodeGear(us));
}

static void test_level_light_after_gcs_command() {
    // CH12 stays OFF, a GCS headlight ON is accepted: the headlight stays on
    RcRemoteState st;
    st.step(levelSample(1000, 1000, 1000));
    bool light = false;
    light = true;   // GCS ON
    for (int i = 0; i < 50; i++) {
        RcRemoteEvents e = st.step(levelSample(1000, 1000, 1000));
        if (e.changed[RC_LVL_LIGHT]) light = (e.value[RC_LVL_LIGHT] == 1);
    }
    TEST_ASSERT_TRUE(light);
    // the switch then moves OFF → ON → OFF: the headlight follows (on, then off)
    for (int i = 0; i < 2; i++) {
        RcRemoteEvents e = st.step(levelSample(1000, 1000, 1900));
        if (e.changed[RC_LVL_LIGHT]) light = (e.value[RC_LVL_LIGHT] == 1);
    }
    TEST_ASSERT_TRUE(light);
    for (int i = 0; i < 2; i++) {
        RcRemoteEvents e = st.step(levelSample(1000, 1000, 1000));
        if (e.changed[RC_LVL_LIGHT]) light = (e.value[RC_LVL_LIGHT] == 1);
    }
    TEST_ASSERT_FALSE(light);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_classification);
    RUN_TEST(test_window);
    RUN_TEST(test_band_decode);
    RUN_TEST(test_button_press_confirmed);
    RUN_TEST(test_button_glitch);
    RUN_TEST(test_button_hold_and_release);
    RUN_TEST(test_button_absent_in_between);
    RUN_TEST(test_button_baseline_pressed);
    RUN_TEST(test_button_baseline_absent);
    RUN_TEST(test_gear_toggle_table);
    RUN_TEST(test_ignition_is_on);
    RUN_TEST(test_level_change_only);
    RUN_TEST(test_level_middle_glitch_filtered);
    RUN_TEST(test_level_absent_not_a_change);
    RUN_TEST(test_level_first_valid_after_absent_baseline);
    RUN_TEST(test_boot_first_sample_is_baseline);
    RUN_TEST(test_rebaseline_failsafe_and_web);
    RUN_TEST(test_stale_then_fresh_is_baseline);
    RUN_TEST(test_stale_clears_pending_gear);
    RUN_TEST(test_kind_change_level_to_pulse);
    RUN_TEST(test_kind_change_pulse_to_level);
    RUN_TEST(test_none_runs_nothing);
    RUN_TEST(test_pulse_press_events);
    RUN_TEST(test_level_remote_ignores_ch3_to_ch6);
    RUN_TEST(test_pulse_remote_ignores_ch9_to_ch12);
    RUN_TEST(test_level_gear_pending);
    RUN_TEST(test_level_light_after_gcs_command);
    return UNITY_END();
}
