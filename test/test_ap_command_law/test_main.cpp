// Native unit tests for the outbound autopilot command tracker (include/AutopilotCommandLaw.h,
// change add-rc-channels-remote-buttons, design D6). Run: pio test -e native
#include <unity.h>
#include "AutopilotCommandLaw.h"

void setUp() {}
void tearDown() {}

static const uint16_t CMD_ARM = 400;   // MAV_CMD_COMPONENT_ARM_DISARM

// Drive tick() from t0 to t1 in 10 ms steps; returns the number of RESENDs, stops at DONE.
static int run(ApCmdTracker& t, uint32_t from, uint32_t to, bool linkUp, bool& done, uint32_t& doneAt) {
    int resends = 0;
    done = false;
    for (uint32_t now = from; (uint32_t)(now - from) <= (uint32_t)(to - from); now += 10) {
        const ApCmdStep st = t.tick(now, linkUp);
        if (st == ApCmdStep::RESEND) resends++;
        if (st == ApCmdStep::DONE) {
            done = true;
            doneAt = now;
            return resends;
        }
    }
    return resends;
}

static void test_accepted_first_try() {
    ApCmdTracker t;
    TEST_ASSERT_TRUE(t.start(CMD_ARM, 1, 1000));
    TEST_ASSERT_EQUAL(0, t.confirmation());
    TEST_ASSERT_EQUAL((int)ApCmdStep::NONE, (int)t.tick(1200, true));
    TEST_ASSERT_EQUAL((int)ApCmdStep::DONE, (int)t.onAck(true, CMD_ARM, 1, 25, AP_LAW_MAV_RESULT_ACCEPTED, 1300));
    TEST_ASSERT_FALSE(t.busy());
    TEST_ASSERT_EQUAL((int)ApCmdResult::ACCEPTED, (int)t.outcome().result);
    TEST_ASSERT_EQUAL(1, t.outcome().tries);
    TEST_ASSERT_EQUAL(1, t.outcome().token);
    TEST_ASSERT_EQUAL(CMD_ARM, t.outcome().command);
    TEST_ASSERT_EQUAL_STRING("accepted", apCmdResultToken(t.outcome().result));
    TEST_ASSERT_EQUAL_STRING("ACCEPTED", apCmdResultName(t.outcome().result));
    // nothing more happens afterwards
    TEST_ASSERT_EQUAL((int)ApCmdStep::NONE, (int)t.tick(5000, true));
}

static void test_rejections_no_retry() {
    const uint8_t res[] = {AP_LAW_MAV_RESULT_DENIED, AP_LAW_MAV_RESULT_TEMPORARILY_REJECTED,
                           AP_LAW_MAV_RESULT_FAILED, AP_LAW_MAV_RESULT_UNSUPPORTED,
                           AP_LAW_MAV_RESULT_CANCELLED};
    const ApCmdResult exp[] = {ApCmdResult::DENIED, ApCmdResult::TEMP_REJECTED, ApCmdResult::FAILED,
                               ApCmdResult::UNSUPPORTED, ApCmdResult::CANCELLED};
    const char* tok[] = {"denied", "temp_rejected", "failed", "unsupported", "cancelled"};
    for (int i = 0; i < 5; i++) {
        ApCmdTracker t;
        t.start(CMD_ARM, 1, 0);
        TEST_ASSERT_EQUAL((int)ApCmdStep::DONE, (int)t.onAck(true, CMD_ARM, 1, 25, res[i], 100));
        TEST_ASSERT_EQUAL_MESSAGE((int)exp[i], (int)t.outcome().result, tok[i]);
        TEST_ASSERT_EQUAL(1, t.outcome().tries);
        TEST_ASSERT_EQUAL_STRING(tok[i], apCmdResultToken(t.outcome().result));
        bool done = false;
        uint32_t at = 0;
        TEST_ASSERT_EQUAL(0, run(t, 100, 5000, true, done, at));   // never resent
        TEST_ASSERT_FALSE(done);
    }
}

static void test_two_timeouts_then_accepted() {
    ApCmdTracker t;
    t.start(CMD_ARM, 0, 0);
    TEST_ASSERT_EQUAL(0, t.confirmation());
    TEST_ASSERT_EQUAL((int)ApCmdStep::NONE, (int)t.tick(499, true));
    TEST_ASSERT_EQUAL((int)ApCmdStep::RESEND, (int)t.tick(500, true));
    TEST_ASSERT_EQUAL(1, t.confirmation());
    TEST_ASSERT_EQUAL((int)ApCmdStep::NONE, (int)t.tick(999, true));
    TEST_ASSERT_EQUAL((int)ApCmdStep::RESEND, (int)t.tick(1000, true));
    TEST_ASSERT_EQUAL(2, t.confirmation());
    TEST_ASSERT_EQUAL((int)ApCmdStep::DONE, (int)t.onAck(true, CMD_ARM, 1, 25, AP_LAW_MAV_RESULT_ACCEPTED, 1200));
    TEST_ASSERT_EQUAL((int)ApCmdResult::ACCEPTED, (int)t.outcome().result);
    TEST_ASSERT_EQUAL(3, t.outcome().tries);
    TEST_ASSERT_EQUAL(0, t.outcome().token);
}

static void test_three_timeouts() {
    ApCmdTracker t;
    t.start(CMD_ARM, 1, 0);
    bool done = false;
    uint32_t at = 0;
    TEST_ASSERT_EQUAL(2, run(t, 0, 5000, true, done, at));   // sends 2 and 3
    TEST_ASSERT_TRUE(done);
    TEST_ASSERT_EQUAL_UINT32(1500, at);
    TEST_ASSERT_EQUAL((int)ApCmdResult::TIMEOUT, (int)t.outcome().result);
    TEST_ASSERT_EQUAL(3, t.outcome().tries);
    TEST_ASSERT_EQUAL_STRING("timeout", apCmdResultToken(t.outcome().result));
    TEST_ASSERT_FALSE(t.busy());
}

static void test_in_progress_extends() {
    ApCmdTracker t;
    t.start(CMD_ARM, 1, 0);
    // IN_PROGRESS every 400 ms: no resend, ended at 3000 ms after the first send
    uint32_t doneAt = 0;
    int resends = 0;
    for (uint32_t now = 0; now <= 5000; now += 10) {
        if (now > 0 && now % 400 == 0) {
            TEST_ASSERT_EQUAL((int)ApCmdStep::NONE,
                              (int)t.onAck(true, CMD_ARM, 1, 25, AP_LAW_MAV_RESULT_IN_PROGRESS, now));
        }
        const ApCmdStep st = t.tick(now, true);
        if (st == ApCmdStep::RESEND) resends++;
        if (st == ApCmdStep::DONE) {
            doneAt = now;
            break;
        }
    }
    TEST_ASSERT_EQUAL(0, resends);
    TEST_ASSERT_EQUAL_UINT32(3000, doneAt);
    TEST_ASSERT_EQUAL((int)ApCmdResult::TIMEOUT, (int)t.outcome().result);
    TEST_ASSERT_EQUAL(1, t.outcome().tries);

    // IN_PROGRESS then ACCEPTED within the bound
    ApCmdTracker u;
    u.start(CMD_ARM, 1, 0);
    TEST_ASSERT_EQUAL((int)ApCmdStep::NONE, (int)u.onAck(true, CMD_ARM, 1, 25, AP_LAW_MAV_RESULT_IN_PROGRESS, 300));
    TEST_ASSERT_EQUAL((int)ApCmdStep::NONE, (int)u.tick(700, true));   // per-attempt timer restarted at 300
    TEST_ASSERT_EQUAL((int)ApCmdStep::DONE, (int)u.onAck(true, CMD_ARM, 1, 25, AP_LAW_MAV_RESULT_ACCEPTED, 750));
    TEST_ASSERT_EQUAL((int)ApCmdResult::ACCEPTED, (int)u.outcome().result);
}

static void test_non_matching_acks_ignored() {
    ApCmdTracker t;
    t.start(CMD_ARM, 1, 0);
    // wrong sender (another component)
    TEST_ASSERT_EQUAL((int)ApCmdStep::NONE, (int)t.onAck(false, CMD_ARM, 1, 25, AP_LAW_MAV_RESULT_ACCEPTED, 10));
    // wrong command (e.g. the SET_MESSAGE_INTERVAL ACK)
    TEST_ASSERT_EQUAL((int)ApCmdStep::NONE, (int)t.onAck(true, 511, 1, 25, AP_LAW_MAV_RESULT_ACCEPTED, 20));
    // wrong target (an ACK for the ground station)
    TEST_ASSERT_EQUAL((int)ApCmdStep::NONE, (int)t.onAck(true, CMD_ARM, 255, 190, AP_LAW_MAV_RESULT_ACCEPTED, 30));
    TEST_ASSERT_EQUAL((int)ApCmdStep::NONE, (int)t.onAck(true, CMD_ARM, 1, 1, AP_LAW_MAV_RESULT_DENIED, 40));
    TEST_ASSERT_TRUE(t.busy());
    // target 0 / 0 (MAVLink 1 / unset) accepted
    TEST_ASSERT_EQUAL((int)ApCmdStep::DONE, (int)t.onAck(true, CMD_ARM, 0, 0, AP_LAW_MAV_RESULT_ACCEPTED, 50));
    TEST_ASSERT_EQUAL((int)ApCmdResult::ACCEPTED, (int)t.outcome().result);
    // an ACK with nothing outstanding does nothing
    TEST_ASSERT_EQUAL((int)ApCmdStep::NONE, (int)t.onAck(true, CMD_ARM, 1, 25, AP_LAW_MAV_RESULT_DENIED, 60));
    TEST_ASSERT_EQUAL((int)ApCmdResult::ACCEPTED, (int)t.outcome().result);
}

static void test_busy_refusal() {
    ApCmdTracker t;
    TEST_ASSERT_TRUE(t.start(CMD_ARM, 1, 0));
    TEST_ASSERT_FALSE(t.start(CMD_ARM, 0, 100));   // disarm while arm outstanding: refused
    TEST_ASSERT_EQUAL(1, t.token);                 // the outstanding one is untouched
    TEST_ASSERT_EQUAL(1, t.sends);
    t.onAck(true, CMD_ARM, 1, 25, AP_LAW_MAV_RESULT_ACCEPTED, 200);
    TEST_ASSERT_TRUE(t.start(CMD_ARM, 0, 300));    // free again
    TEST_ASSERT_EQUAL(0, t.confirmation());
}

static void test_link_down() {
    ApCmdTracker t;
    t.start(CMD_ARM, 1, 0);
    TEST_ASSERT_EQUAL((int)ApCmdStep::NONE, (int)t.tick(100, true));
    TEST_ASSERT_EQUAL((int)ApCmdStep::DONE, (int)t.tick(200, false));
    TEST_ASSERT_EQUAL((int)ApCmdResult::TIMEOUT, (int)t.outcome().result);
    TEST_ASSERT_EQUAL(1, t.outcome().tries);
    // idle with the link down: nothing
    TEST_ASSERT_EQUAL((int)ApCmdStep::NONE, (int)t.tick(300, false));
}

static void test_millis_wrap() {
    ApCmdTracker t;
    const uint32_t t0 = 0xFFFFFF00u;   // 256 ms before the wrap
    t.start(CMD_ARM, 1, t0);
    TEST_ASSERT_EQUAL((int)ApCmdStep::NONE, (int)t.tick(t0 + 499, true));
    TEST_ASSERT_EQUAL((int)ApCmdStep::RESEND, (int)t.tick(t0 + 500, true));   // after the wrap
    TEST_ASSERT_EQUAL((int)ApCmdStep::RESEND, (int)t.tick(t0 + 1000, true));
    TEST_ASSERT_EQUAL((int)ApCmdStep::NONE, (int)t.tick(t0 + 1499, true));
    TEST_ASSERT_EQUAL((int)ApCmdStep::DONE, (int)t.tick(t0 + 1500, true));
    TEST_ASSERT_EQUAL(3, t.outcome().tries);
    // IN_PROGRESS bound across the wrap
    ApCmdTracker u;
    u.start(CMD_ARM, 1, t0);
    for (uint32_t d = 400; d < 3000; d += 400) {
        u.onAck(true, CMD_ARM, 1, 25, AP_LAW_MAV_RESULT_IN_PROGRESS, t0 + d);
        TEST_ASSERT_EQUAL((int)ApCmdStep::NONE, (int)u.tick(t0 + d, true));
    }
    TEST_ASSERT_EQUAL((int)ApCmdStep::DONE, (int)u.tick(t0 + 3000, true));
    TEST_ASSERT_EQUAL((int)ApCmdResult::TIMEOUT, (int)u.outcome().result);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_accepted_first_try);
    RUN_TEST(test_rejections_no_retry);
    RUN_TEST(test_two_timeouts_then_accepted);
    RUN_TEST(test_three_timeouts);
    RUN_TEST(test_in_progress_extends);
    RUN_TEST(test_non_matching_acks_ignored);
    RUN_TEST(test_busy_refusal);
    RUN_TEST(test_link_down);
    RUN_TEST(test_millis_wrap);
    return UNITY_END();
}
