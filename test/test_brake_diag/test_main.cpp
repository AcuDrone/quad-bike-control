// Native unit tests for the USB brake bench console logic: `brake …` parser, the stroke-trace CSV
// text shared with GET /api/brake/trace, the stored-drive conversion and the output pacing
// predicates (include/BrakeDiagLaw.h). Run: pio test -e native
#include <unity.h>
#include "BrakeDiagLaw.h"

// Mirror of include/Constants.h (BRAKE_TEST_MS_MIN / _MAX, BRAKE_DIAG_STREAM_*,
// BRAKE_DIAG_JOURNAL_TAIL_MAX).
static const BrakeDiagLimits L = {100, 4000, 60, 10, 50, 500};

void setUp() {}
void tearDown() {}

// ---------------------------------------------------------------- parser

static void test_not_brake_lines_pass_through() {
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::NOT_BRAKE, brakeDiagParse("status", L).type);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::NOT_BRAKE, brakeDiagParse("diag on", L).type);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::NOT_BRAKE, brakeDiagParse("", L).type);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::NOT_BRAKE, brakeDiagParse("   \r\n", L).type);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::NOT_BRAKE, brakeDiagParse("brakes status", L).type);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::NOT_BRAKE, brakeDiagParse("s", L).type);
}

static void test_basic_commands() {
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::HELP, brakeDiagParse("brake", L).type);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::HELP, brakeDiagParse("BRAKE help", L).type);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::HELP, brakeDiagParse("brake ?", L).type);
    BrakeDiagCmd c = brakeDiagParse("  Brake   STATUS\r\n", L);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::STATUS, c.type);
    TEST_ASSERT_EQUAL_STRING("brake_status", c.name);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::REC_ARM, brakeDiagParse("brake rec arm", L).type);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::REC_STOP, brakeDiagParse("brake rec stop", L).type);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::REC_DUMP, brakeDiagParse("brake rec dump", L).type);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::ABORT, brakeDiagParse("brake abort", L).type);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::STOP, brakeDiagParse("brake stop", L).type);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::STOP, brakeDiagParse("brake s", L).type);
}

static void test_bad_lines() {
    BrakeDiagCmd c = brakeDiagParse("brake fly", L);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::INVALID, c.type);
    TEST_ASSERT_EQUAL_STRING("unknown_cmd", c.error);
    c = brakeDiagParse("brake status now", L);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::INVALID, c.type);
    TEST_ASSERT_EQUAL_STRING("bad_arg", c.error);
    c = brakeDiagParse("brake rec", L);
    TEST_ASSERT_EQUAL_STRING("missing_arg", c.error);
    c = brakeDiagParse("brake rec play", L);
    TEST_ASSERT_EQUAL_STRING("bad_arg", c.error);
    c = brakeDiagParse("brake a b c d e f g h i", L);   // too many tokens
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::INVALID, c.type);
}

static void test_stream() {
    BrakeDiagCmd c = brakeDiagParse("brake stream", L);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::STREAM, c.type);
    TEST_ASSERT_EQUAL_UINT32(10, c.streamS);
    TEST_ASSERT_EQUAL_UINT32(1, c.every);
    c = brakeDiagParse("brake stream 30 every=5", L);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::STREAM, c.type);
    TEST_ASSERT_EQUAL_UINT32(30, c.streamS);
    TEST_ASSERT_EQUAL_UINT32(5, c.every);
    c = brakeDiagParse("brake stream every=2 7", L);
    TEST_ASSERT_EQUAL_UINT32(7, c.streamS);
    TEST_ASSERT_EQUAL_UINT32(2, c.every);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::STREAM_OFF, brakeDiagParse("brake stream off", L).type);
    TEST_ASSERT_EQUAL_STRING("range", brakeDiagParse("brake stream 0", L).error);
    TEST_ASSERT_EQUAL_STRING("range", brakeDiagParse("brake stream 61", L).error);
    TEST_ASSERT_EQUAL_UINT32(60, brakeDiagParse("brake stream 60", L).streamS);
    TEST_ASSERT_EQUAL_STRING("range", brakeDiagParse("brake stream 5 every=0", L).error);
    TEST_ASSERT_EQUAL_STRING("range", brakeDiagParse("brake stream 5 every=51", L).error);
    TEST_ASSERT_EQUAL_STRING("bad_arg", brakeDiagParse("brake stream 5 6", L).error);
    TEST_ASSERT_EQUAL_STRING("bad_arg", brakeDiagParse("brake stream 5 rate=2", L).error);
    TEST_ASSERT_EQUAL_STRING("bad_arg", brakeDiagParse("brake stream x", L).error);
}

static void test_test_stroke() {
    BrakeDiagCmd c = brakeDiagParse("brake test 100 2500", L);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::TEST, c.type);
    TEST_ASSERT_EQUAL_INT32(100, c.duty);
    TEST_ASSERT_EQUAL_UINT32(2500, c.ms);
    c = brakeDiagParse("brake test -100 3000", L);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::TEST, c.type);
    TEST_ASSERT_EQUAL_INT32(-100, c.duty);
    // limits identical to the web brake_test
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::TEST, brakeDiagParse("brake test 1 100", L).type);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::TEST, brakeDiagParse("brake test -1 4000", L).type);
    TEST_ASSERT_EQUAL_STRING("range", brakeDiagParse("brake test 101 1000", L).error);
    TEST_ASSERT_EQUAL_STRING("range", brakeDiagParse("brake test -101 1000", L).error);
    TEST_ASSERT_EQUAL_STRING("range", brakeDiagParse("brake test 50 99", L).error);
    TEST_ASSERT_EQUAL_STRING("range", brakeDiagParse("brake test 50 4001", L).error);
    TEST_ASSERT_EQUAL_STRING("missing_arg", brakeDiagParse("brake test 50", L).error);
    TEST_ASSERT_EQUAL_STRING("missing_arg", brakeDiagParse("brake test", L).error);
    TEST_ASSERT_EQUAL_STRING("bad_arg", brakeDiagParse("brake test 50.5 1000", L).error);
    TEST_ASSERT_EQUAL_STRING("brake_test", brakeDiagParse("brake test 50 99", L).name);
    // duty 0 = abort, with or without a time
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::ABORT, brakeDiagParse("brake test 0", L).type);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::ABORT, brakeDiagParse("brake test 0 1000", L).type);
}

static void test_set() {
    BrakeDiagCmd c = brakeDiagParse("brake set 100", L);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::SET, c.type);
    TEST_ASSERT_EQUAL_INT32(100, c.pct);
    TEST_ASSERT_EQUAL_INT32(0, brakeDiagParse("brake set 0", L).pct);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::SET, brakeDiagParse("brake set 0", L).type);
    TEST_ASSERT_EQUAL_STRING("range", brakeDiagParse("brake set 101", L).error);
    TEST_ASSERT_EQUAL_STRING("range", brakeDiagParse("brake set -1", L).error);
    TEST_ASSERT_EQUAL_STRING("missing_arg", brakeDiagParse("brake set", L).error);
    TEST_ASSERT_EQUAL_STRING("bad_arg", brakeDiagParse("brake set x", L).error);
}

static void test_duty_to_drive_matches_web() {
    TEST_ASSERT_EQUAL_INT16(255, brakeTestDutyToDrive(100));
    TEST_ASSERT_EQUAL_INT16(-255, brakeTestDutyToDrive(-100));
    TEST_ASSERT_EQUAL_INT16(128, brakeTestDutyToDrive(50));   // 127.5 rounds away from zero
    TEST_ASSERT_EQUAL_INT16(-128, brakeTestDutyToDrive(-50));
    TEST_ASSERT_EQUAL_INT16(64, brakeTestDutyToDrive(25));
    TEST_ASSERT_EQUAL_INT16(3, brakeTestDutyToDrive(1));
}

// ---------------------------------------------------------------- trace CSV text

static void test_drive_to_raw() {
    TEST_ASSERT_EQUAL_INT16(0, brakeTraceDriveToRaw(0));
    TEST_ASSERT_EQUAL_INT16(255, brakeTraceDriveToRaw(127));
    TEST_ASSERT_EQUAL_INT16(-255, brakeTraceDriveToRaw(-127));
    TEST_ASSERT_EQUAL_INT16(129, brakeTraceDriveToRaw(64));   // ±1 away from 0 / ±full (7-bit storage)
}

static BrakeTraceHeaderInfo hdr() {
    return BrakeTraceHeaderInfo{"1.6.10", "Control_v0", 123456, 120000, 300, 10, 1500, 30, 476, 3000};
}

static void test_header_lines() {
    char buf[200];
    const BrakeTraceHeaderInfo h = hdr();
    int i = 0;
    int n;
    int total = 0;
    while ((n = brakeTraceHeaderLine(i, buf, sizeof(buf), h)) > 0) {
        TEST_ASSERT_TRUE(n < 200);                 // every line fits one USB TX write
        TEST_ASSERT_EQUAL_CHAR('\n', buf[n - 1]);  // whole lines
        TEST_ASSERT_EQUAL_INT((int)strlen(buf), n);
        if (i < 8) TEST_ASSERT_EQUAL_CHAR('#', buf[0]);
        total++;
        i++;
    }
    TEST_ASSERT_EQUAL_INT(9, total);
    brakeTraceHeaderLine(0, buf, sizeof(buf), h);
    TEST_ASSERT_EQUAL_STRING("# brake stroke trace, firmware 1.6.10, board Control_v0\n", buf);
    brakeTraceHeaderLine(1, buf, sizeof(buf), h);
    TEST_ASSERT_EQUAL_STRING("# uptime_ms=123456 rec_start_uptime_ms=120000 samples=300 sample_ms=10\n", buf);
    brakeTraceHeaderLine(2, buf, sizeof(buf), h);
    TEST_ASSERT_EQUAL_STRING("# travel_ms=1500 hold_pwm=30 (0-255 scale)\n", buf);
    brakeTraceHeaderLine(8, buf, sizeof(buf), h);
    TEST_ASSERT_EQUAL_STRING("t_ms,drive,ch,mv,in5,sat\n", buf);
    TEST_ASSERT_EQUAL_INT(0, brakeTraceHeaderLine(9, buf, sizeof(buf), h));
    TEST_ASSERT_EQUAL_INT(0, brakeTraceHeaderLine(-1, buf, sizeof(buf), h));
}

static void test_header_truncates_safely() {
    char small[16];
    const int n = brakeTraceHeaderLine(0, small, sizeof(small), hdr());
    TEST_ASSERT_EQUAL_INT(15, n);
    TEST_ASSERT_EQUAL_INT(15, (int)strlen(small));
}

static void test_row_line() {
    char buf[64];
    int n = brakeTraceRowLine(buf, sizeof(buf), 120, 255, true, 812, false, false);
    TEST_ASSERT_EQUAL_STRING("120,255,2,812,0,0\n", buf);
    TEST_ASSERT_EQUAL_INT((int)strlen(buf), n);
    brakeTraceRowLine(buf, sizeof(buf), 0, -255, false, -1, true, false);
    TEST_ASSERT_EQUAL_STRING("0,-255,1,-1,1,0\n", buf);
    brakeTraceRowLine(buf, sizeof(buf), 65535, 0, false, 3100, false, true);
    TEST_ASSERT_EQUAL_STRING("65535,0,1,3100,0,1\n", buf);
}

// ---------------------------------------------------------------- pacing

static void test_fits_and_stall() {
    TEST_ASSERT_TRUE(brakeDiagFits(256, 20, 32));
    TEST_ASSERT_TRUE(brakeDiagFits(52, 20, 32));
    TEST_ASSERT_FALSE(brakeDiagFits(51, 20, 32));
    TEST_ASSERT_FALSE(brakeDiagFits(0, 1, 0));
    TEST_ASSERT_FALSE(brakeDiagFits(-1, 1, 0));
    TEST_ASSERT_FALSE(brakeDiagStalled(1000, 5999, 5000));
    TEST_ASSERT_TRUE(brakeDiagStalled(1000, 6000, 5000));
    TEST_ASSERT_TRUE(brakeDiagStalled(0xFFFFFF00u, 0x00001400u, 5000));    // across the millis() wrap
    TEST_ASSERT_FALSE(brakeDiagStalled(0xFFFFFF00u, 0x00000100u, 5000));
}

// ---------------------------------------------------------------- boot / journal (2026-12-18)

static void test_boot_and_journal_commands() {
    BrakeDiagCmd c = brakeDiagParse("Brake BOOT\r", L);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::BOOT, c.type);
    TEST_ASSERT_EQUAL_STRING("brake_boot", c.name);
    c = brakeDiagParse("brake boot 1", L);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::INVALID, c.type);
    TEST_ASSERT_EQUAL_STRING("brake_boot", c.name);

    c = brakeDiagParse("brake journal", L);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::JOURNAL, c.type);
    TEST_ASSERT_EQUAL_STRING("brake_journal", c.name);
    TEST_ASSERT_EQUAL_UINT32(0, c.tail);
    c = brakeDiagParse("brake journal 40", L);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::JOURNAL, c.type);
    TEST_ASSERT_EQUAL_UINT32(40, c.tail);
    TEST_ASSERT_EQUAL_UINT32(500, brakeDiagParse("brake journal 500", L).tail);
    c = brakeDiagParse("brake journal 0", L);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::INVALID, c.type);
    TEST_ASSERT_EQUAL_STRING("range", c.error);
    c = brakeDiagParse("brake journal 501", L);
    TEST_ASSERT_EQUAL_STRING("range", c.error);
    c = brakeDiagParse("brake journal x", L);
    TEST_ASSERT_EQUAL_STRING("bad_arg", c.error);
    c = brakeDiagParse("brake journal 5 6", L);
    TEST_ASSERT_EQUAL(BrakeDiagCmdType::INVALID, c.type);
    TEST_ASSERT_EQUAL_STRING("bad_arg", c.error);
}

static void test_boot_line() {
    char buf[200];
    BrakeBootInfo b{17, "BROWNOUT", 123456, 150000, 98765, true, 12, 3, 16, false, "1.6.10"};
    int n = brakeBootLine(buf, sizeof(buf), b);
    TEST_ASSERT_EQUAL_STRING("I,brake_boot,boot=17,reset=BROWNOUT,uptime_ms=123456,heap=150000,heap_min=98765,"
                             "replay=1,replay_n=12,replay_lost=3,replay_from=16,jfs=0,fw=1.6.10\n", buf);
    TEST_ASSERT_EQUAL_INT((int)strlen(buf), n);
    TEST_ASSERT_TRUE(n < 200);   // one whole USB TX write
    BrakeBootInfo p{1, nullptr, 0, 0, 0, false, 0, 0, 0, true, nullptr};
    brakeBootLine(buf, sizeof(buf), p);
    TEST_ASSERT_EQUAL_STRING("I,brake_boot,boot=1,reset=UNKNOWN,uptime_ms=0,heap=0,heap_min=0,"
                             "replay=0,replay_n=0,replay_lost=0,replay_from=0,jfs=1,fw=?\n", buf);
    char small[16];
    n = brakeBootLine(small, sizeof(small), b);
    TEST_ASSERT_EQUAL_INT(15, n);
    TEST_ASSERT_EQUAL_INT(15, (int)strlen(small));
}

static void test_journal_take_splits_lines_across_chunks() {
    char acc[128];
    size_t accLen = 0;
    bool trunc = false;
    const char* c1 = "# boot=5 fw=1.6.10 reset=PANIC\n5 0.01";
    size_t pos = 0;
    TEST_ASSERT_TRUE(brakeJournalTake(c1, strlen(c1), pos, acc, sizeof(acc), accLen, trunc));
    TEST_ASSERT_EQUAL_STRING_LEN("# boot=5 fw=1.6.10 reset=PANIC", acc, accLen);
    TEST_ASSERT_EQUAL_UINT32(30, (uint32_t)accLen);
    accLen = 0;
    TEST_ASSERT_FALSE(brakeJournalTake(c1, strlen(c1), pos, acc, sizeof(acc), accLen, trunc));   // partial
    TEST_ASSERT_EQUAL_UINT32(strlen(c1), (uint32_t)pos);
    const char* c2 = "2 SYS I boot reset=PANIC\r\n\n\nX";
    pos = 0;
    TEST_ASSERT_TRUE(brakeJournalTake(c2, strlen(c2), pos, acc, sizeof(acc), accLen, trunc));
    TEST_ASSERT_EQUAL_STRING_LEN("5 0.012 SYS I boot reset=PANIC", acc, accLen);
    TEST_ASSERT_FALSE(trunc);
    accLen = 0;
    TEST_ASSERT_FALSE(brakeJournalTake(c2, strlen(c2), pos, acc, sizeof(acc), accLen, trunc));   // empty lines skipped
    TEST_ASSERT_EQUAL_UINT32(1, (uint32_t)accLen);
    TEST_ASSERT_EQUAL('X', acc[0]);

    char line[160];
    int n = brakeJournalLine(line, sizeof(line), acc, accLen);
    TEST_ASSERT_EQUAL_STRING("J,X\n", line);
    TEST_ASSERT_EQUAL_INT(4, n);
}

static void test_journal_take_truncates_long_lines() {
    char acc[8];
    size_t accLen = 0;
    bool trunc = false;
    const char* s = "abcdefghijkl\nz\n";
    size_t pos = 0;
    TEST_ASSERT_TRUE(brakeJournalTake(s, strlen(s), pos, acc, sizeof(acc), accLen, trunc));
    TEST_ASSERT_TRUE(trunc);
    TEST_ASSERT_EQUAL_UINT32(7, (uint32_t)accLen);
    TEST_ASSERT_EQUAL_STRING_LEN("abcdef~", acc, accLen);
    accLen = 0;
    trunc = false;
    TEST_ASSERT_TRUE(brakeJournalTake(s, strlen(s), pos, acc, sizeof(acc), accLen, trunc));
    TEST_ASSERT_FALSE(trunc);
    TEST_ASSERT_EQUAL_STRING_LEN("z", acc, accLen);
    // Degenerate buffers never write out of bounds
    char tiny[2];
    size_t tl = 0;
    pos = 0;
    TEST_ASSERT_FALSE(brakeJournalTake(s, strlen(s), pos, tiny, sizeof(tiny), tl, trunc));
    TEST_ASSERT_EQUAL_UINT32(strlen(s), (uint32_t)pos);
}

static void test_journal_line_fits_tx_ring() {
    char acc[127];
    memset(acc, 'a', sizeof(acc));
    char line[160];
    const int n = brakeJournalLine(line, sizeof(line), acc, sizeof(acc));
    TEST_ASSERT_EQUAL_INT(130, n);              // "J," + 127 + "\n"
    TEST_ASSERT_TRUE(n + 32 <= 256);            // with BRAKE_DIAG_TX_RESERVE in the 256-byte ring
    TEST_ASSERT_EQUAL('\n', line[n - 1]);
    char small[6];
    TEST_ASSERT_EQUAL_INT(5, brakeJournalLine(small, sizeof(small), acc, sizeof(acc)));
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_not_brake_lines_pass_through);
    RUN_TEST(test_basic_commands);
    RUN_TEST(test_bad_lines);
    RUN_TEST(test_stream);
    RUN_TEST(test_test_stroke);
    RUN_TEST(test_set);
    RUN_TEST(test_duty_to_drive_matches_web);
    RUN_TEST(test_drive_to_raw);
    RUN_TEST(test_header_lines);
    RUN_TEST(test_header_truncates_safely);
    RUN_TEST(test_row_line);
    RUN_TEST(test_fits_and_stall);
    RUN_TEST(test_boot_and_journal_commands);
    RUN_TEST(test_boot_line);
    RUN_TEST(test_journal_take_splits_lines_across_chunks);
    RUN_TEST(test_journal_take_truncates_long_lines);
    RUN_TEST(test_journal_line_fits_tx_ring);
    return UNITY_END();
}
