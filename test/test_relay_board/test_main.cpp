// Native unit tests for the relay board law (include/RelayBoardLaw.h): Relay_N -> bit
// tables, function-mask construction, the XL9535 / TCA9554 kind probe and the relay-board
// detection decision; plus IRelayPort::initPort() run against simulated chips to show that
// a wrong-kind decision cannot energize a relay (change add-tca9554-relay-board-detection D6).
// Run: pio test -e native
#include <unity.h>
#include "RelayBoardLaw.h"
#include "WasherLaw.h"
#include "IRelayPort.h"

void setUp() {}
void tearDown() {}

// Mirror of the per-vehicle relay-number sets (include/Constants.h needs Arduino.h).
// aztec buggy: ignition Relay_1, starter Relay_2, light Relay_3, lock Relay_4..6 (fitted on
// aztec), headlight washer Relay_8, reserved Relay_7.
static const uint8_t AZ_IGN    = RELAY_N(1);
static const uint8_t AZ_START  = RELAY_N(2);
static const uint8_t AZ_LIGHT  = RELAY_N(3);
static const uint8_t AZ_LOCK   = RELAY_N(4) | RELAY_N(5) | RELAY_N(6);
static const uint8_t AZ_WASHER = RELAY_N(8);
static const uint8_t AZ_RES    = RELAY_N(7);
// quad bike (master): ignition {1,2}, starter {3}, light {4}, wheel lock {5,6}, washer {8},
// reserved {7}.
static const uint8_t Q_IGN    = RELAY_N(1) | RELAY_N(2);
static const uint8_t Q_START  = RELAY_N(3);
static const uint8_t Q_LIGHT  = RELAY_N(4);
static const uint8_t Q_LOCK   = RELAY_N(5) | RELAY_N(6);
static const uint8_t Q_WASHER = RELAY_N(8);
static const uint8_t Q_RES    = RELAY_N(7);

static void test_relay_n_encoding() {
    TEST_ASSERT_EQUAL_HEX8(0x01, RELAY_N(1));
    TEST_ASSERT_EQUAL_HEX8(0x80, RELAY_N(8));
}

static void test_tables_are_permutations() {
    TEST_ASSERT_TRUE(relayTableIsPermutation(RELAY_TABLE_PCA9557));
    TEST_ASSERT_TRUE(relayTableIsPermutation(RELAY_TABLE_XL9535));
    TEST_ASSERT_TRUE(relayTableIsPermutation(RELAY_TABLE_TCA9554));
    const uint8_t dup[8] = {0x01, 0x01, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80};
    const uint8_t twoBits[8] = {0x03, 0x00, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80};
    const uint8_t zero[8] = {0x00, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80};
    TEST_ASSERT_FALSE(relayTableIsPermutation(dup));
    TEST_ASSERT_FALSE(relayTableIsPermutation(twoBits));
    TEST_ASSERT_FALSE(relayTableIsPermutation(zero));
}

static void test_pca9557_routing() {
    // Relay.PrjPcb: Relay_1=IO4 Relay_2=IO5 Relay_3=IO6 Relay_4=IO7 Relay_5=IO3 Relay_6=IO2 Relay_7=IO0 Relay_8=IO1
    const uint8_t expect[8] = {0x10, 0x20, 0x40, 0x80, 0x08, 0x04, 0x01, 0x02};
    for (uint8_t n = 1; n <= 8; n++) {
        TEST_ASSERT_EQUAL_HEX8(expect[n - 1], relayTableMask(RELAY_TABLE_PCA9557, n));
        TEST_ASSERT_EQUAL_HEX8((uint8_t)(1u << (n - 1)), relayTableMask(RELAY_TABLE_XL9535, n));
    }
    TEST_ASSERT_EQUAL_HEX8(0, relayTableMask(RELAY_TABLE_PCA9557, 0));
    TEST_ASSERT_EQUAL_HEX8(0, relayTableMask(RELAY_TABLE_PCA9557, 9));
    TEST_ASSERT_EQUAL_HEX8(0, relayTableMask(RELAY_TABLE_XL9535, 0));
    TEST_ASSERT_EQUAL_HEX8(0, relayTableMask(RELAY_TABLE_XL9535, 9));
}

static void test_aztec_masks_pca9557() {
    RelayPortMasks m = relayBuildMasks(RELAY_TABLE_PCA9557, AZ_IGN, AZ_START, AZ_LIGHT, AZ_LOCK,
                                       AZ_WASHER, AZ_RES);
    TEST_ASSERT_EQUAL_HEX8(0x10, m.ignition);
    TEST_ASSERT_EQUAL_HEX8(0x20, m.starter);
    TEST_ASSERT_EQUAL_HEX8(0x40, m.frontLight);
    // ⚠ non-1:1: Relay_4=IO7, Relay_5=IO3, Relay_6=IO2 (X7/X8/X9) — NOT 0x38
    TEST_ASSERT_EQUAL_HEX8(0x8C, m.wheelLock);
    TEST_ASSERT_EQUAL_HEX8(0x02, m.washer);
    TEST_ASSERT_EQUAL_HEX8(0x01, m.reserved);
    TEST_ASSERT_TRUE(relayMasksValid(m));
    // CRANKING pins: ignition + starter
    TEST_ASSERT_EQUAL_HEX8(0x30, (uint8_t)(m.ignition | m.starter));
}

static void test_aztec_masks_xl9535() {
    RelayPortMasks m = relayBuildMasks(RELAY_TABLE_XL9535, AZ_IGN, AZ_START, AZ_LIGHT, AZ_LOCK,
                                       AZ_WASHER, AZ_RES);
    TEST_ASSERT_EQUAL_HEX8(0x01, m.ignition);
    TEST_ASSERT_EQUAL_HEX8(0x02, m.starter);
    TEST_ASSERT_EQUAL_HEX8(0x04, m.frontLight);
    TEST_ASSERT_EQUAL_HEX8(0x38, m.wheelLock);   // P0.3..P0.5
    TEST_ASSERT_EQUAL_HEX8(0x80, m.washer);
    TEST_ASSERT_EQUAL_HEX8(0x40, m.reserved);
    TEST_ASSERT_TRUE(relayMasksValid(m));
    TEST_ASSERT_EQUAL_HEX8(0x03, (uint8_t)(m.ignition | m.starter));
}

// Lock engaged together with the other functions: on either board the energized pins are
// exactly the OR of the function masks, and the washer and the spare relay stay off.
static void test_aztec_lock_with_functions() {
    const RelayPortMasks p = relayBuildMasks(RELAY_TABLE_PCA9557, AZ_IGN, AZ_START, AZ_LIGHT, AZ_LOCK,
                                             AZ_WASHER, AZ_RES);
    const RelayPortMasks x = relayBuildMasks(RELAY_TABLE_XL9535, AZ_IGN, AZ_START, AZ_LIGHT, AZ_LOCK,
                                             AZ_WASHER, AZ_RES);
    TEST_ASSERT_EQUAL_HEX8(0xFC, (uint8_t)(p.ignition | p.starter | p.frontLight | p.wheelLock));
    TEST_ASSERT_EQUAL_HEX8(0x3F, (uint8_t)(x.ignition | x.starter | x.frontLight | x.wheelLock));
    TEST_ASSERT_EQUAL_HEX8(0x00, (uint8_t)(p.wheelLock & p.reserved));
    TEST_ASSERT_EQUAL_HEX8(0x00, (uint8_t)(x.wheelLock & x.reserved));
    TEST_ASSERT_EQUAL_HEX8(0x00, (uint8_t)(p.wheelLock & p.washer));
    TEST_ASSERT_EQUAL_HEX8(0x00, (uint8_t)(x.wheelLock & x.washer));
    // each lock relay individually (relay test / relayIoMask) lies inside the lock mask
    for (uint8_t n = 4; n <= 6; n++) {
        TEST_ASSERT_TRUE((relayTableMask(RELAY_TABLE_PCA9557, n) & p.wheelLock) != 0);
        TEST_ASSERT_TRUE((relayTableMask(RELAY_TABLE_XL9535, n) & x.wheelLock) != 0);
    }
}

static void test_quad_masks_both_tables() {
    RelayPortMasks p = relayBuildMasks(RELAY_TABLE_PCA9557, Q_IGN, Q_START, Q_LIGHT, Q_LOCK, Q_WASHER, Q_RES);
    TEST_ASSERT_EQUAL_HEX8(0x30, p.ignition);
    TEST_ASSERT_EQUAL_HEX8(0x40, p.starter);
    TEST_ASSERT_EQUAL_HEX8(0x80, p.frontLight);
    TEST_ASSERT_EQUAL_HEX8(0x0C, p.wheelLock);
    TEST_ASSERT_EQUAL_HEX8(0x02, p.washer);
    TEST_ASSERT_EQUAL_HEX8(0x01, p.reserved);
    TEST_ASSERT_TRUE(relayMasksValid(p));

    RelayPortMasks x = relayBuildMasks(RELAY_TABLE_XL9535, Q_IGN, Q_START, Q_LIGHT, Q_LOCK, Q_WASHER, Q_RES);
    TEST_ASSERT_EQUAL_HEX8(0x03, x.ignition);
    TEST_ASSERT_EQUAL_HEX8(0x04, x.starter);
    TEST_ASSERT_EQUAL_HEX8(0x08, x.frontLight);
    TEST_ASSERT_EQUAL_HEX8(0x30, x.wheelLock);
    TEST_ASSERT_EQUAL_HEX8(0x80, x.washer);
    TEST_ASSERT_EQUAL_HEX8(0x40, x.reserved);
    TEST_ASSERT_TRUE(relayMasksValid(x));
}

static void test_set_invariants() {
    TEST_ASSERT_TRUE(relaySetsValid(AZ_IGN, AZ_START, AZ_LIGHT, AZ_LOCK, AZ_WASHER, AZ_RES));
    TEST_ASSERT_TRUE(relaySetsValid(Q_IGN, Q_START, Q_LIGHT, Q_LOCK, Q_WASHER, Q_RES));
    // overlap (lock relay also reserved / also the light / also Relay_7)
    TEST_ASSERT_FALSE(relaySetsValid(AZ_IGN | AZ_START, AZ_START, AZ_LIGHT, AZ_LOCK, AZ_WASHER, AZ_RES));
    TEST_ASSERT_FALSE(relaySetsValid(AZ_IGN, AZ_START, AZ_LIGHT, AZ_LOCK, AZ_WASHER, (uint8_t)(AZ_RES | RELAY_N(4))));
    TEST_ASSERT_FALSE(relaySetsValid(AZ_IGN, AZ_START, AZ_LIGHT, (uint8_t)(AZ_LOCK | AZ_LIGHT), AZ_WASHER, AZ_RES));
    TEST_ASSERT_FALSE(relaySetsValid(AZ_IGN, AZ_START, AZ_LIGHT, AZ_LOCK | RELAY_N(7), AZ_WASHER, AZ_RES));
    // gap (Relay_8 uncovered: washer empty; lock missing Relay_6)
    TEST_ASSERT_FALSE(relaySetsValid(AZ_IGN, AZ_START, AZ_LIGHT, AZ_LOCK, 0, AZ_RES));
    TEST_ASSERT_FALSE(relaySetsValid(AZ_IGN, AZ_START, AZ_LIGHT, (uint8_t)(AZ_LOCK & ~RELAY_N(6)), AZ_WASHER, AZ_RES));
    // the lock left out (the pre-1.5.25 "not fitted" shape) no longer covers the port
    TEST_ASSERT_FALSE(relaySetsValid(AZ_IGN, AZ_START, AZ_LIGHT, 0, AZ_WASHER, AZ_RES));
    // lock not fitted (wheelLock 0) with the lock relays reserved: still a valid shape
    TEST_ASSERT_TRUE(relaySetsValid(AZ_IGN, AZ_START, AZ_LIGHT, 0, AZ_WASHER, (uint8_t)(AZ_RES | AZ_LOCK)));
    // empty function
    TEST_ASSERT_FALSE(relaySetsValid(0, AZ_START, AZ_LIGHT, AZ_IGN | AZ_LOCK, AZ_WASHER, AZ_RES));
}

// Washer set (change add-headlight-washer-relay): disjoint from every other set, never empty.
static void test_washer_set_invariants() {
    // overlaps reserved / lock / light
    TEST_ASSERT_FALSE(relaySetsValid(Q_IGN, Q_START, Q_LIGHT, Q_LOCK, (uint8_t)(Q_WASHER | Q_RES), Q_RES));
    TEST_ASSERT_FALSE(relaySetsValid(Q_IGN, Q_START, Q_LIGHT, Q_LOCK, (uint8_t)(Q_WASHER | RELAY_N(5)), Q_RES));
    TEST_ASSERT_FALSE(relaySetsValid(Q_IGN, Q_START, Q_LIGHT, Q_LOCK, (uint8_t)(Q_WASHER | Q_LIGHT), Q_RES));
    TEST_ASSERT_FALSE(relaySetsValid(AZ_IGN, AZ_START, AZ_LIGHT, AZ_LOCK, (uint8_t)(AZ_WASHER | RELAY_N(4)), AZ_RES));
    // empty washer: refused even when its relay is reserved instead — the pre-1.6.3 layout
    // (Relay_7 + Relay_8 reserved, no washer) is no longer a valid assignment
    TEST_ASSERT_FALSE(relaySetsValid(Q_IGN, Q_START, Q_LIGHT, Q_LOCK, 0, (uint8_t)(Q_RES | Q_WASHER)));
    TEST_ASSERT_FALSE(relaySetsValid(AZ_IGN, AZ_START, AZ_LIGHT, AZ_LOCK, 0, (uint8_t)(AZ_RES | AZ_WASHER)));
    // coverage: every set OR = 0xFF on both vehicles and both boards
    TEST_ASSERT_EQUAL_HEX8(0xFF, (uint8_t)(Q_IGN | Q_START | Q_LIGHT | Q_LOCK | Q_WASHER | Q_RES));
    TEST_ASSERT_EQUAL_HEX8(0xFF, (uint8_t)(AZ_IGN | AZ_START | AZ_LIGHT | AZ_LOCK | AZ_WASHER | AZ_RES));
    const RelayPortMasks p = relayBuildMasks(RELAY_TABLE_PCA9557, Q_IGN, Q_START, Q_LIGHT, Q_LOCK, Q_WASHER, Q_RES);
    TEST_ASSERT_EQUAL_HEX8(0xFF, (uint8_t)(p.ignition | p.starter | p.frontLight | p.wheelLock | p.washer | p.reserved));
    // Relay_8 alone, Relay_7 reserved: PCA9557 IO1 / IO0, XL9535 P0.7 / P0.6
    TEST_ASSERT_EQUAL_HEX8(0x80, Q_WASHER);
    TEST_ASSERT_EQUAL_HEX8(0x02, relayPortMask(RELAY_TABLE_PCA9557, Q_WASHER));
    TEST_ASSERT_EQUAL_HEX8(0x01, relayPortMask(RELAY_TABLE_PCA9557, Q_RES));
    TEST_ASSERT_EQUAL_HEX8(0x80, relayPortMask(RELAY_TABLE_XL9535, Q_WASHER));
    TEST_ASSERT_EQUAL_HEX8(0x40, relayPortMask(RELAY_TABLE_XL9535, Q_RES));
}

// ---- WasherLaw.h ------------------------------------------------------------

static void test_washer_pulse_bounds() {
    TEST_ASSERT_FALSE(washerPulseMsValid(1999));
    TEST_ASSERT_FALSE(washerPulseMsValid(20001));
    TEST_ASSERT_FALSE(washerPulseMsValid(0));
    TEST_ASSERT_TRUE(washerPulseMsValid(2000));
    TEST_ASSERT_TRUE(washerPulseMsValid(3000));
    TEST_ASSERT_TRUE(washerPulseMsValid(20000));
}

static void test_washer_pulse_or_default() {
    TEST_ASSERT_EQUAL_UINT16(3000, washerPulseMsOrDefault(0));
    TEST_ASSERT_EQUAL_UINT16(3000, washerPulseMsOrDefault(1999));
    TEST_ASSERT_EQUAL_UINT16(3000, washerPulseMsOrDefault(20001));
    TEST_ASSERT_EQUAL_UINT16(3000, washerPulseMsOrDefault(65535));
    TEST_ASSERT_EQUAL_UINT16(7500, washerPulseMsOrDefault(7500));
    TEST_ASSERT_EQUAL_UINT16(2000, washerPulseMsOrDefault(2000));
    TEST_ASSERT_EQUAL_UINT16(20000, washerPulseMsOrDefault(20000));
}

static void assertVerdict(WasherVerdict expect, WasherVerdict got) {
    TEST_ASSERT_EQUAL_UINT8((uint8_t)expect, (uint8_t)got);
}

static void test_washer_start_decide() {
    // ignState: 0 OFF, 1 ACC, 2 IGNITION, 3 CRANKING (RelayController::IgnitionState order)
    // Not fitted wins over everything, including an unavailable board
    for (uint8_t ign = 0; ign <= 3; ign++) {
        for (int avail = 0; avail <= 1; avail++) {
            for (int armed = 0; armed <= 1; armed++) {
                assertVerdict(WasherVerdict::REFUSED_NOT_FITTED,
                              washerStartDecide(false, avail != 0, ign, armed != 0, ign == 3));
            }
        }
    }
    // Unavailable wins over every ignition / crank state
    for (uint8_t ign = 0; ign <= 3; ign++) {
        for (int armed = 0; armed <= 1; armed++) {
            assertVerdict(WasherVerdict::REFUSED_UNAVAILABLE,
                          washerStartDecide(true, false, ign, armed != 0, ign == 3));
        }
    }
    assertVerdict(WasherVerdict::REFUSED_IGNITION_OFF, washerStartDecide(true, true, 0, false, false));
    assertVerdict(WasherVerdict::START, washerStartDecide(true, true, 1, false, false));   // ACC
    assertVerdict(WasherVerdict::START, washerStartDecide(true, true, 2, false, false));   // IGNITION
    assertVerdict(WasherVerdict::REFUSED_STARTING, washerStartDecide(true, true, 1, true, false));   // dwell
    assertVerdict(WasherVerdict::REFUSED_STARTING, washerStartDecide(true, true, 3, false, true));   // CRANKING
    assertVerdict(WasherVerdict::REFUSED_STARTING, washerStartDecide(true, true, 3, false, false));
    assertVerdict(WasherVerdict::REFUSED_STARTING, washerStartDecide(true, true, 2, false, true));
}

static void test_washer_expired_boundary() {
    TEST_ASSERT_FALSE(washerExpired(1000, 1000 + 2999, 3000));
    TEST_ASSERT_TRUE(washerExpired(1000, 1000 + 3000, 3000));
    TEST_ASSERT_FALSE(washerExpired(1000, 1000 + 19999, 20000));
    TEST_ASSERT_TRUE(washerExpired(1000, 1000 + 20000, 20000));
    TEST_ASSERT_FALSE(washerExpired(5000, 5000, 3000));
}

static void test_washer_wraparound() {
    const uint32_t since = 0xFFFFF000u;
    const uint32_t now = 0x00000400u;   // 5120 ms later, millis() wrapped
    TEST_ASSERT_TRUE(washerExpired(since, now, 3000));
    TEST_ASSERT_FALSE(washerExpired(since, now, 20000));
    TEST_ASSERT_EQUAL_UINT32(14880, washerRemainingMs(since, now, 20000));
    TEST_ASSERT_EQUAL_UINT32(0, washerRemainingMs(since, now, 3000));
    // a 3000 ms pulse started just before the wrap ends exactly 3000 ms later
    TEST_ASSERT_FALSE(washerExpired(since, since + 2999u, 3000));
    TEST_ASSERT_TRUE(washerExpired(since, since + 3000u, 3000));
}

static void test_washer_remaining() {
    TEST_ASSERT_EQUAL_UINT32(3000, washerRemainingMs(100, 100, 3000));
    TEST_ASSERT_EQUAL_UINT32(2100, washerRemainingMs(100, 1000, 3000));
    TEST_ASSERT_EQUAL_UINT32(1, washerRemainingMs(100, 3099, 3000));
    TEST_ASSERT_EQUAL_UINT32(0, washerRemainingMs(100, 3100, 3000));
    TEST_ASSERT_EQUAL_UINT32(0, washerRemainingMs(100, 100000, 3000));   // long after: never underflows
}

static void test_port_to_set_roundtrip() {
    for (uint16_t set = 0; set <= 0xFF; set++) {
        TEST_ASSERT_EQUAL_HEX8((uint8_t)set,
            relaySetFromPort(RELAY_TABLE_PCA9557, relayPortMask(RELAY_TABLE_PCA9557, (uint8_t)set)));
        TEST_ASSERT_EQUAL_HEX8((uint8_t)set,
            relaySetFromPort(RELAY_TABLE_XL9535, relayPortMask(RELAY_TABLE_XL9535, (uint8_t)set)));
    }
    // relay_test telemetry: Relay_5 test-energized -> 16 on either board
    TEST_ASSERT_EQUAL_UINT8(16, relaySetFromPort(RELAY_TABLE_PCA9557, 0x08));   // IO3
    TEST_ASSERT_EQUAL_UINT8(16, relaySetFromPort(RELAY_TABLE_XL9535, 0x10));    // P0.4
    // aztec lock mask maps back to exactly Relay_4+5+6 on either board
    TEST_ASSERT_EQUAL_HEX8(AZ_LOCK, relaySetFromPort(RELAY_TABLE_PCA9557, 0x8C));
    TEST_ASSERT_EQUAL_HEX8(AZ_LOCK, relaySetFromPort(RELAY_TABLE_XL9535, 0x38));
}

// ---- detection -------------------------------------------------------------

static const uint16_t ACK_NONE = 0;
static const uint16_t ACK_PCA  = RELAY_ACK_PCA9557;
static const uint16_t ACK_XL20 = relayAckXl9535(0x20);
static const uint16_t ACK_XL25 = relayAckXl9535(0x25);
static const uint16_t ACK_BOTH = (uint16_t)(RELAY_ACK_PCA9557 | relayAckXl9535(0x20));
static const uint16_t ACK_TWO  = (uint16_t)(relayAckXl9535(0x20) | relayAckXl9535(0x27));
static const uint16_t ACK_TCA27 = relayAckXl9535(0x27);   // Relay_v2 as built
static const uint16_t ACK_PCA_TCA27 = (uint16_t)(RELAY_ACK_PCA9557 | relayAckXl9535(0x27));

static void assertDecision(RelayBoardKind kind, uint8_t addr, RelayBoardError err,
                           const RelayBoardDecision& d) {
    TEST_ASSERT_EQUAL_UINT8((uint8_t)kind, (uint8_t)d.kind);
    TEST_ASSERT_EQUAL_HEX8(addr, d.address);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)err, (uint8_t)d.error);
}

static void test_ack_bits() {
    TEST_ASSERT_EQUAL_HEX16(0x0001, relayAckXl9535(0x20));
    TEST_ASSERT_EQUAL_HEX16(0x0080, relayAckXl9535(0x27));
    TEST_ASSERT_EQUAL_HEX16(0x0000, relayAckXl9535(0x1F));
    TEST_ASSERT_EQUAL_HEX16(0x0000, relayAckXl9535(0x28));
    TEST_ASSERT_EQUAL_HEX16(0x0000, relayAckXl9535(0x1A));
    TEST_ASSERT_EQUAL_HEX16(0x0000, relayAckXl9535(0x1C));
}

static const RelayKindProbe PROBES[] = {RelayKindProbe::NOT_RUN, RelayKindProbe::XL9535,
                                        RelayKindProbe::TCA9554, RelayKindProbe::INCONCLUSIVE};
static const RelayKindProbe P_XL = RelayKindProbe::XL9535;
static const RelayKindProbe P_TCA = RelayKindProbe::TCA9554;

// Rows where the probe is not needed: the verdict must not change the decision whatever it is.
static void assertDecisionAnyProbe(RelayBoardKind kind, uint8_t addr, RelayBoardError err,
                                   uint16_t ack, RelayBoardSetting s) {
    for (RelayKindProbe p : PROBES) {
        const RelayBoardDecision d = relayBoardDecide(ack, s, p);
        assertDecision(kind, addr, err, d);
        TEST_ASSERT_FALSE(d.manualFallback);
    }
}

static void test_decide_auto() {
    const RelayBoardSetting s = RelayBoardSetting::AUTO;
    assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::NONE_FOUND, ACK_NONE, s);
    assertDecisionAnyProbe(RelayBoardKind::PCA9557, 0x1F, RelayBoardError::NONE, ACK_PCA, s);
    assertDecision(RelayBoardKind::XL9535, 0x20, RelayBoardError::NONE, relayBoardDecide(ACK_XL20, s, P_XL));
    assertDecision(RelayBoardKind::XL9535, 0x25, RelayBoardError::NONE, relayBoardDecide(ACK_XL25, s, P_XL));
    assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::BOTH_FOUND, ACK_BOTH, s);
    assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::MULTIPLE_XL9535, ACK_TWO, s);
    // 0x1F plus two addresses in 0x20..0x27: both_found wins (checked first)
    assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::BOTH_FOUND, (uint16_t)(ACK_PCA | ACK_TWO), s);
}

static void test_decide_pca9557() {
    const RelayBoardSetting s = RelayBoardSetting::PCA9557;
    assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::NONE_FOUND, ACK_NONE, s);
    assertDecisionAnyProbe(RelayBoardKind::PCA9557, 0x1F, RelayBoardError::NONE, ACK_PCA, s);
    assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::CFG_MISMATCH, ACK_XL20, s);
    assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::CFG_MISMATCH, ACK_TCA27, s);
    assertDecisionAnyProbe(RelayBoardKind::PCA9557, 0x1F, RelayBoardError::NONE, ACK_BOTH, s);
    assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::CFG_MISMATCH, ACK_TWO, s);
    assertDecisionAnyProbe(RelayBoardKind::PCA9557, 0x1F, RelayBoardError::NONE, (uint16_t)(ACK_PCA | ACK_TWO), s);
}

static void test_decide_xl9535() {
    const RelayBoardSetting s = RelayBoardSetting::XL9535;
    assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::NONE_FOUND, ACK_NONE, s);
    assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::CFG_MISMATCH, ACK_PCA, s);
    assertDecision(RelayBoardKind::XL9535, 0x20, RelayBoardError::NONE, relayBoardDecide(ACK_XL20, s, P_XL));
    assertDecision(RelayBoardKind::XL9535, 0x20, RelayBoardError::NONE, relayBoardDecide(ACK_BOTH, s, P_XL));
    assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::MULTIPLE_XL9535, ACK_TWO, s);
    assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::MULTIPLE_XL9535, (uint16_t)(ACK_PCA | ACK_TWO), s);
}

static void test_out_of_range_setting() {
    bool valid = true;
    TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayBoardSetting::AUTO, (uint8_t)relayBoardSettingFromRaw(0, valid));
    TEST_ASSERT_TRUE(valid);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayBoardSetting::PCA9557, (uint8_t)relayBoardSettingFromRaw(1, valid));
    TEST_ASSERT_TRUE(valid);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayBoardSetting::XL9535, (uint8_t)relayBoardSettingFromRaw(2, valid));
    TEST_ASSERT_TRUE(valid);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayBoardSetting::TCA9554, (uint8_t)relayBoardSettingFromRaw(3, valid));
    TEST_ASSERT_TRUE(valid);
    const uint8_t bad[] = {4, 7, 0x80, 0xFF};
    for (uint8_t raw : bad) {
        valid = true;
        RelayBoardSetting s = relayBoardSettingFromRaw(raw, valid);
        TEST_ASSERT_FALSE(valid);
        TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayBoardSetting::AUTO, (uint8_t)s);
        // ... and decides exactly like auto
        assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::BOTH_FOUND, ACK_BOTH, s);
        assertDecision(RelayBoardKind::XL9535, 0x20, RelayBoardError::NONE, relayBoardDecide(ACK_XL20, s, P_XL));
        assertDecision(RelayBoardKind::NONE, 0, RelayBoardError::KIND_UNKNOWN,
                       relayBoardDecide(ACK_XL20, s, RelayKindProbe::INCONCLUSIVE));
        TEST_ASSERT_TRUE(relayKindProbeNeeded(ACK_XL20, s));
    }
    // An out-of-range enum value passed straight in also behaves like auto.
    assertDecisionAnyProbe(RelayBoardKind::PCA9557, 0x1F, RelayBoardError::NONE, ACK_PCA, (RelayBoardSetting)9);
    assertDecision(RelayBoardKind::TCA9554, 0x27, RelayBoardError::NONE,
                   relayBoardDecide(ACK_TCA27, (RelayBoardSetting)9, P_TCA));
    assertDecision(RelayBoardKind::NONE, 0, RelayBoardError::KIND_UNKNOWN,
                   relayBoardDecide(ACK_TCA27, (RelayBoardSetting)9, RelayKindProbe::NOT_RUN));
    TEST_ASSERT_FALSE(relayKindProbeNeeded(ACK_PCA_TCA27, (RelayBoardSetting)9));
}

static void test_tokens() {
    RelayBoardSetting s = RelayBoardSetting::AUTO;
    TEST_ASSERT_TRUE(relayBoardSettingParse("xl9535", s));
    TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayBoardSetting::XL9535, (uint8_t)s);
    TEST_ASSERT_TRUE(relayBoardSettingParse("pca9557", s));
    TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayBoardSetting::PCA9557, (uint8_t)s);
    TEST_ASSERT_TRUE(relayBoardSettingParse("auto", s));
    TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayBoardSetting::AUTO, (uint8_t)s);
    TEST_ASSERT_FALSE(relayBoardSettingParse("", s));
    TEST_ASSERT_FALSE(relayBoardSettingParse("XL9535", s));
    TEST_ASSERT_FALSE(relayBoardSettingParse(nullptr, s));

    TEST_ASSERT_EQUAL_STRING("auto", relayBoardSettingToken(RelayBoardSetting::AUTO));
    TEST_ASSERT_EQUAL_STRING("none", relayBoardKindToken(RelayBoardKind::NONE));
    TEST_ASSERT_EQUAL_STRING("xl9535", relayBoardKindToken(RelayBoardKind::XL9535));
    TEST_ASSERT_EQUAL_STRING("pca9557", relayBoardKindToken(RelayBoardKind::PCA9557));
    TEST_ASSERT_NULL(relayBoardErrorToken(RelayBoardError::NONE));
    TEST_ASSERT_EQUAL_STRING("both_found", relayBoardErrorToken(RelayBoardError::BOTH_FOUND));
    TEST_ASSERT_EQUAL_STRING("none_found", relayBoardErrorToken(RelayBoardError::NONE_FOUND));
    TEST_ASSERT_EQUAL_STRING("multiple_xl9535", relayBoardErrorToken(RelayBoardError::MULTIPLE_XL9535));
    TEST_ASSERT_EQUAL_STRING("cfg_mismatch", relayBoardErrorToken(RelayBoardError::CFG_MISMATCH));
    TEST_ASSERT_EQUAL_STRING("init_failed", relayBoardErrorToken(RelayBoardError::INIT_FAILED));
}

// Existing numeric values never change (NVS, telemetry, MAVLink hardware version); new ones
// are appended.
static void test_enum_values_append_only() {
    TEST_ASSERT_EQUAL_UINT8(0, (uint8_t)RelayBoardSetting::AUTO);
    TEST_ASSERT_EQUAL_UINT8(1, (uint8_t)RelayBoardSetting::PCA9557);
    TEST_ASSERT_EQUAL_UINT8(2, (uint8_t)RelayBoardSetting::XL9535);
    TEST_ASSERT_EQUAL_UINT8(3, (uint8_t)RelayBoardSetting::TCA9554);
    TEST_ASSERT_EQUAL_UINT8(0, (uint8_t)RelayBoardKind::NONE);
    TEST_ASSERT_EQUAL_UINT8(1, (uint8_t)RelayBoardKind::PCA9557);
    TEST_ASSERT_EQUAL_UINT8(2, (uint8_t)RelayBoardKind::XL9535);
    TEST_ASSERT_EQUAL_UINT8(3, (uint8_t)RelayBoardKind::TCA9554);
    TEST_ASSERT_EQUAL_UINT8(0, (uint8_t)RelayBoardError::NONE);
    TEST_ASSERT_EQUAL_UINT8(1, (uint8_t)RelayBoardError::BOTH_FOUND);
    TEST_ASSERT_EQUAL_UINT8(2, (uint8_t)RelayBoardError::NONE_FOUND);
    TEST_ASSERT_EQUAL_UINT8(3, (uint8_t)RelayBoardError::MULTIPLE_XL9535);
    TEST_ASSERT_EQUAL_UINT8(4, (uint8_t)RelayBoardError::CFG_MISMATCH);
    TEST_ASSERT_EQUAL_UINT8(5, (uint8_t)RelayBoardError::INIT_FAILED);
    TEST_ASSERT_EQUAL_UINT8(6, (uint8_t)RelayBoardError::KIND_UNKNOWN);
}

static void test_tokens_tca9554() {
    RelayBoardSetting s = RelayBoardSetting::AUTO;
    TEST_ASSERT_TRUE(relayBoardSettingParse("tca9554", s));
    TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayBoardSetting::TCA9554, (uint8_t)s);
    TEST_ASSERT_FALSE(relayBoardSettingParse("TCA9554", s));
    TEST_ASSERT_FALSE(relayBoardSettingParse("relay_v2", s));
    // round trip setting token -> parse -> same setting, for every setting
    const RelayBoardSetting all[] = {RelayBoardSetting::AUTO, RelayBoardSetting::PCA9557,
                                     RelayBoardSetting::XL9535, RelayBoardSetting::TCA9554};
    for (RelayBoardSetting in : all) {
        RelayBoardSetting out = RelayBoardSetting::AUTO;
        TEST_ASSERT_TRUE(relayBoardSettingParse(relayBoardSettingToken(in), out));
        TEST_ASSERT_EQUAL_UINT8((uint8_t)in, (uint8_t)out);
    }
    TEST_ASSERT_EQUAL_STRING("tca9554", relayBoardSettingToken(RelayBoardSetting::TCA9554));
    TEST_ASSERT_EQUAL_STRING("tca9554", relayBoardKindToken(RelayBoardKind::TCA9554));
    TEST_ASSERT_EQUAL_STRING("TCA9554", relayBoardKindName(RelayBoardKind::TCA9554));
    TEST_ASSERT_EQUAL_STRING("kind_unknown", relayBoardErrorToken(RelayBoardError::KIND_UNKNOWN));
    TEST_ASSERT_EQUAL_STRING("multiple_xl9535", relayBoardErrorToken(RelayBoardError::MULTIPLE_XL9535));
    TEST_ASSERT_EQUAL_STRING("not_run", relayKindProbeToken(RelayKindProbe::NOT_RUN));
    TEST_ASSERT_EQUAL_STRING("xl9535", relayKindProbeToken(RelayKindProbe::XL9535));
    TEST_ASSERT_EQUAL_STRING("tca9554", relayKindProbeToken(RelayKindProbe::TCA9554));
    TEST_ASSERT_EQUAL_STRING("inconclusive", relayKindProbeToken(RelayKindProbe::INCONCLUSIVE));
}

// ---- TCA9554 (Relay_v2) table and masks ------------------------------------

static void test_tca9554_routing() {
    // Bench 2026-12-17: Relay_1=IO4 Relay_2=IO5 Relay_3=IO6 Relay_4=IO7 Relay_5=IO0 Relay_6=IO1 Relay_7=IO2 Relay_8=IO3
    const uint8_t expect[8] = {0x10, 0x20, 0x40, 0x80, 0x01, 0x02, 0x04, 0x08};
    for (uint8_t n = 1; n <= 8; n++) {
        TEST_ASSERT_EQUAL_HEX8(expect[n - 1], relayTableMask(RELAY_TABLE_TCA9554, n));
    }
    TEST_ASSERT_EQUAL_HEX8(0, relayTableMask(RELAY_TABLE_TCA9554, 0));
    TEST_ASSERT_EQUAL_HEX8(0, relayTableMask(RELAY_TABLE_TCA9554, 9));
    TEST_ASSERT_EQUAL_HEX8(0, relayTableMask(RELAY_TABLE_TCA9554, 255));
    // Relays 1..4 equal the PCA9557 table, relays 5..8 differ (never reuse it for Relay_v2)
    for (uint8_t n = 1; n <= 4; n++) {
        TEST_ASSERT_EQUAL_HEX8(relayTableMask(RELAY_TABLE_PCA9557, n), relayTableMask(RELAY_TABLE_TCA9554, n));
    }
    for (uint8_t n = 5; n <= 8; n++) {
        TEST_ASSERT_NOT_EQUAL(relayTableMask(RELAY_TABLE_PCA9557, n), relayTableMask(RELAY_TABLE_TCA9554, n));
    }
    for (uint16_t set = 0; set <= 0xFF; set++) {
        TEST_ASSERT_EQUAL_HEX8((uint8_t)set,
            relaySetFromPort(RELAY_TABLE_TCA9554, relayPortMask(RELAY_TABLE_TCA9554, (uint8_t)set)));
    }
    // relay_test telemetry: Relay_5 test-energized (IO0) -> 16
    TEST_ASSERT_EQUAL_UINT8(16, relaySetFromPort(RELAY_TABLE_TCA9554, 0x01));
}

static void test_aztec_masks_tca9554() {
    RelayPortMasks m = relayBuildMasks(RELAY_TABLE_TCA9554, AZ_IGN, AZ_START, AZ_LIGHT, AZ_LOCK,
                                       AZ_WASHER, AZ_RES);
    TEST_ASSERT_EQUAL_HEX8(0x10, m.ignition);
    TEST_ASSERT_EQUAL_HEX8(0x20, m.starter);
    TEST_ASSERT_EQUAL_HEX8(0x40, m.frontLight);
    TEST_ASSERT_EQUAL_HEX8(0x83, m.wheelLock);   // Relay_4 + Relay_5 + Relay_6 = IO7|IO0|IO1
    TEST_ASSERT_EQUAL_HEX8(0x08, m.washer);
    TEST_ASSERT_EQUAL_HEX8(0x04, m.reserved);
    TEST_ASSERT_TRUE(relayMasksValid(m));
}

static void test_quad_masks_tca9554() {
    RelayPortMasks m = relayBuildMasks(RELAY_TABLE_TCA9554, Q_IGN, Q_START, Q_LIGHT, Q_LOCK, Q_WASHER, Q_RES);
    TEST_ASSERT_EQUAL_HEX8(0x30, m.ignition);
    TEST_ASSERT_EQUAL_HEX8(0x40, m.starter);
    TEST_ASSERT_EQUAL_HEX8(0x80, m.frontLight);
    TEST_ASSERT_EQUAL_HEX8(0x03, m.wheelLock);
    TEST_ASSERT_EQUAL_HEX8(0x08, m.washer);
    TEST_ASSERT_EQUAL_HEX8(0x04, m.reserved);
    TEST_ASSERT_TRUE(relayMasksValid(m));
}

// ---- kind probe --------------------------------------------------------------

static void test_kind_probe_classify_all_16() {
    for (uint8_t bits = 0; bits < 16; bits++) {
        const bool a1 = bits & 1, p3 = bits & 2, p6 = bits & 4, a2 = bits & 8;
        RelayKindProbe expect = RelayKindProbe::INCONCLUSIVE;
        if (a1 && p3 && p6 && a2) expect = RelayKindProbe::XL9535;
        else if (a1 && p3 && !p6 && a2) expect = RelayKindProbe::TCA9554;
        TEST_ASSERT_EQUAL_UINT8_MESSAGE((uint8_t)expect, (uint8_t)relayKindProbeClassify(a1, p3, p6, a2),
                                        "classify");
    }
    // the two positive verdicts, spelled out
    TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayKindProbe::XL9535, (uint8_t)relayKindProbeClassify(true, true, true, true));
    TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayKindProbe::TCA9554, (uint8_t)relayKindProbeClassify(true, true, false, true));
    // a refused pointer 0x06 without the address ACK around it is NOT a TCA9554
    TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayKindProbe::INCONCLUSIVE, (uint8_t)relayKindProbeClassify(false, true, false, true));
    TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayKindProbe::INCONCLUSIVE, (uint8_t)relayKindProbeClassify(true, true, false, false));
    // a device refusing every pointer is not a TCA9554 either
    TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayKindProbe::INCONCLUSIVE, (uint8_t)relayKindProbeClassify(true, false, false, true));
}

static void test_kind_probe_combine() {
    for (RelayKindProbe a : PROBES) {
        for (RelayKindProbe b : PROBES) {
            const RelayKindProbe expect = (a == b) ? a : RelayKindProbe::INCONCLUSIVE;
            TEST_ASSERT_EQUAL_UINT8((uint8_t)expect, (uint8_t)relayKindProbeCombine(a, b));
        }
    }
    TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayKindProbe::INCONCLUSIVE,
                            (uint8_t)relayKindProbeCombine(RelayKindProbe::XL9535, RelayKindProbe::TCA9554));
}

static void test_kind_probe_needed() {
    const RelayBoardSetting settings[] = {RelayBoardSetting::AUTO, RelayBoardSetting::PCA9557,
                                          RelayBoardSetting::XL9535, RelayBoardSetting::TCA9554};
    // bus: none, 0x1F, one, 0x1F + one, two
    const uint16_t buses[] = {ACK_NONE, ACK_PCA, ACK_TCA27, ACK_PCA_TCA27, ACK_TWO};
    //                         none   1F     one    1F+one two
    const bool expect[4][5] = {{false, false, true,  false, false},    // auto
                               {false, false, false, false, false},    // pca9557
                               {false, false, true,  true,  false},    // xl9535
                               {false, false, true,  true,  false}};   // tca9554
    for (uint8_t si = 0; si < 4; si++) {
        for (uint8_t bi = 0; bi < 5; bi++) {
            TEST_ASSERT_EQUAL_MESSAGE(expect[si][bi], relayKindProbeNeeded(buses[bi], settings[si]), "needed");
        }
    }
    // every single address in 0x20..0x27 counts as "one"
    for (uint8_t a = 0x20; a <= 0x27; a++) {
        TEST_ASSERT_TRUE(relayKindProbeNeeded(relayAckXl9535(a), RelayBoardSetting::AUTO));
    }
}

// Every row of design D4, with each probe value where the row depends on it.
static void test_decide_d4_probe_rows() {
    const RelayBoardSetting AUTO = RelayBoardSetting::AUTO, XL = RelayBoardSetting::XL9535,
                            TCA = RelayBoardSetting::TCA9554;
    // any setting, nothing ACKs -> none_found
    assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::NONE_FOUND, ACK_NONE, XL);
    assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::NONE_FOUND, ACK_NONE, TCA);

    // auto, one
    RelayBoardDecision d = relayBoardDecide(ACK_TCA27, AUTO, P_XL);
    assertDecision(RelayBoardKind::XL9535, 0x27, RelayBoardError::NONE, d);
    TEST_ASSERT_FALSE(d.manualFallback);
    d = relayBoardDecide(ACK_TCA27, AUTO, P_TCA);
    assertDecision(RelayBoardKind::TCA9554, 0x27, RelayBoardError::NONE, d);
    TEST_ASSERT_FALSE(d.manualFallback);
    assertDecision(RelayBoardKind::TCA9554, 0x20, RelayBoardError::NONE, relayBoardDecide(ACK_XL20, AUTO, P_TCA));
    // auto + inconclusive / not run -> kind_unknown, never a guess
    assertDecision(RelayBoardKind::NONE, 0, RelayBoardError::KIND_UNKNOWN,
                   relayBoardDecide(ACK_TCA27, AUTO, RelayKindProbe::INCONCLUSIVE));
    assertDecision(RelayBoardKind::NONE, 0, RelayBoardError::KIND_UNKNOWN,
                   relayBoardDecide(ACK_TCA27, AUTO, RelayKindProbe::NOT_RUN));
    // auto, 0x1F + one -> both_found whatever the probe
    assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::BOTH_FOUND, ACK_PCA_TCA27, AUTO);

    // xl9535 / tca9554: none in 0x20..0x27 -> cfg_mismatch; two -> multiple
    assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::CFG_MISMATCH, ACK_PCA, TCA);
    assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::MULTIPLE_XL9535, ACK_TWO, TCA);
    assertDecisionAnyProbe(RelayBoardKind::NONE, 0, RelayBoardError::MULTIPLE_XL9535,
                           (uint16_t)(ACK_PCA | ACK_TWO), TCA);

    // xl9535, one
    d = relayBoardDecide(ACK_TCA27, XL, P_XL);
    assertDecision(RelayBoardKind::XL9535, 0x27, RelayBoardError::NONE, d);
    TEST_ASSERT_FALSE(d.manualFallback);
    d = relayBoardDecide(ACK_TCA27, XL, P_TCA);                     // contradicted -> cfg_mismatch
    assertDecision(RelayBoardKind::NONE, 0, RelayBoardError::CFG_MISMATCH, d);
    TEST_ASSERT_FALSE(d.manualFallback);
    d = relayBoardDecide(ACK_TCA27, XL, RelayKindProbe::INCONCLUSIVE);   // manual fallback
    assertDecision(RelayBoardKind::XL9535, 0x27, RelayBoardError::NONE, d);
    TEST_ASSERT_TRUE(d.manualFallback);
    d = relayBoardDecide(ACK_TCA27, XL, RelayKindProbe::NOT_RUN);        // NOT_RUN = inconclusive
    assertDecision(RelayBoardKind::XL9535, 0x27, RelayBoardError::NONE, d);
    TEST_ASSERT_TRUE(d.manualFallback);
    // 0x1F ignored under xl9535
    d = relayBoardDecide(ACK_PCA_TCA27, XL, P_XL);
    assertDecision(RelayBoardKind::XL9535, 0x27, RelayBoardError::NONE, d);
    assertDecision(RelayBoardKind::NONE, 0, RelayBoardError::CFG_MISMATCH, relayBoardDecide(ACK_PCA_TCA27, XL, P_TCA));

    // tca9554, one
    d = relayBoardDecide(ACK_TCA27, TCA, P_TCA);
    assertDecision(RelayBoardKind::TCA9554, 0x27, RelayBoardError::NONE, d);
    TEST_ASSERT_FALSE(d.manualFallback);
    d = relayBoardDecide(ACK_TCA27, TCA, P_XL);                      // contradicted -> cfg_mismatch
    assertDecision(RelayBoardKind::NONE, 0, RelayBoardError::CFG_MISMATCH, d);
    TEST_ASSERT_FALSE(d.manualFallback);
    d = relayBoardDecide(ACK_TCA27, TCA, RelayKindProbe::INCONCLUSIVE);  // manual fallback
    assertDecision(RelayBoardKind::TCA9554, 0x27, RelayBoardError::NONE, d);
    TEST_ASSERT_TRUE(d.manualFallback);
    d = relayBoardDecide(ACK_TCA27, TCA, RelayKindProbe::NOT_RUN);
    assertDecision(RelayBoardKind::TCA9554, 0x27, RelayBoardError::NONE, d);
    TEST_ASSERT_TRUE(d.manualFallback);
    // 0x1F ignored under tca9554
    assertDecision(RelayBoardKind::TCA9554, 0x27, RelayBoardError::NONE, relayBoardDecide(ACK_PCA_TCA27, TCA, P_TCA));

    // pca9557 never uses the probe; with 0x1F + one it takes the PCA9557 board
    assertDecisionAnyProbe(RelayBoardKind::PCA9557, 0x1F, RelayBoardError::NONE, ACK_PCA_TCA27,
                           RelayBoardSetting::PCA9557);
}

// Invariant over the whole input space: kind NONE <=> error != NONE; address 0 when NONE;
// a board in 0x20..0x27 is only ever latched at the single ACKing address; under auto a
// 0x20..0x27 board is only latched with a positive probe verdict of the same kind.
static void test_decide_exhaustive_invariants() {
    const RelayBoardSetting settings[] = {RelayBoardSetting::AUTO, RelayBoardSetting::PCA9557,
                                          RelayBoardSetting::XL9535, RelayBoardSetting::TCA9554};
    for (uint16_t ack = 0; ack < 0x200; ack++) {
        for (RelayBoardSetting s : settings) {
            for (RelayKindProbe p : PROBES) {
                const RelayBoardDecision d = relayBoardDecide(ack, s, p);
                TEST_ASSERT_EQUAL((d.kind == RelayBoardKind::NONE), (d.error != RelayBoardError::NONE));
                if (d.kind == RelayBoardKind::NONE) TEST_ASSERT_EQUAL_HEX8(0, d.address);
                if (d.kind == RelayBoardKind::XL9535 || d.kind == RelayBoardKind::TCA9554) {
                    TEST_ASSERT_EQUAL_UINT8(1, relayAckCount2x(ack));
                    TEST_ASSERT_EQUAL_HEX16(relayAckXl9535(d.address), (uint16_t)(ack & 0xFF));
                    if (s == RelayBoardSetting::AUTO) {
                        TEST_ASSERT_EQUAL_UINT8(d.kind == RelayBoardKind::XL9535 ? (uint8_t)RelayKindProbe::XL9535
                                                                                 : (uint8_t)RelayKindProbe::TCA9554,
                                                (uint8_t)p);
                    }
                    // a manual setting never yields the other 0x20..0x27 kind
                    if (s == RelayBoardSetting::XL9535) TEST_ASSERT_EQUAL_UINT8(2, (uint8_t)d.kind);
                    if (s == RelayBoardSetting::TCA9554) TEST_ASSERT_EQUAL_UINT8(3, (uint8_t)d.kind);
                }
                if (d.kind == RelayBoardKind::PCA9557) TEST_ASSERT_TRUE(ack & RELAY_ACK_PCA9557);
                if (d.manualFallback) {
                    TEST_ASSERT_TRUE(s == RelayBoardSetting::XL9535 || s == RelayBoardSetting::TCA9554);
                    TEST_ASSERT_TRUE(p == RelayKindProbe::NOT_RUN || p == RelayKindProbe::INCONCLUSIVE);
                }
                // the probe is needed exactly where its verdict can change the decision
                if (!relayKindProbeNeeded(ack, s)) {
                    const RelayBoardDecision ref = relayBoardDecide(ack, s, RelayKindProbe::NOT_RUN);
                    TEST_ASSERT_EQUAL_UINT8((uint8_t)ref.kind, (uint8_t)d.kind);
                    TEST_ASSERT_EQUAL_UINT8((uint8_t)ref.error, (uint8_t)d.error);
                    TEST_ASSERT_EQUAL_HEX8(ref.address, d.address);
                }
            }
        }
    }
}

// ---- simulated chips: probe sequence and wrong-kind init safety (design D3 / D6) --------
//
// Register-level models of the two chips sharing 0x20..0x27, and IRelayPort adapters that
// use exactly the command bytes of the real drivers (mirror of include/XL9535Expander.h
// REG_*_P0 and include/PCA9557Expander.h REG_* — those headers need Wire.h). A relay is
// energized when its pin is an output (config bit 0) AND its latch bit is 1 (active-high).

struct SimChip {
    virtual ~SimChip() {}
    bool present = true;
    uint32_t dataWrites = 0;   // transactions that carried a data byte (register writes)
    uint8_t energizedEver = 0; // OR of every energized bit seen after any transaction
    virtual bool hasReg(uint8_t reg) const = 0;
    virtual void storeReg(uint8_t reg, uint8_t v) = 0;
    virtual uint8_t loadReg(uint8_t reg) const = 0;
    virtual uint8_t energized() const = 0;

    bool addressAck() { return present; }
    bool pointerAck(uint8_t reg) { return present && hasReg(reg); }      // no data byte
    bool write(uint8_t reg, uint8_t v) {
        if (!present || !hasReg(reg)) return false;   // address / command byte NACK
        dataWrites++;
        storeReg(reg, v);
        energizedEver = (uint8_t)(energizedEver | energized());
        return true;
    }
    bool read(uint8_t reg, uint8_t& v) {
        if (!present || !hasReg(reg)) return false;
        v = loadReg(reg);
        return true;
    }
};

// TI TCA9554 (Relay_v2): 0 input, 1 output, 2 polarity, 3 config; NACKs pointers >= 0x04.
// Power-on (bench): output 0xFF, polarity 0x00, config 0xFF; inputs read 0 (gate pull-downs).
struct SimTca9554 : SimChip {
    uint8_t out = 0xFF, pol = 0x00, cfg = 0xFF;
    bool hasReg(uint8_t reg) const override { return reg <= 0x03; }
    void storeReg(uint8_t reg, uint8_t v) override {
        if (reg == 1) out = v; else if (reg == 2) pol = v; else if (reg == 3) cfg = v;   // reg 0 read-only
    }
    uint8_t loadReg(uint8_t reg) const override {
        if (reg == 0) {
            const uint8_t pins = (uint8_t)(out & (uint8_t)~cfg);   // inputs held low
            return (uint8_t)(pins ^ pol);
        }
        return reg == 1 ? out : (reg == 2 ? pol : cfg);
    }
    uint8_t energized() const override { return (uint8_t)(out & (uint8_t)~cfg); }
};

// XL9535 (PCA9535-compatible): 0/1 input, 2/3 output, 4/5 polarity, 6/7 config. P0 drives
// the relays. Power-on: outputs 0xFF, polarity 0x00, config 0xFF. P0 input pins (config 1)
// read `floatP0` (K8V5 opto-driver inputs, level unknown).
struct SimXl9535 : SimChip {
    uint8_t reg[8] = {0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0xFF, 0xFF};
    uint8_t floatP0 = 0x00;
    bool hasReg(uint8_t r) const override { return r <= 0x07; }
    void storeReg(uint8_t r, uint8_t v) override { if (r >= 2) reg[r] = v; }   // inputs read-only
    uint8_t loadReg(uint8_t r) const override {
        if (r == 0) {
            const uint8_t pins = (uint8_t)((reg[2] & (uint8_t)~reg[6]) | (floatP0 & reg[6]));
            return (uint8_t)(pins ^ reg[4]);
        }
        return reg[r];
    }
    uint8_t energized() const override { return (uint8_t)(reg[2] & (uint8_t)~reg[6]); }
};

// The XL9535Expander register map (P0 only) as an IRelayPort over a simulated chip.
struct XlPort : IRelayPort {
    SimChip& c;
    explicit XlPort(SimChip& chip) : c(chip) {}
    bool isPresent() override { return c.addressAck(); }
    bool writeOutputs(uint8_t v) override { return c.write(0x02, v); }
    bool writePolarity(uint8_t m) override { return c.write(0x04, m); }
    bool writeConfig(uint8_t m) override { return c.write(0x06, m); }
    bool readOutputRegister(uint8_t& v) override { return c.read(0x02, v); }
    bool readPins(uint8_t& v) override { return c.read(0x00, v); }
    uint8_t address() const override { return 0x27; }
    const char* name() const override { return "XL9535"; }
    uint8_t probeRangeMin() const override { return 0x20; }
    uint8_t probeRangeMax() const override { return 0x27; }
};

// The PCA9557Expander / TCA9554Expander register map as an IRelayPort over a simulated chip.
struct PcaPort : IRelayPort {
    SimChip& c;
    explicit PcaPort(SimChip& chip) : c(chip) {}
    bool isPresent() override { return c.addressAck(); }
    bool writeOutputs(uint8_t v) override { return c.write(0x01, v); }
    bool writePolarity(uint8_t m) override { return c.write(0x02, m); }
    bool writeConfig(uint8_t m) override { return c.write(0x03, m); }
    bool readOutputRegister(uint8_t& v) override { return c.read(0x01, v); }
    bool readPins(uint8_t& v) override { return c.read(0x00, v); }
    uint8_t address() const override { return 0x27; }
    const char* name() const override { return "TCA9554"; }
    uint8_t probeRangeMin() const override { return 0x20; }
    uint8_t probeRangeMax() const override { return 0x27; }
};

static RelayKindProbeResult probeChip(SimChip& c) {
    return relayKindProbeRun([&c]() { return c.addressAck(); },
                             [&c](uint8_t reg) { return c.pointerAck(reg); });
}

static void test_probe_sequence_on_sim_chips() {
    SimTca9554 tca;
    RelayKindProbeResult r = probeChip(tca);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayKindProbe::TCA9554, (uint8_t)r.verdict);
    TEST_ASSERT_EQUAL_HEX8(0x0B, r.steps[0]);   // a1, p3, a2 ACK; p6 NACK
    TEST_ASSERT_EQUAL_HEX8(0x0B, r.steps[1]);
    // the probe wrote nothing: registers still at power-on, no data byte ever sent
    TEST_ASSERT_EQUAL_UINT32(0, tca.dataWrites);
    TEST_ASSERT_EQUAL_HEX8(0xFF, tca.out);
    TEST_ASSERT_EQUAL_HEX8(0x00, tca.pol);
    TEST_ASSERT_EQUAL_HEX8(0xFF, tca.cfg);

    SimXl9535 xl;
    r = probeChip(xl);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayKindProbe::XL9535, (uint8_t)r.verdict);
    TEST_ASSERT_EQUAL_HEX8(0x0F, r.steps[0]);
    TEST_ASSERT_EQUAL_HEX8(0x0F, r.steps[1]);
    TEST_ASSERT_EQUAL_UINT32(0, xl.dataWrites);
    TEST_ASSERT_EQUAL_HEX8(0xFF, xl.reg[2]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, xl.reg[6]);

    // device gone: inconclusive (a pointer NACK alone is never read as "TCA9554")
    SimTca9554 gone;
    gone.present = false;
    TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayKindProbe::INCONCLUSIVE, (uint8_t)probeChip(gone).verdict);
}

static void test_probe_runs_must_agree() {
    // A glitch flips pointer 0x06 in the first run only: the runs disagree -> inconclusive.
    int call = 0;
    RelayKindProbeResult r = relayKindProbeRun([]() { return true; },
        [&call](uint8_t reg) {
            call++;
            if (reg == RELAY_KIND_PROBE_REG_DISCRIM) return call > 2;   // run 1 NACK, run 2 ACK
            return true;
        });
    TEST_ASSERT_EQUAL_UINT8((uint8_t)RelayKindProbe::INCONCLUSIVE, (uint8_t)r.verdict);
    TEST_ASSERT_EQUAL_HEX8(0x0B, r.steps[0]);
    TEST_ASSERT_EQUAL_HEX8(0x0F, r.steps[1]);
    // Every step of both runs is executed: 2 x (2 address + 2 pointer) transactions.
    int addr = 0, ptr = 0;
    relayKindProbeRun([&addr]() { addr++; return false; }, [&ptr](uint8_t) { ptr++; return false; });
    TEST_ASSERT_EQUAL_INT(4, addr);
    TEST_ASSERT_EQUAL_INT(4, ptr);
}

static void test_right_kind_init_never_glitches() {
    // Correct driver on its own chip: init verifies, and no relay is energized at ANY point of
    // the sequence (output 0x00 is latched before config enables the outputs).
    SimTca9554 tca;
    PcaPort tp(tca);
    const char* step = "x";
    TEST_ASSERT_TRUE(tp.initAllOff(&step));
    TEST_ASSERT_NULL(step);
    TEST_ASSERT_EQUAL_HEX8(0x00, tca.energizedEver);
    TEST_ASSERT_TRUE(tp.writeOutputs(0x40));   // quad starter on Relay_v2 = Relay_3 = IO6
    TEST_ASSERT_EQUAL_HEX8(0x40, tca.energized());

    SimXl9535 xl;
    XlPort xp(xl);
    TEST_ASSERT_TRUE(xp.initAllOff(&step));
    TEST_ASSERT_EQUAL_HEX8(0x00, xl.energizedEver);
    TEST_ASSERT_EQUAL_HEX8(0x00, xl.reg[6]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, xl.reg[7]);   // P1 never written

    // The hazard the order prevents: config first on a 0xFF latch energizes all eight.
    SimTca9554 bad;
    PcaPort bp(bad);
    TEST_ASSERT_TRUE(bp.writeConfig(0x00));
    TEST_ASSERT_EQUAL_HEX8(0xFF, bad.energizedEver);
}

static void test_wrong_kind_xl_driver_on_tca9554() {
    // XL9535 driver on a TCA9554: writes reg 0x02 (= TCA polarity), then 0x04 NACKs.
    SimTca9554 tca;
    XlPort port(tca);
    const char* step = nullptr;
    TEST_ASSERT_FALSE(port.initAllOff(&step));
    TEST_ASSERT_EQUAL_STRING("polarity", step);
    TEST_ASSERT_EQUAL_UINT32(1, tca.dataWrites);
    TEST_ASSERT_EQUAL_HEX8(0xFF, tca.cfg);       // config untouched: all inputs
    TEST_ASSERT_EQUAL_HEX8(0x00, tca.energizedEver);
    // the recovery re-init (seeded with any non-starter shadow) never gets further
    for (int i = 0; i < 5; i++) {
        TEST_ASSERT_FALSE(port.initPort(0x30, &step));
        TEST_ASSERT_EQUAL_STRING("polarity", step);
    }
    TEST_ASSERT_EQUAL_HEX8(0xFF, tca.cfg);
    TEST_ASSERT_EQUAL_HEX8(0x00, tca.energizedEver);
    TEST_ASSERT_EQUAL_HEX8(0xFF, tca.out);       // output latch never written by this driver
    // RelayController never sends a relay write while the boot init is pending (initPending_),
    // but even if one went out it would land in the TCA polarity register (0x02): nothing is
    // energized because the config register is never reached.
    port.writeOutputs(0x30);
    TEST_ASSERT_EQUAL_HEX8(0xFF, tca.cfg);
    TEST_ASSERT_EQUAL_HEX8(0x00, tca.energizedEver);
}

static void test_wrong_kind_tca_driver_on_xl9535() {
    // TCA9554/PCA9557-style driver on an XL9535: writes 0x01 (input P1, ignored), 0x02 (P0
    // latch -> 0x00), 0x03 (P1 latch), reads P0 pins. P0 config 0x06 is never written.
    const uint8_t floats[] = {0x00, 0xFF, 0x5A};
    for (uint8_t f : floats) {
        SimXl9535 xl;
        xl.floatP0 = f;
        PcaPort port(xl);
        const char* step = nullptr;
        const bool ok = port.initAllOff(&step);
        // "verifies" falsely only when the floating P0 inputs happen to read 0x00
        TEST_ASSERT_EQUAL(f == 0x00, ok);
        if (!ok) TEST_ASSERT_EQUAL_STRING("pin verify", step);
        TEST_ASSERT_EQUAL_HEX8(0xFF, xl.reg[6]);     // P0 config untouched: all inputs
        TEST_ASSERT_EQUAL_HEX8(0x00, xl.reg[2]);     // P0 latch ended up all-off
        TEST_ASSERT_EQUAL_HEX8(0x00, xl.energizedEver);
        // first relay command: latch write goes to input P1 (ignored), the pin verify fails
        uint8_t pins = 0;
        TEST_ASSERT_TRUE(port.writeOutputs(0x30));
        TEST_ASSERT_TRUE(port.readPins(pins));
        TEST_ASSERT_NOT_EQUAL(0x30, pins);
        TEST_ASSERT_EQUAL_HEX8(0x00, xl.energizedEver);
        // recovery re-init keeps it that way
        port.initPort(0x30, &step);
        TEST_ASSERT_EQUAL_HEX8(0xFF, xl.reg[6]);
        TEST_ASSERT_EQUAL_HEX8(0x00, xl.energizedEver);
    }
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_relay_n_encoding);
    RUN_TEST(test_tables_are_permutations);
    RUN_TEST(test_pca9557_routing);
    RUN_TEST(test_aztec_masks_pca9557);
    RUN_TEST(test_aztec_masks_xl9535);
    RUN_TEST(test_aztec_lock_with_functions);
    RUN_TEST(test_quad_masks_both_tables);
    RUN_TEST(test_set_invariants);
    RUN_TEST(test_washer_set_invariants);
    RUN_TEST(test_washer_pulse_bounds);
    RUN_TEST(test_washer_pulse_or_default);
    RUN_TEST(test_washer_start_decide);
    RUN_TEST(test_washer_expired_boundary);
    RUN_TEST(test_washer_wraparound);
    RUN_TEST(test_washer_remaining);
    RUN_TEST(test_port_to_set_roundtrip);
    RUN_TEST(test_ack_bits);
    RUN_TEST(test_decide_auto);
    RUN_TEST(test_decide_pca9557);
    RUN_TEST(test_decide_xl9535);
    RUN_TEST(test_out_of_range_setting);
    RUN_TEST(test_tokens);
    RUN_TEST(test_enum_values_append_only);
    RUN_TEST(test_tokens_tca9554);
    RUN_TEST(test_tca9554_routing);
    RUN_TEST(test_aztec_masks_tca9554);
    RUN_TEST(test_quad_masks_tca9554);
    RUN_TEST(test_kind_probe_classify_all_16);
    RUN_TEST(test_kind_probe_combine);
    RUN_TEST(test_kind_probe_needed);
    RUN_TEST(test_decide_d4_probe_rows);
    RUN_TEST(test_decide_exhaustive_invariants);
    RUN_TEST(test_probe_sequence_on_sim_chips);
    RUN_TEST(test_probe_runs_must_agree);
    RUN_TEST(test_right_kind_init_never_glitches);
    RUN_TEST(test_wrong_kind_xl_driver_on_tca9554);
    RUN_TEST(test_wrong_kind_tca_driver_on_xl9535);
    return UNITY_END();
}
