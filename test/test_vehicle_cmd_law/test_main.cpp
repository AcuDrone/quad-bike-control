// Native unit tests for the GCS vehicle-command law (include/VehicleCommandLaw.h,
// change add-gcs-vehicle-commands). Run: pio test -e native
#include <unity.h>
#include <math.h>
#include "VehicleCommandLaw.h"

void setUp() {}
void tearDown() {}

static const uint16_t CAPS_QUAD = 0x1F;

static VehicleCmdDecodeKind kindOf(float p1, float p2, uint16_t caps = CAPS_QUAD) {
    return vehicleCmdDecode(p1, p2, caps).kind;
}

// ---- Decode / whitelist ---------------------------------------------------------------------

static void test_decode_functions_accepted() {
    for (int fn = 1; fn <= 4; fn++) {
        VehicleCmdDecoded d = vehicleCmdDecode((float)fn, 0.0f, CAPS_QUAD);
        TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::FUNCTION, (int)d.kind);
        TEST_ASSERT_EQUAL(fn, (int)d.fn);
        TEST_ASSERT_EQUAL(0, d.value);
    }
    VehicleCmdDecoded q = vehicleCmdDecode(0.0f, 2.0f, CAPS_QUAD);
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::QUERY, (int)q.kind);
    TEST_ASSERT_EQUAL(2, q.value);
    VehicleCmdDecoded hb = vehicleCmdDecode(5.0f, 1.0f, 0x3F);
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::FUNCTION, (int)hb.kind);
    TEST_ASSERT_EQUAL((int)VehicleCmdFunction::HANDBRAKE, (int)hb.fn);
    TEST_ASSERT_EQUAL(1, hb.value);
}

static void test_decode_unknown_function() {
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::UNSUPPORTED, (int)kindOf(6.0f, 0.0f));   // bit6 clear
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::UNSUPPORTED, (int)kindOf(7.0f, 0.0f, 0xFF));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::UNSUPPORTED, (int)kindOf(7.0f, 1.0f, 0x5F));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::UNSUPPORTED, (int)kindOf(-1.0f, 0.0f));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::UNSUPPORTED, (int)kindOf(2.5f, 0.0f));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::UNSUPPORTED, (int)kindOf(NAN, 0.0f));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::UNSUPPORTED, (int)kindOf(INFINITY, 0.0f));
}

static void test_decode_capability_bits() {
    // Handbrake with bit5 clear (quad, or buggy without the X6 driver)
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::UNSUPPORTED, (int)kindOf(5.0f, 1.0f, 0x1F));
    // ...even with an invalid value: unsupported comes first
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::UNSUPPORTED, (int)kindOf(5.0f, 7.0f, 0x1F));
    // Gear H with bit1 clear
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::UNSUPPORTED, (int)kindOf(1.0f, 1.0f, 0x1D));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::FUNCTION, (int)kindOf(1.0f, 2.0f, 0x1D));
    // Lock with bit4 clear
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::UNSUPPORTED, (int)kindOf(4.0f, 1.0f, 0x0F));
    // No gears at all
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::UNSUPPORTED, (int)kindOf(1.0f, 0.0f, 0x1C));
}

static void test_decode_values() {
    // Tolerance: 0.005 off is the integer, 0.5 off is not.
    VehicleCmdDecoded d = vehicleCmdDecode(3.0f, 1.005f, CAPS_QUAD);
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::FUNCTION, (int)d.kind);
    TEST_ASSERT_EQUAL(1, d.value);
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::FUNCTION, (int)kindOf(2.995f, 0.0f));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::DENIED, (int)kindOf(3.0f, 0.5f));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::DENIED, (int)kindOf(2.0f, 1.5f));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::DENIED, (int)kindOf(2.0f, NAN));
    // Out of the table
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::DENIED, (int)kindOf(2.0f, 3.0f));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::DENIED, (int)kindOf(1.0f, -2.0f));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::DENIED, (int)kindOf(1.0f, 3.0f));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::DENIED, (int)kindOf(3.0f, 2.0f));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::DENIED, (int)kindOf(4.0f, -1.0f));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::DENIED, (int)kindOf(5.0f, 2.0f, 0x3F));
    // Every gear in the table
    for (int g = -1; g <= 2; g++) {
        TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::FUNCTION, (int)kindOf(1.0f, (float)g));
    }
    // Query: 0/1/2 only
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::DENIED, (int)kindOf(0.0f, 3.0f));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::DENIED, (int)kindOf(0.0f, -1.0f));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::QUERY, (int)kindOf(0.0f, 0.0f, 0));
}

// ---- ACK per interlock ----------------------------------------------------------------------

static VcmdGearInputs gearIn(bool mav, bool eng, bool init, bool at, bool speedOk) {
    VcmdGearInputs in;
    in.underMavlink = mav;
    in.engineRunning = eng;
    in.transInitialised = init;
    in.alreadyAtTarget = at;
    in.speedOk = speedOk;
    return in;
}

static void test_gear_interlocks() {
    bool set = true;
    VehicleCmdOutcome o = vcmdGearDecide(gearIn(false, true, true, false, true), set);   // fail-safe / web
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::TEMPORARILY_REJECTED, (int)o.result);
    TEST_ASSERT_EQUAL(VCMD_REASON_FAILSAFE, o.reason);
    TEST_ASSERT_FALSE(set);
    // Fail-safe first, before the engine check
    o = vcmdGearDecide(gearIn(false, false, false, false, false), set);
    TEST_ASSERT_EQUAL(VCMD_REASON_FAILSAFE, o.reason);
    o = vcmdGearDecide(gearIn(true, false, true, false, true), set);                     // engine off
    TEST_ASSERT_EQUAL(VCMD_REASON_ENGINE_OFF, o.reason);
    TEST_ASSERT_FALSE(set);
    o = vcmdGearDecide(gearIn(true, true, false, false, true), set);                     // not initialised
    TEST_ASSERT_EQUAL(VCMD_REASON_ENGINE_OFF, o.reason);
    o = vcmdGearDecide(gearIn(true, true, true, false, false), set);                     // speed (R/H/L)
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::TEMPORARILY_REJECTED, (int)o.result);
    TEST_ASSERT_EQUAL(VCMD_REASON_SPEED, o.reason);
    TEST_ASSERT_FALSE(set);
    // N at speed: the transmission interlock allows N (speedOk = true) → accepted (D-F)
    o = vcmdGearDecide(gearIn(true, true, true, false, true), set);
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::ACCEPTED, (int)o.result);
    TEST_ASSERT_TRUE(set);
    // Already at target: accepted, nothing moves (even at speed)
    o = vcmdGearDecide(gearIn(true, true, true, true, false), set);
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::ACCEPTED, (int)o.result);
    TEST_ASSERT_EQUAL(0, o.reason);
    TEST_ASSERT_FALSE(set);
}

static void test_ignition_interlocks() {
    VcmdIgnAction a = VcmdIgnAction::NONE;
    // OFF: always accepted (fail-safe / web / cranking), unless the relays are unavailable
    VehicleCmdOutcome o = vcmdIgnitionDecide(VCMD_IGN_OFF, false, true, true, a);
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::ACCEPTED, (int)o.result);
    TEST_ASSERT_EQUAL((int)VcmdIgnAction::OFF, (int)a);
    o = vcmdIgnitionDecide(VCMD_IGN_OFF, false, false, false, a);
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::FAILED, (int)o.result);
    TEST_ASSERT_EQUAL((int)VcmdIgnAction::NONE, (int)a);
    // ACC / ON not under MAVLink control → reason 3
    o = vcmdIgnitionDecide(VCMD_IGN_ACC, false, true, false, a);
    TEST_ASSERT_EQUAL(VCMD_REASON_FAILSAFE, o.reason);
    TEST_ASSERT_EQUAL((int)VcmdIgnAction::NONE, (int)a);
    o = vcmdIgnitionDecide(VCMD_IGN_ON, false, true, false, a);
    TEST_ASSERT_EQUAL(VCMD_REASON_FAILSAFE, o.reason);
    // ACC
    o = vcmdIgnitionDecide(VCMD_IGN_ACC, true, true, false, a);
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::ACCEPTED, (int)o.result);
    TEST_ASSERT_EQUAL((int)VcmdIgnAction::ACC, (int)a);
    // ON with the engine running → no crank; stopped → crank
    o = vcmdIgnitionDecide(VCMD_IGN_ON, true, true, true, a);
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::ACCEPTED, (int)o.result);
    TEST_ASSERT_EQUAL((int)VcmdIgnAction::IGNITION_NO_CRANK, (int)a);
    o = vcmdIgnitionDecide(VCMD_IGN_ON, true, true, false, a);
    TEST_ASSERT_EQUAL((int)VcmdIgnAction::CRANK, (int)a);
    // Relays unavailable → FAILED
    o = vcmdIgnitionDecide(VCMD_IGN_ON, true, false, false, a);
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::FAILED, (int)o.result);
}

static void test_light_and_lock() {
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::ACCEPTED, (int)vcmdLightDecide(true).result);   // any source
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::FAILED, (int)vcmdLightDecide(false).result);
    VehicleCmdOutcome o = vcmdLockDecide(false, true);   // web / fail-safe
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::TEMPORARILY_REJECTED, (int)o.result);
    TEST_ASSERT_EQUAL(VCMD_REASON_FAILSAFE, o.reason);
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::ACCEPTED, (int)vcmdLockDecide(true, true).result);
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::FAILED, (int)vcmdLockDecide(true, false).result);
}

// The RC decode and the "last change wins" trackers moved to include/RcRemoteLaw.h in 1.6.4
// (change add-rc-channels-remote-buttons); their cases live in test/test_rc_remote_law.

// ---- Caps, versions, IGN_STATE --------------------------------------------------------------

static void test_caps_and_qb_caps() {
    TEST_ASSERT_EQUAL_HEX16(0x1F, vehicleCapsMask(true, true, true, true, true, false, false));
    TEST_ASSERT_EQUAL_HEX16(0x3F, vehicleCapsMask(true, true, true, true, true, true, false));
    TEST_ASSERT_EQUAL_HEX16(0x0F, vehicleCapsMask(true, true, true, true, false, false, false));
    TEST_ASSERT_EQUAL_INT32(16777247, qbCapsValue(0x1F, 1));
    TEST_ASSERT_EQUAL_INT32(16777279, qbCapsValue(0x3F, 1));
    TEST_ASSERT_EQUAL_HEX32(0, (uint32_t)qbCapsValue(0xFFFF, 1) & 0x00FF0000u);
    TEST_ASSERT_EQUAL_HEX32(0x0100FFFFu, (uint32_t)qbCapsValue(0xFFFF, 1));
}

// ---- Headlight washer (param1 6, change add-headlight-washer-relay) ------------------------

static void test_washer_decode() {
    // bit6 set (washer fitted): 0 / 1 decode as the function
    for (int v = 0; v <= 1; v++) {
        VehicleCmdDecoded d = vehicleCmdDecode(6.0f, (float)v, 0x5F);
        TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::FUNCTION, (int)d.kind);
        TEST_ASSERT_EQUAL((int)VehicleCmdFunction::WASHER, (int)d.fn);
        TEST_ASSERT_EQUAL(v, d.value);
    }
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::FUNCTION, (int)kindOf(6.0f, 1.0f, 0x7F));
    // bit6 clear (washer not fitted, quad 0x1F / buggy 0x3F): UNSUPPORTED for stop and wash
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::UNSUPPORTED, (int)kindOf(6.0f, 0.0f, 0x1F));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::UNSUPPORTED, (int)kindOf(6.0f, 1.0f, 0x1F));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::UNSUPPORTED, (int)kindOf(6.0f, 1.0f, 0x3F));
    // ... unsupported before the value check
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::UNSUPPORTED, (int)kindOf(6.0f, 2.0f, 0x1F));
    // Values outside 0/1
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::DENIED, (int)kindOf(6.0f, 2.0f, 0x5F));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::DENIED, (int)kindOf(6.0f, 0.5f, 0x5F));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::DENIED, (int)kindOf(6.0f, NAN, 0x5F));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::DENIED, (int)kindOf(6.0f, -1.0f, 0x5F));
}

static void test_washer_interlocks() {
    // wash, in order: not under MAVLink → 3; relays down → FAILED; ignition not ok → 5; else ACCEPTED
    VehicleCmdOutcome o = vcmdWasherDecide(1, false, true, true);
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::TEMPORARILY_REJECTED, (int)o.result);
    TEST_ASSERT_EQUAL(VCMD_REASON_FAILSAFE, o.reason);
    o = vcmdWasherDecide(1, false, false, false);   // source first
    TEST_ASSERT_EQUAL(VCMD_REASON_FAILSAFE, o.reason);
    o = vcmdWasherDecide(1, true, false, false);    // relays before ignition
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::FAILED, (int)o.result);
    TEST_ASSERT_EQUAL(0, o.reason);
    o = vcmdWasherDecide(1, true, true, false);
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::TEMPORARILY_REJECTED, (int)o.result);
    TEST_ASSERT_EQUAL(VCMD_REASON_IGNITION_OFF, o.reason);
    TEST_ASSERT_EQUAL(5, VCMD_REASON_IGNITION_OFF);
    o = vcmdWasherDecide(1, true, true, true);
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::ACCEPTED, (int)o.result);
    TEST_ASSERT_EQUAL(0, o.reason);
    // stop: accepted in every source and ignition state; FAILED only with the relays down
    for (int mav = 0; mav <= 1; mav++) {
        for (int ign = 0; ign <= 1; ign++) {
            o = vcmdWasherDecide(0, mav != 0, true, ign != 0);
            TEST_ASSERT_EQUAL((int)VehicleCmdResult::ACCEPTED, (int)o.result);
            o = vcmdWasherDecide(0, mav != 0, false, ign != 0);
            TEST_ASSERT_EQUAL((int)VehicleCmdResult::FAILED, (int)o.result);
        }
    }
}

static void test_washer_caps() {
    // quad: lock fitted, no handbrake; buggy: lock + handbrake (X6 initialised)
    TEST_ASSERT_EQUAL_HEX16(0x5F, vehicleCapsMask(true, true, true, true, true, false, true));
    TEST_ASSERT_EQUAL_HEX16(0x1F, vehicleCapsMask(true, true, true, true, true, false, false));
    TEST_ASSERT_EQUAL_HEX16(0x7F, vehicleCapsMask(true, true, true, true, true, true, true));
    TEST_ASSERT_EQUAL_HEX16(0x3F, vehicleCapsMask(true, true, true, true, true, true, false));
    TEST_ASSERT_EQUAL_HEX16(0x40, VCMD_LAW_CAP_WASHER);
    TEST_ASSERT_EQUAL_INT32(16777311, qbCapsValue(0x5F, 1));
    TEST_ASSERT_EQUAL_INT32(16777343, qbCapsValue(0x7F, 1));
    TEST_ASSERT_EQUAL_INT32(16777247, qbCapsValue(0x1F, 1));
}

static void test_version_codes() {
    TEST_ASSERT_EQUAL_INT32(10528, firmwareVersionCode("1.5.28"));
    TEST_ASSERT_EQUAL_INT32(10530, firmwareVersionCode("1.5.30"));
    TEST_ASSERT_EQUAL_INT32(21003, firmwareVersionCode("2.10.3"));
    TEST_ASSERT_EQUAL_INT32(0, firmwareVersionCode("1.5"));
    TEST_ASSERT_EQUAL_INT32(0, firmwareVersionCode("1.5.x"));
    TEST_ASSERT_EQUAL_INT32(0, firmwareVersionCode(""));
    static_assert(firmwareVersionCode("1.5.30") == 10530, "constexpr");
    TEST_ASSERT_EQUAL_HEX32(0x00020100, (uint32_t)hardwareVersionCode(0, 1, 2));
    TEST_ASSERT_EQUAL_HEX32(0x00020200, (uint32_t)hardwareVersionCode(0, 2, 2));
    TEST_ASSERT_EQUAL_HEX32(0x00000100, (uint32_t)hardwareVersionCode(0, 1, 0));
    // Relay_v2 TCA9554 = RelayBoardKind 3, since 1.6.9 (quad / buggy)
    TEST_ASSERT_EQUAL_HEX32(0x00030100, (uint32_t)hardwareVersionCode(0, 1, 3));
    TEST_ASSERT_EQUAL_HEX32(0x00030200, (uint32_t)hardwareVersionCode(0, 2, 3));
}

static void test_ign_state_code() {
    TEST_ASSERT_EQUAL(0, ignStateCode(0, false));
    TEST_ASSERT_EQUAL(1, ignStateCode(1, false));
    TEST_ASSERT_EQUAL(3, ignStateCode(1, true));    // pre-crank dwell
    TEST_ASSERT_EQUAL(2, ignStateCode(2, false));
    TEST_ASSERT_EQUAL(3, ignStateCode(3, false));
    TEST_ASSERT_EQUAL(0, ignStateCode(0, true));    // OFF never reads as cranking
}

// ---- Handbrake (aztec) -----------------------------------------------------------------------

static void test_park_brake_ack() {
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::ACCEPTED, (int)vehicleCmdParkBrakeAck(ParkBrakeResult::STARTED).result);
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::ACCEPTED, (int)vehicleCmdParkBrakeAck(ParkBrakeResult::STARTED_SPEED_UNKNOWN).result);
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::ACCEPTED, (int)vehicleCmdParkBrakeAck(ParkBrakeResult::REVERSING).result);
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::ACCEPTED, (int)vehicleCmdParkBrakeAck(ParkBrakeResult::ALREADY_RUNNING).result);
    VehicleCmdOutcome o = vehicleCmdParkBrakeAck(ParkBrakeResult::REFUSED_MOVING);
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::TEMPORARILY_REJECTED, (int)o.result);
    TEST_ASSERT_EQUAL(VCMD_REASON_PBRAKE_SPEED, o.reason);
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::FAILED, (int)vehicleCmdParkBrakeAck(ParkBrakeResult::REFUSED_DRIVER).result);
    TEST_ASSERT_EQUAL((int)VehicleCmdResult::FAILED, (int)vehicleCmdParkBrakeAck(ParkBrakeResult::REFUSED_NVS).result);
    // Never reason 3
    const ParkBrakeResult all[] = {ParkBrakeResult::STARTED, ParkBrakeResult::STARTED_SPEED_UNKNOWN,
                                   ParkBrakeResult::ALREADY_RUNNING, ParkBrakeResult::REVERSING,
                                   ParkBrakeResult::REFUSED_MOVING, ParkBrakeResult::REFUSED_DRIVER,
                                   ParkBrakeResult::REFUSED_NVS};
    for (ParkBrakeResult r : all) {
        TEST_ASSERT_NOT_EQUAL(VCMD_REASON_FAILSAFE, vehicleCmdParkBrakeAck(r).reason);
    }
}

static void test_park_brake_caps() {
    // Buggy with the X6 driver: 0x3F, QB_CAPS 16777279; without it: 0x1F and function 5 unsupported
    // (washer not fitted, the default). Washer fitted: 0x7F / 0x5F, QB_CAPS 16777343 / 16777311.
    const uint16_t withDriver = vehicleCapsMask(true, true, true, true, true, true, false);
    const uint16_t noDriver   = vehicleCapsMask(true, true, true, true, true, false, false);
    TEST_ASSERT_EQUAL_HEX16(0x7F, vehicleCapsMask(true, true, true, true, true, true, true));
    TEST_ASSERT_EQUAL_HEX16(0x5F, vehicleCapsMask(true, true, true, true, true, false, true));
    TEST_ASSERT_EQUAL_INT32(16777343, qbCapsValue(0x7F, 1));
    TEST_ASSERT_EQUAL_INT32(16777311, qbCapsValue(0x5F, 1));
    TEST_ASSERT_EQUAL_HEX16(0x3F, withDriver);
    TEST_ASSERT_EQUAL_INT32(16777279, qbCapsValue(withDriver, 1));
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::FUNCTION, (int)vehicleCmdDecode(5.0f, 0.0f, withDriver).kind);
    TEST_ASSERT_EQUAL((int)VehicleCmdDecodeKind::UNSUPPORTED, (int)vehicleCmdDecode(5.0f, 0.0f, noDriver).kind);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_decode_functions_accepted);
    RUN_TEST(test_decode_unknown_function);
    RUN_TEST(test_decode_capability_bits);
    RUN_TEST(test_decode_values);
    RUN_TEST(test_gear_interlocks);
    RUN_TEST(test_ignition_interlocks);
    RUN_TEST(test_light_and_lock);
    RUN_TEST(test_caps_and_qb_caps);
    RUN_TEST(test_washer_decode);
    RUN_TEST(test_washer_interlocks);
    RUN_TEST(test_washer_caps);
    RUN_TEST(test_version_codes);
    RUN_TEST(test_ign_state_code);
    RUN_TEST(test_park_brake_ack);
    RUN_TEST(test_park_brake_caps);
    return UNITY_END();
}
