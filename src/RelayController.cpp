#include "RelayController.h"
#include <Preferences.h>
#include "Debug.h"
#include "EventJournal.h"
#include "I2cBusRecovery.h"

// Journal values never contain spaces: "pin read" -> "pin_read".
namespace {
struct JTok {
    char s[24];
    explicit JTok(const char* in) {
        size_t i = 0;
        for (; in != nullptr && in[i] != '\0' && i < sizeof(s) - 1; i++) s[i] = (in[i] == ' ') ? '_' : in[i];
        s[i] = '\0';
        if (i == 0) { s[0] = '?'; s[1] = '\0'; }
    }
};
}  // namespace

// Relay-number sets (Constants.h) and the three Relay_N -> bit tables (RelayBoardLaw.h) are
// checked at compile time: the sets are disjoint, non-empty and cover all eight relays;
// each table is a permutation of the eight port bits; and the masks mapped through EVERY
// table are disjoint and OR to 0xFF. begin() repeats the mask check at runtime for the
// detected board. The wheel-lock set exists only where the lock is fitted.
#if RELAY_WHEEL_LOCK_FITTED
#define RELAY_SET_WHEEL_LOCK_OR_0_ RELAY_SET_WHEEL_LOCK
#else
#define RELAY_SET_WHEEL_LOCK_OR_0_ 0
#endif
static_assert(relaySetsValid(RELAY_SET_IGNITION, RELAY_SET_STARTER, RELAY_SET_FRONT_LIGHT,
                             RELAY_SET_WHEEL_LOCK_OR_0_, RELAY_SET_WASHER, RELAY_SET_RESERVED),
              "relay function sets overlap, are empty or do not cover all eight relays");
// The headlight washer is Relay_8 alone on both vehicles — Relay_7 (faulty on some boards)
// must never slip into a function.
static_assert(RELAY_SET_WASHER == RELAY_N(8), "the headlight washer must be Relay_8 alone");
static_assert(WASHER_LAW_PULSE_MS_MIN == WASHER_PULSE_MS_MIN &&
              WASHER_LAW_PULSE_MS_MAX == WASHER_PULSE_MS_MAX &&
              WASHER_LAW_PULSE_MS_DEFAULT == WASHER_PULSE_MS_DEFAULT,
              "WasherLaw.h literals disagree with Constants.h");
static_assert(relayTableIsPermutation(RELAY_TABLE_PCA9557) && relayTableIsPermutation(RELAY_TABLE_XL9535) &&
              relayTableIsPermutation(RELAY_TABLE_TCA9554),
              "relay board tables must map relays 1..8 onto all eight port bits");
static_assert(relayMasksValid(relayBuildMasks(RELAY_TABLE_PCA9557, RELAY_SET_IGNITION, RELAY_SET_STARTER,
                                              RELAY_SET_FRONT_LIGHT, RELAY_SET_WHEEL_LOCK_OR_0_,
                                              RELAY_SET_WASHER, RELAY_SET_RESERVED)),
              "relay masks on the PCA9557 board overlap or leave a gap");
static_assert(relayMasksValid(relayBuildMasks(RELAY_TABLE_XL9535, RELAY_SET_IGNITION, RELAY_SET_STARTER,
                                              RELAY_SET_FRONT_LIGHT, RELAY_SET_WHEEL_LOCK_OR_0_,
                                              RELAY_SET_WASHER, RELAY_SET_RESERVED)),
              "relay masks on the XL9535 board overlap or leave a gap");
static_assert(relayMasksValid(relayBuildMasks(RELAY_TABLE_TCA9554, RELAY_SET_IGNITION, RELAY_SET_STARTER,
                                              RELAY_SET_FRONT_LIGHT, RELAY_SET_WHEEL_LOCK_OR_0_,
                                              RELAY_SET_WASHER, RELAY_SET_RESERVED)),
              "relay masks on the TCA9554 (Relay_v2) board overlap or leave a gap");
#if !RELAY_WHEEL_LOCK_FITTED
// Aztec: the PCA9557 masks must stay exactly what the bench-verified build used.
static_assert(relayPortMask(RELAY_TABLE_PCA9557, RELAY_SET_IGNITION) == 0x10 &&
              relayPortMask(RELAY_TABLE_PCA9557, RELAY_SET_STARTER) == 0x20 &&
              relayPortMask(RELAY_TABLE_PCA9557, RELAY_SET_FRONT_LIGHT) == 0x40 &&
              relayPortMask(RELAY_TABLE_PCA9557, RELAY_SET_RESERVED) == 0x8F,
              "aztec PCA9557 relay masks changed");
#else
// Quad bike: the PCA9557 masks must stay exactly what the bench-verified build used.
static_assert(relayPortMask(RELAY_TABLE_PCA9557, RELAY_SET_IGNITION) == 0x30 &&
              relayPortMask(RELAY_TABLE_PCA9557, RELAY_SET_STARTER) == 0x40 &&
              relayPortMask(RELAY_TABLE_PCA9557, RELAY_SET_FRONT_LIGHT) == 0x80 &&
              relayPortMask(RELAY_TABLE_PCA9557, RELAY_SET_WHEEL_LOCK) == 0x0C &&
              relayPortMask(RELAY_TABLE_PCA9557, RELAY_SET_WASHER) == 0x02 &&
              relayPortMask(RELAY_TABLE_PCA9557, RELAY_SET_RESERVED) == 0x01,
              "quad PCA9557 relay masks changed");
// ... and the XL9535 masks (identity routing).
static_assert(relayPortMask(RELAY_TABLE_XL9535, RELAY_SET_IGNITION) == 0x03 &&
              relayPortMask(RELAY_TABLE_XL9535, RELAY_SET_STARTER) == 0x04 &&
              relayPortMask(RELAY_TABLE_XL9535, RELAY_SET_FRONT_LIGHT) == 0x08 &&
              relayPortMask(RELAY_TABLE_XL9535, RELAY_SET_WHEEL_LOCK) == 0x30 &&
              relayPortMask(RELAY_TABLE_XL9535, RELAY_SET_WASHER) == 0x80 &&
              relayPortMask(RELAY_TABLE_XL9535, RELAY_SET_RESERVED) == 0x40,
              "quad XL9535 relay masks changed");
// ... and the TCA9554 (Relay_v2) masks (change add-tca9554-relay-board-detection D7).
static_assert(relayPortMask(RELAY_TABLE_TCA9554, RELAY_SET_IGNITION) == 0x30 &&
              relayPortMask(RELAY_TABLE_TCA9554, RELAY_SET_STARTER) == 0x40 &&
              relayPortMask(RELAY_TABLE_TCA9554, RELAY_SET_FRONT_LIGHT) == 0x80 &&
              relayPortMask(RELAY_TABLE_TCA9554, RELAY_SET_WHEEL_LOCK) == 0x03 &&
              relayPortMask(RELAY_TABLE_TCA9554, RELAY_SET_WASHER) == 0x08 &&
              relayPortMask(RELAY_TABLE_TCA9554, RELAY_SET_RESERVED) == 0x04,
              "quad TCA9554 relay masks changed");
#endif
static_assert(PCA9557_ADDR_RELAYS == RELAY_LAW_PCA9557_ADDR &&
              XL9535_ADDR_MIN == RELAY_LAW_XL9535_ADDR_MIN && XL9535_ADDR_MAX == RELAY_LAW_XL9535_ADDR_MAX &&
              XL9535_ADDR_MIN == XL9535Expander::ADDR_MIN && XL9535_ADDR_MAX == XL9535Expander::ADDR_MAX,
              "relay board addresses disagree between Constants.h, RelayBoardLaw.h and the driver");
static_assert(XL9535_ADDR_MAX - XL9535_ADDR_MIN + 1 == 8, "one XL9535 instance per address 0x20..0x27");
static_assert(TCA9554_ADDR_MIN == RELAY_LAW_TCA9554_ADDR_MIN && TCA9554_ADDR_MAX == RELAY_LAW_TCA9554_ADDR_MAX &&
              TCA9554_ADDR_MIN == TCA9554Expander::ADDR_MIN && TCA9554_ADDR_MAX == TCA9554Expander::ADDR_MAX &&
              TCA9554_ADDR_MIN == XL9535_ADDR_MIN && TCA9554_ADDR_MAX == XL9535_ADDR_MAX,
              "TCA9554 addresses disagree between Constants.h, RelayBoardLaw.h and the driver");

RelayController::RelayController(TwoWire& bus)
    : pca_(bus, PCA9557_ADDR_RELAYS),
      xl_{ {bus, 0x20}, {bus, 0x21}, {bus, 0x22}, {bus, 0x23},
           {bus, 0x24}, {bus, 0x25}, {bus, 0x26}, {bus, 0x27} },
      tca_{ {bus, 0x20}, {bus, 0x21}, {bus, 0x22}, {bus, 0x23},
            {bus, 0x24}, {bus, 0x25}, {bus, 0x26}, {bus, 0x27} },
      port_(nullptr),
      table_(nullptr),
      boardKind_(RelayBoardKind::NONE),
      boardAddr_(0),
      bootSetting_(RelayBoardSetting::AUTO),
      storedSetting_(RelayBoardSetting::AUTO),
      boardError_(RelayBoardError::NONE),
      maskIgnition_(0),
      maskStarter_(0),
      maskFrontLight_(0),
#if RELAY_WHEEL_LOCK_FITTED
      maskWheelLock_(0),
#endif
      maskWasher_(0),
      maskReserved_(0),
      outputShadow_(0x00),
      initialized_(false),
      faulted_(false),
      starterInhibit_(false),
      allOffEscalation_(false),
      initPending_(false),
      lastRecoverMs_(0),
      recoverFailLogged_(false),
      currentIgnitionState_(IgnitionState::OFF),
      frontLightOn_(false),
#if RELAY_WHEEL_LOCK_FITTED
      wheelLockOn_(false),
#else
      wheelLockRejectLogged_(false),
#endif
      crankingStartTime_(0),
      isCranking_(false),
      testMask_(0),
      testOnSince_{},
      ignitionHighSince_(0),
      crankArmed_(false),
      precrankDwellMs_(ACC_PRECRANK_DWELL_MS),
      crankMaxMs_(CRANKING_TIMEOUT),
      crankLimitMs_(CRANKING_TIMEOUT),
      washerOn_(false),
      washerFitted_(false),
      washerSince_(0),
      washerLimitMs_(WASHER_PULSE_MS_DEFAULT),
      washerPulseMs_(WASHER_PULSE_MS_DEFAULT) {
}

RelayBoardSetting RelayController::loadBoardSetting() {
    // Read-only open: fails (→ auto) while the namespace has never been written.
    Preferences prefs;
    uint8_t raw = (uint8_t)RelayBoardSetting::AUTO;
    if (prefs.begin(RELAY_BOARD_NVS_NS, true)) {
        raw = prefs.getUChar(RELAY_BOARD_NVS_KEY, (uint8_t)RelayBoardSetting::AUTO);
        prefs.end();
    }
    bool valid = true;
    RelayBoardSetting setting = relayBoardSettingFromRaw(raw, valid);
    if (!valid) {
        // Logged and treated as auto; deliberately NOT rewritten (a newer firmware may own it).
        Debug::printfFeature(DebugFeature::RELAY,
            "[RELAY] WARNING: stored relay board setting %u is out of range — using auto\n",
            (unsigned)raw);
    }
    return setting;
}

bool RelayController::saveBoardSetting(RelayBoardSetting setting) {
    // Persist first; the RAM copy (telemetry relay_board_cfg) changes only once NVS holds it.
    // One key in the controller-owned "relay" namespace — never clear() it.
    Preferences prefs;
    bool ok = false;
    if (prefs.begin(RELAY_BOARD_NVS_NS, false)) {
        ok = prefs.putUChar(RELAY_BOARD_NVS_KEY, (uint8_t)setting) == sizeof(uint8_t);
        prefs.end();
    }
    if (!ok) {
        Debug::printlnFeature(DebugFeature::RELAY, "[RELAY] ERROR: relay board setting not saved");
        return false;
    }
    storedSetting_ = setting;
    Debug::printfFeature(DebugFeature::RELAY,
        "[RELAY] Relay board setting stored: %s (active: %s @0x%02X, applies after reboot)\n",
        relayBoardSettingToken(setting), relayBoardKindName(boardKind_), (unsigned)getBoardAddress());
    return true;
}

RelayKindProbeResult RelayController::runKindProbe(uint8_t address) {
    // Raw transactions on the bus bound at construction. A pointer-only write is the address,
    // ONE command byte and STOP: it only moves the chip's internal command pointer (every
    // driver transaction sets it again), so no register can change. Error 4 on this core is
    // not bus evidence for I2cBusRecovery, so a NACKed pointer triggers no bus restart.
    TwoWire& bus = pca_.bus();
    return relayKindProbeRun(
        [&bus, address]() {
            bus.beginTransmission(address);
            return bus.endTransmission() == 0;
        },
        [&bus, address](uint8_t reg) {
            bus.beginTransmission(address);
            bus.write(reg);
            return bus.endTransmission() == 0;
        });
}

void RelayController::logDetectionFault(uint16_t ackMask, const RelayKindProbeResult& probe) {
    static const char* const reasons[] = {
        "", "both relay boards answer (0x1F and an address in 0x20..0x27) — select one in the web UI",
        "no relay board answers at 0x1F or 0x20..0x27",
        "more than one device answers in 0x20..0x27 — fix the address straps/pads",
        "the selected relay board does not answer, or the kind probe found the other board "
        "(setting does not match the bus)",
        "initialization failed",
        "the kind probe could not tell XL9535 from TCA9554 in 0x20..0x27 — choose xl9535 or "
        "tca9554 in the web UI"
    };
    const uint8_t idx = (uint8_t)boardError_;
    Debug::printfFeature(DebugFeature::RELAY,
        "[RELAY] ERROR: relay board detection failed (%s, setting %s, probe mask 0x%03X, kind probe %s "
        "steps 0x%X/0x%X): %s — every relay stays OFF, nothing written; reboot after fixing\n",
        relayBoardErrorToken(boardError_), relayBoardSettingToken(bootSetting_), (unsigned)ackMask,
        relayKindProbeToken(probe.verdict), (unsigned)probe.steps[0], (unsigned)probe.steps[1],
        idx < sizeof(reasons) / sizeof(reasons[0]) ? reasons[idx] : "?");

    // Report what the PCA9557 block (0x18-0x1F) and the XL9535/TCA9554 block (0x20-0x27) look like
    // on THIS bus, so a mis-strapped board or a board on the wrong connector is obvious from
    // one line. 0x1A / 0x1C are the on-board expanders on I2C2 — listed, never taken for a
    // relay board. Bounded (16 zero-length probes) and non-blocking.
    char found[16 * 6 + 1];
    size_t used = 0;
    const uint8_t lo = pca_.probeRangeMin() < RELAY_LAW_SCAN_ADDR_MIN ? pca_.probeRangeMin() : RELAY_LAW_SCAN_ADDR_MIN;
    const uint8_t hi = xl_[0].probeRangeMax() > RELAY_LAW_SCAN_ADDR_MAX ? xl_[0].probeRangeMax() : RELAY_LAW_SCAN_ADDR_MAX;
    for (uint8_t addr = lo; addr <= hi && used < sizeof(found); addr++) {
        PCA9557Expander probe(pca_.bus(), addr);   // zero-length write only
        if (probe.isPresent()) {
            used += snprintf(found + used, sizeof(found) - used, " 0x%02X", addr);
        }
    }
    Debug::printfFeature(DebugFeature::RELAY,
        "[RELAY] I2C scan 0x%02X-0x%02X (0x1A/0x1C = on-board expanders, not relay boards):%s\n",
        lo, hi, used ? found : " none");
}

bool RelayController::begin() {
    initialized_ = false;
    faulted_ = false;
    starterInhibit_ = false;
    allOffEscalation_ = false;
    initPending_ = false;
    recoverFailLogged_ = false;
    outputShadow_ = 0x00;
    testMask_ = 0;
    port_ = nullptr;
    table_ = nullptr;
    boardKind_ = RelayBoardKind::NONE;
    boardAddr_ = 0;
    boardError_ = RelayBoardError::NONE;

    // Tracked state starts safe whatever happens below.
    currentIgnitionState_ = IgnitionState::OFF;
    frontLightOn_ = false;
#if RELAY_WHEEL_LOCK_FITTED
    wheelLockOn_ = false;    // the port is written all-off below, lock included
#endif
    ignitionHighSince_ = 0;
    crankArmed_ = false;
    isCranking_ = false;
    washerOn_ = false;

    // 1. Setting (absent / out-of-range → auto)
    bootSetting_ = loadBoardSetting();
    storedSetting_ = bootSetting_;

    // 2. Detection: nine zero-length probes (0x1F, 0x20..0x27) — nothing is written.
    uint16_t ack = 0;
    if (pca_.isPresent()) {
        ack |= RELAY_ACK_PCA9557;
    }
    for (uint8_t i = 0; i < 8; i++) {
        if (xl_[i].isPresent()) {
            ack |= relayAckXl9535(xl_[i].address());
        }
    }

    // 2b. Kind probe (XL9535 vs TCA9554) at the single ACKing 0x20..0x27 address, only when
    //     the decision needs it — still before any register write to any device.
    RelayKindProbeResult probe{RelayKindProbe::NOT_RUN, {}};
    if (relayKindProbeNeeded(ack, bootSetting_)) {
        const uint8_t probeAddr = relayAckFirst2x(ack);
        probe = runKindProbe(probeAddr);
        Debug::printfFeature(DebugFeature::RELAY,
            "[RELAY] Kind probe @0x%02X: %s (runs: steps 0x%X / 0x%X; bit0 addr, bit1 ptr 0x03, "
            "bit2 ptr 0x06, bit3 addr)\n",
            (unsigned)probeAddr, relayKindProbeToken(probe.verdict),
            (unsigned)probe.steps[0], (unsigned)probe.steps[1]);
    }

    const RelayBoardDecision d = relayBoardDecide(ack, bootSetting_, probe.verdict);
    if (d.error != RelayBoardError::NONE) {
        // Never a guess: no write to any device, every setter a logging no-op, no retry.
        boardError_ = d.error;
        logDetectionFault(ack, probe);
        EventJournal::log(JSrc::RELAY, JLvl::E, "board_error", "board=none addr=0 why=%s ack=0x%03X probe=%s",
                          relayBoardErrorToken(boardError_), (unsigned)ack, relayKindProbeToken(probe.verdict));
        return false;
    }
    if (d.manualFallback) {
        // Manual xl9535 / tca9554 setting, probe inconclusive: the setting decides (owner
        // decision 2026-12-18). A wrong manual choice still cannot energize a relay (design D6).
        Debug::printfFeature(DebugFeature::RELAY,
            "[RELAY] WARNING: kind probe @0x%02X %s — using %s from the setting, NOT confirmed by "
            "the probe\n",
            (unsigned)d.address, relayKindProbeToken(probe.verdict), relayBoardKindName(d.kind));
        EventJournal::log(JSrc::RELAY, JLvl::W, "board_probe", "board=%s addr=0x%02X probe=%s src=setting",
                          relayBoardKindName(d.kind), (unsigned)d.address, relayKindProbeToken(probe.verdict));
    }

    // 3. Latch the board and build its masks.
    IRelayPort* port = nullptr;
    if (d.kind == RelayBoardKind::PCA9557) {
        port = &pca_;
        table_ = &RELAY_TABLE_PCA9557;
    } else if (d.kind == RelayBoardKind::TCA9554) {
        port = &tca_[d.address - TCA9554_ADDR_MIN];
        table_ = &RELAY_TABLE_TCA9554;
    } else {
        port = &xl_[d.address - XL9535_ADDR_MIN];
        table_ = &RELAY_TABLE_XL9535;
    }
    const RelayPortMasks m = relayBuildMasks(*table_, RELAY_SET_IGNITION, RELAY_SET_STARTER,
                                             RELAY_SET_FRONT_LIGHT, RELAY_SET_WHEEL_LOCK_OR_0_,
                                             RELAY_SET_WASHER, RELAY_SET_RESERVED);
    if (!relayMasksValid(m)) {
        // Unreachable while the static_asserts above hold; refuse to drive the port anyway.
        Debug::printlnFeature(DebugFeature::RELAY,
            "[RELAY] ERROR: relay masks overlap or leave a gap — relay port NOT initialized");
        table_ = nullptr;
        boardError_ = RelayBoardError::INIT_FAILED;
        return false;
    }
    maskIgnition_ = m.ignition;
    maskStarter_ = m.starter;
    maskFrontLight_ = m.frontLight;
#if RELAY_WHEEL_LOCK_FITTED
    maskWheelLock_ = m.wheelLock;
#endif
    maskWasher_ = m.washer;
    maskReserved_ = m.reserved;
    port_ = port;
    boardKind_ = d.kind;
    boardAddr_ = d.address;

    Debug::printfFeature(DebugFeature::RELAY,
        "[RELAY] Relay board: %s @0x%02X (setting %s, kind probe %s); masks ign 0x%02X start 0x%02X "
        "light 0x%02X washer 0x%02X reserved 0x%02X\n",
        port_->name(), boardAddr_, relayBoardSettingToken(bootSetting_), relayKindProbeToken(probe.verdict),
        maskIgnition_, maskStarter_, maskFrontLight_, maskWasher_, maskReserved_);

    // 4. Hardware-safe all-off init (output → polarity → config → pin verify).
    initialized_ = true;   // the board is latched from here on, even if the init fails
    const char* step = nullptr;
    if (!port_->initAllOff(&step)) {
        Debug::printfFeature(DebugFeature::RELAY,
            "[RELAY] ERROR: %s @0x%02X all-off init failed at step '%s' — relays unavailable, "
            "retrying every %u ms\n",
            port_->name(), boardAddr_, step ? step : "?", (unsigned)RELAY_RECOVER_MS);
        faulted_ = true;
        initPending_ = true;
        recoverFailLogged_ = true;     // this episode is already logged
        lastRecoverMs_ = millis();
        boardError_ = RelayBoardError::INIT_FAILED;
        EventJournal::log(JSrc::RELAY, JLvl::E, "board_error", "board=%s addr=0x%02X why=init_failed step=%s err=%u",
                          port_->name(), (unsigned)boardAddr_, JTok(step).s, (unsigned)port_->lastError());
        return false;
    }

    Debug::printfFeature(DebugFeature::RELAY,
        "[RELAY] Initialized on %s @0x%02X: all 8 relays OFF (pins verified)\n",
        port_->name(), boardAddr_);
    return true;
}

void RelayController::setIgnitionState(IgnitionState state) {
    if (!initialized_ || faulted_) {
        Debug::printfFeature(DebugFeature::RELAY,
            "[RELAY] Ignition command %s ignored — relay expander unavailable\n",
            getRelayIgnitionStateName(state));
        return;
    }

    if (currentIgnitionState_ != state) {
        Debug::printfFeature(DebugFeature::RELAY, "[RELAY] Ignition: %s -> %s\n",
                     getRelayIgnitionStateName(currentIgnitionState_),
                     getRelayIgnitionStateName(state));

        if (state == IgnitionState::CRANKING && starterInhibit_) {
            Debug::printlnFeature(DebugFeature::RELAY,
                "[RELAY] Crank refused — starter fault latched until a relay write verifies");
            return;
        }

        // A real ignition command takes the port over from the web relay test: every
        // test bit is dropped before the function relays are written.
        if (state != IgnitionState::OFF) {
            clearRelayTests("ignition command takes over");
        }

        // The ignition/ECU line (ignition mask) is HIGH in
        // ACC/IGNITION/CRANKING, LOW only in OFF. Start the pre-crank dwell clock on the
        // LOW->HIGH edge; reset it only on OFF (jitter between ACC and IGNITION keeps the
        // ignition line powered, so it must NOT reset).
        bool ignitionWasHigh = (currentIgnitionState_ != IgnitionState::OFF);
        bool ignitionWillBeHigh = (state != IgnitionState::OFF);
        if (!ignitionWasHigh && ignitionWillBeHigh) {
            ignitionHighSince_ = millis();
        } else if (!ignitionWillBeHigh) {
            ignitionHighSince_ = 0;
        }

        // If entering CRANKING state, start timer
        if (state == IgnitionState::CRANKING) {
            crankingStartTime_ = millis();
            crankLimitMs_ = crankMaxMs_;   // latched: a change mid-crank applies from the next attempt
            isCranking_ = true;
            Debug::printfFeature(DebugFeature::RELAY, "[RELAY] Cranking started - monitoring RPM and timeout (limit %u ms)\n",
                                 (unsigned)crankLimitMs_);
        } else if (currentIgnitionState_ == IgnitionState::CRANKING) {
            // Exiting CRANKING state
            isCranking_ = false;
        }

        // Moving to OFF or ACC cancels any pending or active crank, and re-arms the
        // retry gesture (a subsequent fresh IGNITION selection will crank again).
        if (state == IgnitionState::OFF || state == IgnitionState::ACC) {
            crankArmed_ = false;
        }

        // The headlight washer runs only with the ignition on and never during a crank:
        // ignition OFF and the starter engaging end it in this same write.
        if (state == IgnitionState::OFF) {
            abortWasher("ign_off");
        } else if (state == IgnitionState::CRANKING) {
            abortWasher("crank");
        }

        currentIgnitionState_ = state;
        updateRelays();
    }
}

void RelayController::requestCrank() {
    if (!initialized_ || faulted_ || starterInhibit_) {
        Debug::printlnFeature(DebugFeature::RELAY,
            "[RELAY] Crank request ignored — relay expander unavailable or starter fault latched");
        return;
    }
    // Bring up the ignition/ECU line first (starts the dwell clock) if it was off.
    if (currentIgnitionState_ == IgnitionState::OFF) {
        setIgnitionState(IgnitionState::ACC);
    }
    // Don't disturb a crank already in progress.
    if (isCranking_) {
        return;
    }
    crankArmed_ = true;
    Debug::printlnFeature(DebugFeature::RELAY, "[RELAY] Crank armed - waiting for ignition-line pre-crank dwell");
    // A crank armed ends a washer pulse at once (the pump must not overlap the dwell / crank).
    if (abortWasher("crank")) {
        updateRelays();
    }
}

void RelayController::setFrontLight(bool on) {
    if (!initialized_ || faulted_) {
        Debug::printfFeature(DebugFeature::RELAY,
            "[RELAY] Front light command (%s) ignored — relay expander unavailable\n",
            on ? "ON" : "OFF");
        return;
    }
    if (frontLightOn_ != on) {
        Debug::printfFeature(DebugFeature::RELAY, "[RELAY] Front Light: %s\n", on ? "ON" : "OFF");
        if (on) {
            clearRelayTests("front light command takes over");
        }
        frontLightOn_ = on;
        updateRelays();
    }
}

bool RelayController::setWheelLock(bool locked) {
#if RELAY_WHEEL_LOCK_FITTED
    // Quad bike: the lock drives the wheel-lock mask (RELAY_SET_WHEEL_LOCK: Relay_5 + Relay_6).
    if (!initialized_ || faulted_) {
        Debug::printfFeature(DebugFeature::RELAY,
            "[RELAY] Wheel lock command (%s) ignored — relay expander unavailable\n",
            locked ? "LOCKED" : "UNLOCKED");
        return false;
    }
    if (wheelLockOn_ != locked) {
        Debug::printfFeature(DebugFeature::RELAY, "[RELAY] Front Wheel Lock: %s\n", locked ? "LOCKED" : "UNLOCKED");
        if (locked) {
            clearRelayTests("wheel lock command takes over");
        }
        wheelLockOn_ = locked;
        updateRelays();
    }
    return true;
#else
    // Not fitted (aztec): no relay behind the wheel-lock function.
    // Reject rather than "succeed" silently; the port is never touched, so the
    // reserved lock relays (Relay_4..Relay_6) can't be energized through this path.
    // Release requests (web `set_wheel_lock` false, GCS lock OFF) are trivially
    // satisfied (the lock is never engaged).
    if (!locked) {
        return true;
    }
    if (!wheelLockRejectLogged_) {
        wheelLockRejectLogged_ = true;
        Debug::printlnFeature(DebugFeature::RELAY,
            "[RELAY] Wheel lock request rejected — front-wheel lock not fitted on this vehicle "
            "(further requests ignored silently)");
    }
    return false;
#endif
}

void RelayController::allOff() {
    Debug::printlnFeature(DebugFeature::RELAY, "[RELAY] Fail-safe: All relays OFF");

    // Update state (a fitted wheel lock deliberately holds its last state)
    currentIgnitionState_ = IgnitionState::OFF;
    frontLightOn_ = false;
    isCranking_ = false;
    ignitionHighSince_ = 0;      // OFF resets the pre-crank dwell
    crankArmed_ = false;   // abort any pending crank
    abortWasher("all_off");
    clearRelayTests("fail-safe all-off");

    if (!initialized_) {
        Debug::printlnFeature(DebugFeature::RELAY,
            "[RELAY] Fail-safe write skipped — relay expander never initialized");
        return;
    }

    // The fail-safe direction is always attempted, even while faulted.
    updateRelays();
}

void RelayController::update(uint16_t engineRpm) {
    if (!initialized_) {
        return;  // degraded: the rest of the vehicle keeps running
    }

    if (faulted_) {
        // writePort() already dropped the test bits when the fault was raised; this
        // keeps it so if anything set one since.
        const bool testsCleared = clearRelayTests("relay expander faulted");
        const bool washerCleared = abortWasher("fault");
        if (testsCleared || washerCleared) {
            outputShadow_ = computeShadow();
        }
        // While the starter escalation is latched the shadow is already all-off.
        if (allOffEscalation_) {
            outputShadow_ = 0x00;
        }
        // Every RELAY_RECOVER_MS the single attempt is replaced by a re-init of the port
        // (a reset expander has lost its configuration — XL9535 VIN brown-out).
        uint32_t now = millis();
        if ((now - lastRecoverMs_) >= RELAY_RECOVER_MS) {
            lastRecoverMs_ = now;
            attemptRecovery();
            return;
        }
        // Otherwise keep pushing the safe state, one attempt per call, until it verifies.
        // Not while the boot init is pending: an unconfigured port is touched only by the
        // ordered re-init above.
        if (!initPending_) {
            writePort(outputShadow_, 1);
        }
        return;  // no crank logic while the port cannot be trusted
    }

    // Web relay test auto-off (RELAY_TEST_TIMEOUT_MS, starter RELAY_TEST_STARTER_MAX_MS).
    expireRelayTests();

    // Headlight washer pulse end — before the crank block, whose early returns must not skip it.
    if (washerOn_ && washerExpired(washerSince_, millis(), washerLimitMs_)) {
        washerOn_ = false;
        Debug::printfFeature(DebugFeature::RELAY, "[RELAY] Headlight washer OFF after %u ms\n",
                             (unsigned)washerLimitMs_);
        updateRelays();
    }

    // Fire a pending (armed) crank once the ignition-line pre-crank dwell is satisfied.
    if (crankArmed_ && !isCranking_) {
        CrankArmedAction action = crankArmedDecide(engineRpm, ENGINE_RUNNING_RPM_THRESHOLD,
                                                   ignitionHighSince_, millis(), precrankDwellMs_);
        if (action == CrankArmedAction::SUPPRESS) {
            // Engine already running — suppress the crank, settle into IGNITION.
            crankArmed_ = false;
            Debug::printfFeature(DebugFeature::RELAY, "[RELAY] Crank suppressed - engine already running (RPM: %d)\n", engineRpm);
            setIgnitionState(IgnitionState::IGNITION);
            return;
        }
        if (action == CrankArmedAction::ENGAGE) {
            crankArmed_ = false;
            Debug::printfFeature(DebugFeature::RELAY, "[RELAY] Pre-crank dwell satisfied (%u ms) - engaging starter\n",
                                 (unsigned)precrankDwellMs_);
            setIgnitionState(IgnitionState::CRANKING);  // sets isCranking_ / crankingStartTime_
        }
        // else (WAIT): keep holding ACC (ignition mask high, starter mask low) until the dwell elapses
    }

    // Only monitor if currently cranking
    if (!isCranking_ || currentIgnitionState_ != IgnitionState::CRANKING) {
        return;
    }

    uint32_t now = millis();
    uint32_t crankingDuration = now - crankingStartTime_;

    // Check if engine has started (RPM above threshold)
    if (engineRpm >= ENGINE_RUNNING_RPM_THRESHOLD) {
        Debug::printfFeature(DebugFeature::RELAY, "[RELAY] Engine started! RPM: %d - stopping cranking\n", engineRpm);
        setIgnitionState(IgnitionState::IGNITION);
        return;
    }

    // Check if cranking timeout exceeded
    if (crankTimedOut(crankingStartTime_, now, crankLimitMs_)) {
        Debug::printfFeature(DebugFeature::RELAY, "[RELAY] Cranking timeout (%lu ms, limit %u ms) - stopping cranking\n",
                             (unsigned long)crankingDuration, (unsigned)crankLimitMs_);
        Debug::printlnFeature(DebugFeature::RELAY, "[RELAY] WARNING: Engine did not start");
        setIgnitionState(IgnitionState::IGNITION);
        return;
    }
}

uint8_t RelayController::computeShadow() const {
    bool ignitionLine = (currentIgnitionState_ != IgnitionState::OFF);
    // The starter FUNCTION bit is ONLY ever set in CRANKING (a web test of the starter
    // relay is the only other way, ignition OFF only and capped at RELAY_TEST_STARTER_MAX_MS).
    bool starter = (currentIgnitionState_ == IgnitionState::CRANKING);

    // Start from all-off so the reserved relays (RELAY_SET_RESERVED: the spares, and
    // on aztec the three pending locks) are written off unless the web relay test
    // energizes one. Relay numbers per vehicle: see RelayController.h.
    uint8_t shadow = 0x00;
    shadow = withMask(shadow, maskIgnition_,   ignitionLine);
    shadow = withMask(shadow, maskStarter_,    starter);
    shadow = withMask(shadow, maskFrontLight_, frontLightOn_);
#if RELAY_WHEEL_LOCK_FITTED
    shadow = withMask(shadow, maskWheelLock_,  wheelLockOn_);
#endif
    shadow = withMask(shadow, maskWasher_,     washerOn_);             // headlight washer pulse
    shadow &= (uint8_t)~maskReserved_;                                 // belt and braces
    shadow |= testMask_;                                               // web relay test (ignition OFF only)
    return shadow;
}

void RelayController::updateRelays() {
    uint8_t shadow = computeShadow();
    outputShadow_ = shadow;
    writePort(shadow);
}

bool RelayController::clearRelayTests(const char* why) {
    if (testMask_ == 0) {
        return false;
    }
    Debug::printfFeature(DebugFeature::RELAY,
        "[RELAY] Test relays forced OFF (relays 0x%02X) — %s\n",
        (unsigned)getRelayTestBitsFromMask(testMask_), why);
    testMask_ = 0;
    return true;
}

void RelayController::expireRelayTests() {
    if (testMask_ == 0) {
        return;
    }
    uint32_t now = millis();
    bool changed = false;
    for (uint8_t n = 1; n <= 8; n++) {
        uint8_t mask = relayIoMask(n);
        if ((testMask_ & mask) == 0) {
            continue;
        }
        uint32_t limit = (mask & maskStarter_) ? RELAY_TEST_STARTER_MAX_MS : RELAY_TEST_TIMEOUT_MS;
        if ((now - testOnSince_[n - 1]) >= limit) {
            testMask_ &= (uint8_t)~mask;
            changed = true;
            Debug::printfFeature(DebugFeature::RELAY,
                "[RELAY] Test Relay_%u auto-OFF after %lu ms\n", n, (unsigned long)limit);
        }
    }
    if (changed) {
        updateRelays();
    }
}

uint8_t RelayController::getRelayTestBitsFromMask(uint8_t portBits) const {
    // Through the active board's table, so the bitfield means the same relays on either board.
    return table_ ? relaySetFromPort(*table_, portBits) : (uint8_t)0;
}

uint8_t RelayController::getRelayTestBits() const {
    if (!isAvailable()) {
        return 0;
    }
    // From the shadow (what was last written and verified), limited to the test bits
    // so a function relay is never reported as a test relay.
    return getRelayTestBitsFromMask(outputShadow_ & testMask_);
}

bool RelayController::setRelayTest(uint8_t relayNumber, bool on, const char*& reason) {
    reason = nullptr;
    if (relayNumber < 1 || relayNumber > 8) {
        reason = "Relay number must be 1-8";
        Debug::printfFeature(DebugFeature::RELAY,
            "[RELAY] Test request for relay %u rejected — %s\n", relayNumber, reason);
        return false;
    }
    // 0 while no board was detected — refused just below as "unavailable".
    uint8_t mask = relayIoMask(relayNumber);
    if (!initialized_ || faulted_ || mask == 0) {
        reason = "Relay expander unavailable";
        Debug::printfFeature(DebugFeature::RELAY,
            "[RELAY] Test Relay_%u %s ignored — relay expander unavailable\n",
            relayNumber, on ? "ON" : "OFF");
        return false;
    }

    if (!on) {
        if ((testMask_ & mask) == 0) {
            return true;   // already off
        }
        testMask_ &= (uint8_t)~mask;
        Debug::printfFeature(DebugFeature::RELAY, "[RELAY] Test Relay_%u OFF\n", relayNumber);
        updateRelays();
        return true;       // a failed write faults the driver, which drops every test bit
    }

    // ON: only on a quiet port — ignition OFF, no crank pending, no function relay
    // energized (light off, wheel lock released where fitted).
    if (currentIgnitionState_ != IgnitionState::OFF || crankArmed_ || isCranking_) {
        reason = "Relay test only allowed with ignition OFF";
    } else if (frontLightOn_) {
        reason = "Relay test refused - front light is on (all relay functions must be off)";
    }
#if RELAY_WHEEL_LOCK_FITTED
    else if (wheelLockOn_) {
        reason = "Relay test refused - wheel lock is engaged (all relay functions must be off)";
    }
#endif
    if (reason) {
        Debug::printfFeature(DebugFeature::RELAY,
            "[RELAY] Test Relay_%u ON rejected — %s\n", relayNumber, reason);
        return false;
    }
    if (testMask_ & mask) {
        return true;       // already on; the auto-off timer keeps running from the first ON
    }

    testMask_ |= mask;
    testOnSince_[relayNumber - 1] = millis();
    Debug::printfFeature(DebugFeature::RELAY, "[RELAY] Test Relay_%u ON (auto-off in %lu ms)\n",
        relayNumber,
        (unsigned long)((mask & maskStarter_) ? RELAY_TEST_STARTER_MAX_MS : RELAY_TEST_TIMEOUT_MS));
    updateRelays();
    if (!isAvailable()) {
        reason = "Relay write did not verify - all test relays forced off";
        return false;
    }
    return true;
}

bool RelayController::writePort(uint8_t value, uint8_t attempts) {
    if (!initialized_ || port_ == nullptr || initPending_) {
        // No board, or the boot init has not verified yet: only attemptRecovery() may
        // touch an unconfigured port (its config may still be all-inputs).
        return false;
    }

    uint8_t pins = 0;
    const char* failStep = "write";
    for (uint8_t attempt = 0; attempt < attempts; attempt++) {
        // Verify on the PINS (input register), not the latch: a reset expander (config
        // back to inputs, relays dropped) keeps a latch that could still read back fine.
        const bool wrote = port_->writeOutputs(value);
        const bool read = wrote && port_->readPins(pins);
        failStep = !wrote ? "write" : (!read ? "read" : "verify");
        if (wrote && read && pins == value) {

            if (faulted_) {
                faulted_ = false;
                allOffEscalation_ = false;
                starterInhibit_ = false;
                recoverFailLogged_ = false;
                Debug::printlnFeature(DebugFeature::RELAY,
                    "[RELAY] Relay expander verified clean again — fault cleared");
                EventJournal::log(JSrc::I2C, JLvl::I, "relay_ok", "addr=0x%02X value=0x%02X",
                                  (unsigned)port_->address(), (unsigned)value);
            }
            return true;
        }
    }

    // Any starter bit set in the failed write escalates (the mask is one relay today,
    // but treat it as a mask so a paralleled starter would still escalate).
    bool starterWasSet = (value & maskStarter_) != 0;
    if (!faulted_) {
        Debug::printfFeature(DebugFeature::RELAY,
            "[RELAY] FAULT: port write 0x%02X did not verify on the pins after %d attempts "
            "(last pins 0x%02X)%s\n",
            value, (int)attempts, pins,
            starterWasSet ? " — STARTER WAS COMMANDED" : "");
        EventJournal::log(JSrc::I2C, JLvl::E, "relay_fault", "addr=0x%02X err=%u step=%s value=0x%02X pins=0x%02X%s",
                          (unsigned)port_->address(), (unsigned)port_->lastError(), failStep,
                          (unsigned)value, (unsigned)pins, starterWasSet ? " starter=1" : "");
        lastRecoverMs_ = millis();    // first re-init RELAY_RECOVER_MS after the raise
        recoverFailLogged_ = false;   // new fault episode
    }
    faulted_ = true;

    // Web test relays go off immediately on a fault: drop them from the shadow and,
    // unless the starter escalation below already forces 0x00, push the reduced byte
    // once (update() keeps retrying it while faulted).
    // The headlight washer goes off with them (it is never resumed by a recovery).
    const bool testsCleared = clearRelayTests("relay port write did not verify");
    const bool washerCleared = abortWasher("fault");
    if (testsCleared || washerCleared) {
        outputShadow_ = computeShadow();
        if (!starterWasSet) {
            port_->writeOutputs(outputShadow_);
        }
    }

    if (starterWasSet) {
        escalateStarter();
    }

    return false;
}

void RelayController::escalateStarter() {
    // Starter escalation: never leave a starter latched. Force the port off
    // immediately, latch ignition OFF, and refuse crank requests until a
    // write verifies cleanly again. update() repeats the all-off write.
    Debug::printlnFeature(DebugFeature::RELAY,
        "[RELAY] Starter escalation: forcing all relays OFF, latching ignition OFF");
    EventJournal::log(JSrc::RELAY, JLvl::E, "board_error", "board=%s addr=0x%02X why=starter_escalation",
                      port_ ? port_->name() : "none", (unsigned)boardAddr_);
    allOffEscalation_ = true;
    starterInhibit_ = true;
    clearRelayTests("starter escalation");
    abortWasher("fault");
    outputShadow_ = 0x00;
    forceAllOffWrite();
    currentIgnitionState_ = IgnitionState::OFF;
    isCranking_ = false;
    crankArmed_ = false;
    ignitionHighSince_ = 0;
}

void RelayController::attemptRecovery() {
    if (port_ == nullptr) {
        return;   // detection faults are never retried
    }
    // The LATCHED port only: no re-detection and no kind probe here (change
    // add-tca9554-relay-board-detection D5) — a swapped board is a reboot matter.
    // The starter bit is NEVER seeded into the latch by a recovery: if the shadow holds it,
    // the starter escalation applies first (all-off, ignition OFF, crank inhibit) and the
    // recovery seeds that all-off state.
    if (outputShadow_ & maskStarter_) {
        escalateStarter();
    }
    // Seed = the current shadow (amended design): a fault from a transient bus error that
    // did not reset the expander must not blip an energized ignition relay. The latch is
    // still written before the config register, so the XL9535 all-on glitch cannot occur.
    const uint8_t seed = outputShadow_;
    // Free / restart the I2C2 bus first when the lines or the last error show a bus problem
    // (main-owned I2cBusRecovery; a plain NACK of an unplugged board does not restart Wire1).
    I2cBusRecovery::recover("relay", port_->lastError());
    const char* step = nullptr;
    if (!port_->initPort(seed, &step)) {
        if (!recoverFailLogged_) {
            EventJournal::log(JSrc::I2C, JLvl::E, "relay_fault", "addr=0x%02X err=%u step=reinit_%s",
                              (unsigned)port_->address(), (unsigned)port_->lastError(), JTok(step).s);
            recoverFailLogged_ = true;
            Debug::printfFeature(DebugFeature::RELAY,
                "[RELAY] Recovery: %s @0x%02X re-init (seed 0x%02X) failed at step '%s' — "
                "retrying every %u ms (logged once per fault)\n",
                port_->name(), boardAddr_, seed, step ? step : "?", (unsigned)RELAY_RECOVER_MS);
        }
        return;
    }
    // The port is configured again: one verified write of the shadow clears the fault.
    initPending_ = false;
    if (writePort(outputShadow_, 1)) {
        if (boardError_ == RelayBoardError::INIT_FAILED) {
            boardError_ = RelayBoardError::NONE;
        }
        Debug::printfFeature(DebugFeature::RELAY,
            "[RELAY] Recovery: %s @0x%02X re-initialized, shadow 0x%02X verified on the pins\n",
            port_->name(), boardAddr_, outputShadow_);
    }
}

void RelayController::forceAllOffWrite() {
    // Best effort, single transaction — the retry loop lives in update().
    if (port_ != nullptr && !initPending_) {
        port_->writeOutputs(0x00);
    }
}

// ---------------------------------------------------------------------------
// Headlight washer (Relay_8, timed pulse) — change add-headlight-washer-relay
// ---------------------------------------------------------------------------

bool RelayController::abortWasher(const char* why) {
    if (!washerOn_) {
        return false;
    }
    const uint32_t left = washerRemainingMs(washerSince_, millis(), washerLimitMs_);
    washerOn_ = false;
    Debug::printfFeature(DebugFeature::RELAY, "[RELAY] Headlight washer aborted (%s, %lu ms left)\n",
                         why, (unsigned long)left);
    EventJournal::log(JSrc::RELAY, JLvl::I, "washer_abort", "why=%s left_ms=%lu",
                      JTok(why).s, (unsigned long)left);
    return true;
}

bool RelayController::requestWasher(const char*& reason, bool& restarted) {
    reason = nullptr;
    restarted = false;
    const WasherVerdict v = washerStartDecide(washerFitted_, isAvailable() && maskWasher_ != 0,
                                              (uint8_t)currentIgnitionState_, crankArmed_, isCranking_);
    switch (v) {
        case WasherVerdict::REFUSED_NOT_FITTED:   reason = "washer not fitted - enable it in Calibration"; break;
        case WasherVerdict::REFUSED_UNAVAILABLE:  reason = "relay board unavailable"; break;
        case WasherVerdict::REFUSED_IGNITION_OFF: reason = "ignition is OFF"; break;
        case WasherVerdict::REFUSED_STARTING:     reason = "engine start in progress"; break;
        case WasherVerdict::START:
        default:                                  break;
    }
    if (reason != nullptr) {
        Debug::printfFeature(DebugFeature::RELAY, "[RELAY] Headlight washer refused — %s\n", reason);
        return false;
    }

    // Defensive: the relay test can only be on with the ignition OFF.
    clearRelayTests("headlight washer takes over");
    restarted = washerOn_;
    washerOn_ = true;
    washerSince_ = millis();
    washerLimitMs_ = washerPulseMs_;   // latched: a change mid-pulse applies from the next wash
    Debug::printfFeature(DebugFeature::RELAY, "[RELAY] Headlight washer ON for %u ms%s\n",
                         (unsigned)washerLimitMs_, restarted ? " (restarted)" : "");
    updateRelays();
    if (!isAvailable()) {
        // The write did not verify: writePort() already marked the washer off.
        reason = "relay board unavailable";
        return false;
    }
    return true;
}

void RelayController::stopWasher(const char* why) {
    if (!abortWasher(why)) {
        return;
    }
    if (initialized_) {
        updateRelays();
    }
}

uint32_t RelayController::getWasherRemainingMs() const {
    if (!isWasherOn()) {
        return 0;
    }
    return washerRemainingMs(washerSince_, millis(), washerLimitMs_);
}

void RelayController::setWasherFitted(bool fitted) {
    if (washerFitted_ == fitted) {
        return;
    }
    washerFitted_ = fitted;
    Debug::printfFeature(DebugFeature::RELAY, "[RELAY] Headlight washer fitted: %s\n", fitted ? "ON" : "OFF");
    if (!fitted) {
        stopWasher("not_fitted");
    }
}
