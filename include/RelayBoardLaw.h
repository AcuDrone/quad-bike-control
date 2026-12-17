#ifndef RELAY_BOARD_LAW_H
#define RELAY_BOARD_LAW_H

// Relay board law: Relay_N -> port-bit tables, function-mask construction and the
// relay-board detection decision. Pure, header-only and Arduino-free so the native
// suite test/test_relay_board can exercise it on the host (`pio test -e native`).
//
// Three relay boards can sit on I2C2 / header X15 (one at a time):
//   - the custom PCA9557 relay board at 0x1F (Relay.PrjPcb) — IO routing NOT 1:1;
//   - the XL9535-K8V5 (PCA9535-compatible, P0 only) at 0x20..0x27 — identity routing;
//   - the owner's Relay_v2 board, a TI TCA9554 at 0x20..0x27 (as built 0x27) — its own
//     routing (RELAY_TABLE_TCA9554), PCA9557-style registers.
// The XL9535 and the TCA9554 share 0x20..0x27; the read-only kind probe (relayKindProbe*,
// change add-tca9554-relay-board-detection) tells them apart before any register write.
// The per-vehicle function assignment lives in Constants.h as RELAY-NUMBER sets
// (bit0 = Relay_1 … bit7 = Relay_8, the same encoding as the `relay_test` telemetry);
// RelayController::begin() maps them through the detected board's table.

#include <stdint.h>
#include <string.h>

/** @brief Relay-number set bit for Relay_n (n = 1..8): bit0 = Relay_1 … bit7 = Relay_8 */
#define RELAY_N(n) ((uint8_t)(1u << ((n) - 1)))

// Probed addresses. Only these nine are ever used for the board decision; the on-board
// PCA9557s at 0x1A (opto inputs) and 0x1C (mux, never addressed) are never a relay board.
constexpr uint8_t RELAY_LAW_PCA9557_ADDR     = 0x1F;
constexpr uint8_t RELAY_LAW_XL9535_ADDR_MIN  = 0x20;
constexpr uint8_t RELAY_LAW_XL9535_ADDR_MAX  = 0x27;
// Relay_v2 TCA9554: the same A2A1A0 block as the XL9535 (told apart by the kind probe).
constexpr uint8_t RELAY_LAW_TCA9554_ADDR_MIN = 0x20;
constexpr uint8_t RELAY_LAW_TCA9554_ADDR_MAX = 0x27;
static_assert(RELAY_LAW_TCA9554_ADDR_MIN == RELAY_LAW_XL9535_ADDR_MIN &&
              RELAY_LAW_TCA9554_ADDR_MAX == RELAY_LAW_XL9535_ADDR_MAX,
              "the TCA9554 and the XL9535 share 0x20..0x27 (one ACK bit per address)");
// Diagnostic scan range on a detection failure (the PCA9557 block + the XL9535 block).
constexpr uint8_t RELAY_LAW_SCAN_ADDR_MIN    = 0x18;
constexpr uint8_t RELAY_LAW_SCAN_ADDR_MAX    = 0x27;

// ---------------------------------------------------------------------------
// Relay_N -> port bit tables (index = relay number - 1)
// ---------------------------------------------------------------------------

// ⚠ PCA9557 relay board (Relay.PrjPcb netlist). NOT 1:1 — do NOT "correct" it to
//   Relay_N = bit N-1: that would command the starter when the light is requested.
//   Relay_1=IO4 Relay_2=IO5 Relay_3=IO6 Relay_4=IO7 Relay_5=IO3 Relay_6=IO2 Relay_7=IO0 Relay_8=IO1
constexpr uint8_t RELAY_TABLE_PCA9557[8] = {
    (uint8_t)(1u << 4), (uint8_t)(1u << 5), (uint8_t)(1u << 6), (uint8_t)(1u << 7),
    (uint8_t)(1u << 3), (uint8_t)(1u << 2), (uint8_t)(1u << 0), (uint8_t)(1u << 1)
};

// XL9535-K8V5: Relay_N = P0.(N-1), active-high (bit 1 = energized).
// Bench-confirmed 2026-11-07 on an XL9535-K8V5 @0x20 (firmware 1.5.24, tasks.md 1.4).
// Should another board revision prove permuted or active-low, only this table (and, for
// active-low, the driver) changes.
constexpr uint8_t RELAY_TABLE_XL9535[8] = {
    (uint8_t)(1u << 0), (uint8_t)(1u << 1), (uint8_t)(1u << 2), (uint8_t)(1u << 3),
    (uint8_t)(1u << 4), (uint8_t)(1u << 5), (uint8_t)(1u << 6), (uint8_t)(1u << 7)
};

// ⚠ Relay_v2 (TI TCA9554) relay board, active-high (bit 1 = energized), bench-verified
//   2026-12-17 (relay walk Relay_1..8, two passes):
//   Relay_1=IO4 Relay_2=IO5 Relay_3=IO6 Relay_4=IO7 Relay_5=IO0 Relay_6=IO1 Relay_7=IO2 Relay_8=IO3
//   Relays 1..4 match the PCA9557 table, but relays 5..8 DIFFER (IO0..IO3 in order) — do NOT
//   reuse RELAY_TABLE_PCA9557 for this board.
constexpr uint8_t RELAY_TABLE_TCA9554[8] = {
    (uint8_t)(1u << 4), (uint8_t)(1u << 5), (uint8_t)(1u << 6), (uint8_t)(1u << 7),
    (uint8_t)(1u << 0), (uint8_t)(1u << 1), (uint8_t)(1u << 2), (uint8_t)(1u << 3)
};

/** @brief Port bit of relay `relayNumber` (1..8) in `table`; 0 for any other number */
constexpr uint8_t relayTableMask(const uint8_t (&table)[8], uint8_t relayNumber) {
    return (relayNumber >= 1 && relayNumber <= 8) ? table[relayNumber - 1] : (uint8_t)0;
}

/** @brief Whole-port mask of a relay-number set (bit0 = Relay_1 …) mapped through `table` */
constexpr uint8_t relayPortMask(const uint8_t (&table)[8], uint8_t relaySet) {
    uint8_t mask = 0;
    for (uint8_t i = 0; i < 8; i++) {
        if (relaySet & (uint8_t)(1u << i)) {
            mask = (uint8_t)(mask | table[i]);
        }
    }
    return mask;
}

/** @brief Inverse of relayPortMask(): port bits -> relay-number set */
constexpr uint8_t relaySetFromPort(const uint8_t (&table)[8], uint8_t portBits) {
    uint8_t set = 0;
    for (uint8_t i = 0; i < 8; i++) {
        if (portBits & table[i]) {
            set = (uint8_t)(set | (uint8_t)(1u << i));
        }
    }
    return set;
}

/** @brief True if `table` maps the eight relays onto eight distinct single port bits */
constexpr bool relayTableIsPermutation(const uint8_t (&table)[8]) {
    uint8_t seen = 0;
    for (uint8_t i = 0; i < 8; i++) {
        const uint8_t b = table[i];
        if (b == 0 || (b & (uint8_t)(b - 1)) != 0) return false;   // exactly one bit
        if (seen & b) return false;                                 // distinct
        seen = (uint8_t)(seen | b);
    }
    return seen == 0xFF;
}

/**
 * @brief Function sets (or masks) are valid: ignition, starter, front light and the
 * headlight washer non-empty, every set pairwise disjoint, and together with the reserved
 * set covering all eight bits. `wheelLock` is 0 where the lock is not fitted
 * (RELAY_WHEEL_LOCK_FITTED = 0).
 * The washer is mandatory (Relay_8 on both vehicles, change add-headlight-washer-relay).
 */
constexpr bool relaySetsValid(uint8_t ignition, uint8_t starter, uint8_t frontLight,
                              uint8_t wheelLock, uint8_t washer, uint8_t reserved) {
    return ignition != 0 && starter != 0 && frontLight != 0 && washer != 0 &&
           (ignition & starter) == 0 && (ignition & frontLight) == 0 &&
           (ignition & wheelLock) == 0 && (ignition & washer) == 0 &&
           (ignition & reserved) == 0 &&
           (starter & frontLight) == 0 && (starter & wheelLock) == 0 &&
           (starter & washer) == 0 && (starter & reserved) == 0 &&
           (frontLight & wheelLock) == 0 && (frontLight & washer) == 0 &&
           (frontLight & reserved) == 0 &&
           (wheelLock & washer) == 0 && (wheelLock & reserved) == 0 &&
           (washer & reserved) == 0 &&
           (uint8_t)(ignition | starter | frontLight | wheelLock | washer | reserved) == 0xFF;
}

/** @brief Function port masks of one board (wheelLock = 0 where not fitted) */
struct RelayPortMasks {
    uint8_t ignition;
    uint8_t starter;
    uint8_t frontLight;
    uint8_t wheelLock;
    uint8_t washer;      // headlight washer pump (Relay_8)
    uint8_t reserved;
};

/** @brief Map the relay-number sets through `table` */
constexpr RelayPortMasks relayBuildMasks(const uint8_t (&table)[8], uint8_t ignitionSet,
                                         uint8_t starterSet, uint8_t frontLightSet,
                                         uint8_t wheelLockSet, uint8_t washerSet,
                                         uint8_t reservedSet) {
    return RelayPortMasks{
        relayPortMask(table, ignitionSet),
        relayPortMask(table, starterSet),
        relayPortMask(table, frontLightSet),
        relayPortMask(table, wheelLockSet),
        relayPortMask(table, washerSet),
        relayPortMask(table, reservedSet)
    };
}

/** @brief Port masks disjoint and OR to 0xFF (same rule as relaySetsValid) */
constexpr bool relayMasksValid(const RelayPortMasks& m) {
    return relaySetsValid(m.ignition, m.starter, m.frontLight, m.wheelLock, m.washer, m.reserved);
}

static_assert(relayTableIsPermutation(RELAY_TABLE_PCA9557), "PCA9557 relay table is not a permutation");
static_assert(relayTableIsPermutation(RELAY_TABLE_XL9535), "XL9535 relay table is not a permutation");
static_assert(relayTableIsPermutation(RELAY_TABLE_TCA9554), "TCA9554 relay table is not a permutation");

// ---------------------------------------------------------------------------
// Board selection and detection
// ---------------------------------------------------------------------------

/** @brief Persisted setting (NVS `relay`/`board`, uint8). Out-of-range raw values read as AUTO.
 *  Values are append-only (never renumbered): older firmware reads a newer value as AUTO. */
enum class RelayBoardSetting : uint8_t { AUTO = 0, PCA9557 = 1, XL9535 = 2, TCA9554 = 3 };

/** @brief Board in use (latched at boot). Append-only: the value is MAVLink-visible
 *  (hardware version bits 16-23, VehicleCommandLaw.h). */
enum class RelayBoardKind : uint8_t { NONE = 0, PCA9557 = 1, XL9535 = 2, TCA9554 = 3 };

/** @brief Why no relay board is in use (telemetry `relay_board_error`). Append-only. */
enum class RelayBoardError : uint8_t {
    NONE = 0,
    BOTH_FOUND,        // auto: 0x1F and an address in 0x20..0x27 both answer
    NONE_FOUND,        // none of 0x1F, 0x20..0x27 answers
    MULTIPLE_XL9535,   // auto / xl9535 / tca9554: two or more devices answer in 0x20..0x27
                       // (token kept as "multiple_xl9535" for compatibility)
    CFG_MISMATCH,      // manual selection contradicts the bus (or a positive kind-probe verdict)
    INIT_FAILED,       // detected, but the all-off initialization did not verify
    KIND_UNKNOWN       // auto: one device in 0x20..0x27, kind probe inconclusive (= 6)
};

/**
 * @brief Verdict of the read-only kind probe at the single ACKing 0x20..0x27 address
 * (design D3): XL9535 vs TCA9554. NOT_RUN = the probe was not needed / not run; where the
 * decision needs it, it counts as INCONCLUSIVE.
 */
enum class RelayKindProbe : uint8_t { NOT_RUN = 0, XL9535 = 1, TCA9554 = 2, INCONCLUSIVE = 3 };

// Kind-probe command bytes: a pointer-only write (address, ONE command byte, STOP — never a
// data byte) of the control register both chips have, then of the discriminator register
// (XL9535 P0 configuration 0x06; the TCA9554 has registers 0x00..0x03 only and NACKs it).
constexpr uint8_t RELAY_KIND_PROBE_REG_COMMON = 0x03;
constexpr uint8_t RELAY_KIND_PROBE_REG_DISCRIM = 0x06;
constexpr uint8_t RELAY_KIND_PROBE_RUNS = 2;   // both runs must agree (owner decision 2026-12-18)

// Probe result bitmask: bit i (0..7) = 0x20 + i ACKed; bit 8 = 0x1F ACKed.
constexpr uint16_t RELAY_ACK_PCA9557 = (uint16_t)(1u << 8);
constexpr uint16_t relayAckXl9535(uint8_t address) {
    return (address >= RELAY_LAW_XL9535_ADDR_MIN && address <= RELAY_LAW_XL9535_ADDR_MAX)
               ? (uint16_t)(1u << (address - RELAY_LAW_XL9535_ADDR_MIN)) : (uint16_t)0;
}

/** @brief Number of ACKing addresses in 0x20..0x27 (bits 0..7 of the ACK mask) */
constexpr uint8_t relayAckCount2x(uint16_t ackMask) {
    uint8_t n = 0;
    for (uint8_t i = 0; i < 8; i++) {
        if (ackMask & (uint16_t)(1u << i)) n++;
    }
    return n;
}

/** @brief Lowest ACKing address in 0x20..0x27; 0 when none */
constexpr uint8_t relayAckFirst2x(uint16_t ackMask) {
    for (uint8_t i = 0; i < 8; i++) {
        if (ackMask & (uint16_t)(1u << i)) return (uint8_t)(RELAY_LAW_XL9535_ADDR_MIN + i);
    }
    return 0;
}

/**
 * @brief Decision: kind NONE iff error != NONE; address 0 when NONE.
 * `manualFallback` is true when a manual xl9535 / tca9554 setting was used although the kind
 * probe could not confirm it (inconclusive): the caller logs and journals a warning.
 */
struct RelayBoardDecision {
    RelayBoardKind kind;
    uint8_t address;
    RelayBoardError error;
    bool manualFallback;
};

/** @brief Raw NVS byte -> setting; `valid` false (and AUTO returned) for an out-of-range value */
constexpr RelayBoardSetting relayBoardSettingFromRaw(uint8_t raw, bool& valid) {
    valid = raw <= (uint8_t)RelayBoardSetting::TCA9554;
    return valid ? (RelayBoardSetting)raw : RelayBoardSetting::AUTO;
}

/** @brief An out-of-range enum value passed in behaves exactly like AUTO */
constexpr RelayBoardSetting relayBoardSettingNormalize(RelayBoardSetting s) {
    return (uint8_t)s <= (uint8_t)RelayBoardSetting::TCA9554 ? s : RelayBoardSetting::AUTO;
}

/**
 * @brief True when the decision needs the kind probe (design D3): the setting is auto,
 * xl9535 or tca9554, exactly one of 0x20..0x27 ACKs, and not (auto with 0x1F also ACKing —
 * that is both_found without probing).
 */
constexpr bool relayKindProbeNeeded(uint16_t ackMask, RelayBoardSetting setting) {
    const RelayBoardSetting s = relayBoardSettingNormalize(setting);
    if (s == RelayBoardSetting::PCA9557) return false;
    if (relayAckCount2x(ackMask) != 1) return false;
    if (s == RelayBoardSetting::AUTO && (ackMask & RELAY_ACK_PCA9557) != 0) return false;
    return true;
}

/**
 * @brief Classify ONE run of the probe sequence: a1 = address-only probe ACK, p3 = pointer
 * 0x03 ACK, p6 = pointer 0x06 ACK, a2 = address-only probe ACK again.
 * all four -> XL9535; a1, p3, a2 with p6 NACKed -> TCA9554; anything else -> INCONCLUSIVE
 * (on this core a pointer NACK and an address NACK return the same Wire error 4, so only the
 * bare-address ACKs around it prove the device was there and only the pointer was refused).
 */
constexpr RelayKindProbe relayKindProbeClassify(bool a1, bool p3, bool p6, bool a2) {
    if (!a1 || !p3 || !a2) return RelayKindProbe::INCONCLUSIVE;
    return p6 ? RelayKindProbe::XL9535 : RelayKindProbe::TCA9554;
}

/** @brief Combine two runs: the common verdict when they agree, INCONCLUSIVE otherwise */
constexpr RelayKindProbe relayKindProbeCombine(RelayKindProbe r1, RelayKindProbe r2) {
    return r1 == r2 ? r1 : RelayKindProbe::INCONCLUSIVE;
}

/**
 * @brief Outcome of the full probe: the combined verdict plus each run's step ACKs for the
 * log (bit0 = a1, bit1 = p3 (pointer 0x03), bit2 = p6 (pointer 0x06), bit3 = a2).
 */
struct RelayKindProbeResult {
    RelayKindProbe verdict;
    uint8_t steps[RELAY_KIND_PROBE_RUNS];
};

/**
 * @brief Run the D3 sequence RELAY_KIND_PROBE_RUNS times and combine the runs.
 * The bus access is injected so the exact sequence is host-testable:
 *   addressAck()       — address-only transaction (zero-length write); true on ACK
 *   pointerAck(reg)    — address + ONE command byte + STOP (no data byte); true on ACK
 * Every step of every run is executed (bounded: 4 × RELAY_KIND_PROBE_RUNS transactions).
 */
template <typename AddressAck, typename PointerAck>
RelayKindProbeResult relayKindProbeRun(AddressAck addressAck, PointerAck pointerAck) {
    RelayKindProbeResult r{RelayKindProbe::INCONCLUSIVE, {}};
    RelayKindProbe combined = RelayKindProbe::NOT_RUN;
    for (uint8_t run = 0; run < RELAY_KIND_PROBE_RUNS; run++) {
        const bool a1 = addressAck();
        const bool p3 = pointerAck(RELAY_KIND_PROBE_REG_COMMON);
        const bool p6 = pointerAck(RELAY_KIND_PROBE_REG_DISCRIM);
        const bool a2 = addressAck();
        r.steps[run] = (uint8_t)((a1 ? 1u : 0u) | (p3 ? 2u : 0u) | (p6 ? 4u : 0u) | (a2 ? 8u : 0u));
        const RelayKindProbe v = relayKindProbeClassify(a1, p3, p6, a2);
        combined = (run == 0) ? v : relayKindProbeCombine(combined, v);
    }
    r.verdict = combined;
    return r;
}

/**
 * @brief The detection decision (design D4). "one" / "≥2" count the ACKs in 0x20..0x27.
 *
 * auto    : 0x1F only -> PCA9557; 0x1F plus any 0x20..0x27 -> both_found (checked before
 *           multiple_xl9535, probe not needed); ≥2 -> multiple_xl9535; one -> the probe
 *           verdict (XL9535 / TCA9554 at that address), inconclusive -> kind_unknown.
 * pca9557 : 0x1F -> PCA9557 (others ignored); no 0x1F -> cfg_mismatch.
 * xl9535 / tca9554 :
 *           none of 0x20..0x27 (0x1F present) -> cfg_mismatch; ≥2 -> multiple_xl9535;
 *           one -> the selected kind, unless the probe positively reports the OTHER kind
 *           (cfg_mismatch); an inconclusive probe uses the selected kind (manualFallback).
 *           0x1F is ignored.
 * Any setting with nothing answering -> none_found. NOT_RUN counts as inconclusive.
 * Never a guess under auto.
 */
constexpr RelayBoardDecision relayBoardDecide(uint16_t ackMask, RelayBoardSetting setting,
                                              RelayKindProbe probe) {
    const bool pca = (ackMask & RELAY_ACK_PCA9557) != 0;
    const uint8_t count = relayAckCount2x(ackMask);
    const uint8_t addr = relayAckFirst2x(ackMask);
    const RelayKindProbe verdict = (probe == RelayKindProbe::XL9535 || probe == RelayKindProbe::TCA9554)
                                       ? probe : RelayKindProbe::INCONCLUSIVE;
    const RelayBoardDecision none = {RelayBoardKind::NONE, 0, RelayBoardError::NONE_FOUND, false};
    if (!pca && count == 0) return none;

    switch (relayBoardSettingNormalize(setting)) {
        case RelayBoardSetting::PCA9557:
            if (pca) return {RelayBoardKind::PCA9557, RELAY_LAW_PCA9557_ADDR, RelayBoardError::NONE, false};
            return {RelayBoardKind::NONE, 0, RelayBoardError::CFG_MISMATCH, false};
        case RelayBoardSetting::XL9535:
        case RelayBoardSetting::TCA9554: {
            const bool wantXl = relayBoardSettingNormalize(setting) == RelayBoardSetting::XL9535;
            if (count == 0) return {RelayBoardKind::NONE, 0, RelayBoardError::CFG_MISMATCH, false};
            if (count > 1)  return {RelayBoardKind::NONE, 0, RelayBoardError::MULTIPLE_XL9535, false};
            const RelayKindProbe other = wantXl ? RelayKindProbe::TCA9554 : RelayKindProbe::XL9535;
            if (verdict == other) return {RelayBoardKind::NONE, 0, RelayBoardError::CFG_MISMATCH, false};
            return {wantXl ? RelayBoardKind::XL9535 : RelayBoardKind::TCA9554, addr, RelayBoardError::NONE,
                    verdict == RelayKindProbe::INCONCLUSIVE};
        }
        case RelayBoardSetting::AUTO:
        default:
            if (pca && count > 0) return {RelayBoardKind::NONE, 0, RelayBoardError::BOTH_FOUND, false};
            if (pca) return {RelayBoardKind::PCA9557, RELAY_LAW_PCA9557_ADDR, RelayBoardError::NONE, false};
            if (count > 1) return {RelayBoardKind::NONE, 0, RelayBoardError::MULTIPLE_XL9535, false};
            if (verdict == RelayKindProbe::XL9535)  return {RelayBoardKind::XL9535, addr, RelayBoardError::NONE, false};
            if (verdict == RelayKindProbe::TCA9554) return {RelayBoardKind::TCA9554, addr, RelayBoardError::NONE, false};
            return {RelayBoardKind::NONE, 0, RelayBoardError::KIND_UNKNOWN, false};
    }
}

// ---------------------------------------------------------------------------
// Tokens (telemetry / web command) and log names. All static strings.
// ---------------------------------------------------------------------------

inline const char* relayBoardSettingToken(RelayBoardSetting s) {
    switch (s) {
        case RelayBoardSetting::PCA9557: return "pca9557";
        case RelayBoardSetting::XL9535:  return "xl9535";
        case RelayBoardSetting::TCA9554: return "tca9554";
        case RelayBoardSetting::AUTO:
        default:                         return "auto";
    }
}

inline const char* relayBoardKindToken(RelayBoardKind k) {
    switch (k) {
        case RelayBoardKind::PCA9557: return "pca9557";
        case RelayBoardKind::XL9535:  return "xl9535";
        case RelayBoardKind::TCA9554: return "tca9554";
        case RelayBoardKind::NONE:
        default:                      return "none";
    }
}

/** @brief Log name of a board ("PCA9557" / "XL9535" / "TCA9554" / "none") */
inline const char* relayBoardKindName(RelayBoardKind k) {
    switch (k) {
        case RelayBoardKind::PCA9557: return "PCA9557";
        case RelayBoardKind::XL9535:  return "XL9535";
        case RelayBoardKind::TCA9554: return "TCA9554";
        case RelayBoardKind::NONE:
        default:                      return "none";
    }
}

/** @brief Telemetry token of an error; nullptr for NONE (JSON null) */
inline const char* relayBoardErrorToken(RelayBoardError e) {
    switch (e) {
        case RelayBoardError::BOTH_FOUND:      return "both_found";
        case RelayBoardError::NONE_FOUND:      return "none_found";
        case RelayBoardError::MULTIPLE_XL9535: return "multiple_xl9535";
        case RelayBoardError::CFG_MISMATCH:    return "cfg_mismatch";
        case RelayBoardError::INIT_FAILED:     return "init_failed";
        case RelayBoardError::KIND_UNKNOWN:    return "kind_unknown";
        case RelayBoardError::NONE:
        default:                               return nullptr;
    }
}

/** @brief Log / journal token of a kind-probe verdict (no spaces) */
inline const char* relayKindProbeToken(RelayKindProbe p) {
    switch (p) {
        case RelayKindProbe::XL9535:       return "xl9535";
        case RelayKindProbe::TCA9554:      return "tca9554";
        case RelayKindProbe::INCONCLUSIVE: return "inconclusive";
        case RelayKindProbe::NOT_RUN:
        default:                           return "not_run";
    }
}

/** @brief Parse a web token ("auto" / "pca9557" / "xl9535" / "tca9554"); false for anything else */
inline bool relayBoardSettingParse(const char* token, RelayBoardSetting& out) {
    if (token == nullptr) return false;
    if (strcmp(token, "auto") == 0)    { out = RelayBoardSetting::AUTO;    return true; }
    if (strcmp(token, "pca9557") == 0) { out = RelayBoardSetting::PCA9557; return true; }
    if (strcmp(token, "xl9535") == 0)  { out = RelayBoardSetting::XL9535;  return true; }
    if (strcmp(token, "tca9554") == 0) { out = RelayBoardSetting::TCA9554; return true; }
    return false;
}

#endif // RELAY_BOARD_LAW_H
