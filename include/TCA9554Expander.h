#ifndef TCA9554_EXPANDER_H
#define TCA9554_EXPANDER_H

#include "PCA9557Expander.h"

/**
 * @brief TI TCA9554 relay-port driver for the owner's Relay_v2 relay board (header-only).
 *
 * The TCA9554 has the PCA9557 register layout — 0x00 input, 0x01 output, 0x02 polarity
 * inversion, 0x03 configuration (1 = input) — so this is a thin subclass that reuses every
 * register primitive and IRelayPort::initPort() unchanged; it overrides only the log name
 * and the failure-scan address range. It NACKs every command byte from 0x04 up (bench
 * 2026-12-17), which is what the kind probe (RelayBoardLaw.h relayKindProbeRun()) uses to
 * tell it from an XL9535 in the shared 0x20..0x27 block.
 *
 * 7-bit address 0x20..0x27 (A2A1A0 straps; Relay_v2 as built: 111 = 0x27). One instance
 * per address is a member of RelayController (no heap).
 *
 * Chip facts that matter here:
 *   - Power-on: output latch 0xFF, polarity 0x00, configuration 0xFF (all inputs; the
 *     10K gate pull-downs hold every relay off). ⚠ Because the latch is 0xFF, the
 *     IRelayPort output-before-config order is MANDATORY: a config-first write would
 *     energize all eight relays, the starter included.
 *   - All eight outputs are push-pull (the PCA9557's IO0 is open-drain); nothing relies on
 *     either, and Relay_7 stays reserved anyway.
 *   - Polarity powers up 0x00 (PCA9557: 0xF0); initPort() writes 0x00 explicitly anyway.
 *   - No RESET pin; the INT output is not used.
 *
 * Relay routing (active-high, NOT the PCA9557 table for relays 5..8) is
 * RELAY_TABLE_TCA9554 in RelayBoardLaw.h.
 */
class TCA9554Expander : public PCA9557Expander {
public:
    static constexpr uint8_t ADDR_MIN = 0x20;   // A2A1A0 = 000
    static constexpr uint8_t ADDR_MAX = 0x27;   // A2A1A0 = 111 (Relay_v2 as built)

    /**
     * @param bus     I2C bus the board lives on (must be `begin()`-ed by the owner)
     * @param address 7-bit device address (0x20..0x27)
     */
    TCA9554Expander(TwoWire& bus, uint8_t address) : PCA9557Expander(bus, address) {}

    const char* name() const override { return "TCA9554"; }
    uint8_t probeRangeMin() const override { return ADDR_MIN; }
    uint8_t probeRangeMax() const override { return ADDR_MAX; }
};

#endif // TCA9554_EXPANDER_H
