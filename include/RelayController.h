#ifndef RELAY_CONTROLLER_H
#define RELAY_CONTROLLER_H

#include <Arduino.h>
#include <Wire.h>
#include "Constants.h"
#include "IRelayPort.h"
#include "PCA9557Expander.h"
#include "XL9535Expander.h"
#include "TCA9554Expander.h"
#include "RelayBoardLaw.h"
#include "CrankLaw.h"
#include "WasherLaw.h"

/**
 * @brief Relay controller for ignition, starter, lighting, (where fitted) the
 * front-wheel lock and the headlight-washer pulse.
 *
 * Manages relay outputs for vehicle ignition states (OFF/ACC/IGNITION/CRANKING),
 * the front light and, when RELAY_WHEEL_LOCK_FITTED is 1, the front-wheel lock (driven by the
 * web `set_wheel_lock` command and the GCS lock command only — no RC channel since 1.5.34). The
 * relays live on an external relay board on I2C, not on ESP32 GPIO. The bus is chosen
 * by the owner at construction: the board sits on its intended home X15 → I2C2
 * (`Wire1`), bench-verified. X14 → I2C1 (`Wire`) works too and is the contingency if
 * that header is ever damaged.
 *
 * THREE RELAY BOARDS, one image. Exactly one of them is used, selected ONCE in begin()
 * (before any relay write) and latched until reboot:
 *   - the custom PCA9557 relay board @0x1F (PCA9557_ADDR_RELAYS; Relay.PrjPcb routing,
 *     NOT 1:1: Relay_1=IO4 … Relay_8=IO1);
 *   - the XL9535-K8V5 relay board @0x20..0x27 (XL9535 = PCA9535-compatible, port P0
 *     only, identity routing Relay_N = P0.(N-1), bench-confirmed 2026-11-07);
 *   - the Relay_v2 board, a TI TCA9554 @0x20..0x27 (as built 0x27; PCA9557 registers,
 *     own routing Relay_1=IO4 … Relay_4=IO7, Relay_5=IO0 … Relay_8=IO3, bench 2026-12-17).
 * The persisted setting (NVS RELAY_BOARD_NVS_NS / RELAY_BOARD_NVS_KEY: auto | pca9557 |
 * xl9535 | tca9554, default auto) and nine zero-length probes (0x1F, 0x20..0x27) — plus,
 * when exactly one address in 0x20..0x27 answers and the setting needs it
 * (relayKindProbeNeeded()), the read-only kind probe at that address, run twice (address,
 * pointer 0x03, pointer 0x06, address; no data byte) — go through the pure
 * relayBoardDecide() (RelayBoardLaw.h). Any ambiguity — both boards, none, two devices
 * in 0x20..0x27, a manual setting contradicting the bus or a positive probe verdict, an
 * inconclusive probe under auto (kind_unknown) — is a relay fault: nothing is written to
 * any device, every setter is a logging no-op, the reason (and the probe verdict) is
 * published / logged (telemetry `relay_board_error`) and the 0x18..0x27 scan is logged.
 * Never a guess; a detection fault is not retried before reboot. A manual xl9535 /
 * tca9554 setting with an inconclusive probe is used as set, with a log + journal warning
 * (RELAY W board_probe). A changed setting applies after reboot.
 * The probe and the decision run ONLY in begin(): the fault recovery re-initializes the
 * LATCHED port and never re-probes or changes the kind.
 * The chip is driven only through IRelayPort; every driver instance is a member (no heap).
 *
 * Functions are RELAY-NUMBER sets in Constants.h (RELAY_SET_*, bit0 = Relay_1); begin()
 * maps them through the detected board's table into whole-port masks. Per vehicle:
 *   quad bike (master, RELAY_WHEEL_LOCK_FITTED = 1):
 *     ignition/ECU line = Relay_1 + Relay_2 (RELAY_SET_IGNITION, two paralleled relays),
 *     starter           = Relay_3 (RELAY_SET_STARTER),
 *     front light       = Relay_4 (RELAY_SET_FRONT_LIGHT),
 *     front-wheel lock  = Relay_5 + Relay_6 (RELAY_SET_WHEEL_LOCK, two paralleled relays),
 *     headlight washer  = Relay_8 (RELAY_SET_WASHER, timed pulse),
 *     Relay_7           = spare (always off)        — RELAY_SET_RESERVED.
 *   aztec buggy (aztec, RELAY_WHEEL_LOCK_FITTED = 1):
 *     ignition/ECU line = Relay_1 (RELAY_SET_IGNITION, single relay),
 *     starter           = Relay_2 (RELAY_SET_STARTER),
 *     front light       = Relay_3 (RELAY_SET_FRONT_LIGHT),
 *     lock              = Relay_4 + Relay_5 + Relay_6 switched together (RELAY_SET_WHEEL_LOCK;
 *                         ⚠ PCA9557 IO7|IO3|IO2 = 0x8C, X7/X8/X9; XL9535 P0.3..P0.5 = 0x38),
 *     headlight washer  = Relay_8 (RELAY_SET_WASHER, timed pulse),
 *     Relay_7           = spare (always off)        — RELAY_SET_RESERVED.
 *
 * Headlight washer (both vehicles, change add-headlight-washer-relay): requestWasher()
 * energizes Relay_8 for the pulse length latched at the start (setWasherPulseMs(), RAM;
 * VehicleController persists it) and update() releases it by itself (washerExpired(),
 * wrap-safe). Only while the washer is fitted (setWasherFitted(), RAM; persisted by
 * VehicleController, default off), the board is available, the ignition is ACC or
 * IGNITION and no crank is armed / running. A new request while running restarts the
 * pulse. A running pulse ends in the same write as ignition OFF, a crank (arming or
 * CRANKING), allOff(), an unverified write / the starter escalation, the fitted switch
 * turned off, or a GCS stop (journal RELAY washer_abort). Recovery never re-asserts it.
 *
 * Web relay test: any single relay (1..8) can be toggled for a wiring check, but only
 * while the ignition is OFF and no function relay is energized (the wheel lock, where
 * fitted, must be released). Test bits go through the same shadow byte and verified
 * writePort() as the functions, auto-release after RELAY_TEST_TIMEOUT_MS (the starter
 * relay: RELAY_TEST_STARTER_MAX_MS), and are all cleared immediately by any real
 * ignition/crank/light-on/wheel-lock command, allOff(), a relay-write fault and the
 * starter escalation.
 *
 * Lock ("wheel lock" in the API): fitted on both vehicles (RELAY_WHEEL_LOCK_FITTED = 1) —
 * aztec Relay_4 + Relay_5 + Relay_6, quad bike Relay_5 + Relay_6. allOff() deliberately
 * leaves it in its last state on both. With RELAY_WHEEL_LOCK_FITTED = 0 setWheelLock() is
 * kept so the web / GCS plumbing compiles, but it rejects a LOCK request (logged once),
 * and getWheelLock() always reports released.
 *
 * The whole 8-bit port is written from a single shadow byte and verified by reading
 * the PINS back (IRelayPort::readPins(), the input register), because over I2C a write
 * can fail silently (a GPIO write cannot) and a reset expander (XL9535 VIN brown-out:
 * configuration back to all-inputs, relays dropped) keeps a latch that would still read
 * back fine. The starter is escalated separately: a latched starter destroys the starter
 * motor and can move the vehicle, so an unverified starter engagement aborts the crank
 * and a verification failure while the starter bit is set forces repeated all-off
 * writes and latches ignition OFF.
 *
 * Recovery: while faulted, update() makes one single-attempt write per call and, every
 * RELAY_RECOVER_MS, replaces it by IRelayPort::initPort(shadow) (output = shadow →
 * polarity 0 → config 0 → pin verify) plus one verified shadow write. Seeding the latch
 * with the shadow (not 0x00) keeps a transient bus error from blipping an energized
 * ignition relay; writing the latch before the config register still rules out the
 * all-relays-on glitch. The starter bit is never seeded: if the shadow holds it, the
 * starter escalation runs first and recovery seeds all-off. At boot begin() always uses
 * initAllOff() (seed 0x00). A detected board whose boot init fails enters the same timed
 * recovery (`relay_board_error` = init_failed until it verifies).
 *
 * Note: a physically welded relay contact is invisible to the read-back, which
 * reflects the expander pin and not the contact. That risk stays with hardware.
 */
class RelayController {
public:
    /**
     * @brief Ignition state enum
     */
    enum class IgnitionState {
        OFF,        // All power off (ignition mask LOW, starter mask LOW)
        ACC,        // Ignition/ECU line powered (ignition mask HIGH, starter mask LOW)
        IGNITION,   // Ignition/ECU line powered, starter off (ignition mask HIGH, starter mask LOW)
        CRANKING    // Starter engaged (ignition mask HIGH, starter mask HIGH); auto-stops on RPM or the starter time limit latched on entry (setCrankMaxMs(), default CRANKING_TIMEOUT)
    };

    /**
     * @param bus I2C bus carrying the relay board (bound at construction; the bus
     *            itself is opened by `main.cpp` before `begin()` is called)
     */
    explicit RelayController(TwoWire& bus = Wire1);

    /**
     * @brief Select the relay board, build the masks and drive every relay OFF.
     *
     * Reads the setting (NVS `relay`/`board`), probes 0x1F and 0x20..0x27, runs the
     * read-only XL9535/TCA9554 kind probe when relayKindProbeNeeded(), and decides
     * through relayBoardDecide(); the result is latched until reboot. On a detection
     * fault nothing is written, the reason and the 0x18..0x27 scan are logged and the
     * fault is not retried. On success the function masks are built from the board's
     * table (checked at runtime) and initAllOff() runs (output 0x00 → polarity 0x00 →
     * config 0x00 → pins read 0x00). If that init fails, the board stays latched and
     * the update() recovery timer retries it.
     *
     * @return true only if a board was detected and its all-off state verifies; false
     *         leaves the driver degraded (every setter a logging no-op)
     */
    bool begin();

    /**
     * @brief Set ignition state
     * @param state Desired ignition state (OFF/ACC/IGNITION)
     *
     * Moving to OFF or ACC cancels any pending or active crank. Only OFF resets the
     * ignition-line pre-crank dwell timer (ACC<->IGNITION jitter keeps it powered).
     */
    void setIgnitionState(IgnitionState state);

    /**
     * @brief Request engine start with the pre-crank dwell (RC/MAVLink path).
     *
     * Call once on a FRESH operator selection of IGNITION. Brings up the ignition/ECU
     * line (ACC) if it was off, then arms a dwell-gated crank: update() engages the
     * starter only once the ignition line has been powered for the configured pre-crank dwell
     * (setPrecrankDwellMs(), default ACC_PRECRANK_DWELL_MS; immediately if it already has), and suppresses the crank if the engine is already running.
     * While waiting, the reported state is ACC. Does not re-crank while held.
     * Refused while the expander is unavailable or a starter fault is latched.
     */
    void requestCrank();

    /**
     * @brief Set the pre-crank dwell used by update() for an armed crank (RAM only).
     * @param ms dwell in ms; a value outside CRANK_DWELL_MS_MIN..MAX is replaced by
     *           ACC_PRECRANK_DWELL_MS (crankDwellMsOrDefault()). The owner
     *           (VehicleController) persists it in NVS "crank"/"dwell_ms". A new value
     *           applies from the next update(), without restarting the dwell clock.
     */
    void setPrecrankDwellMs(uint16_t ms) { precrankDwellMs_ = crankDwellMsOrDefault(ms); }

    /** @brief Pre-crank dwell in use, ms */
    uint16_t getPrecrankDwellMs() const { return precrankDwellMs_; }

    /**
     * @brief Set the starter time limit per start attempt (RAM only).
     * @param ms limit in ms; a value outside CRANK_MAX_MS_MIN..MAX is replaced by
     *           CRANKING_TIMEOUT (crankMaxMsOrDefault()). The owner (VehicleController)
     *           persists it in NVS "crank"/"max_ms". setIgnitionState(CRANKING) latches
     *           it, so a new value applies from the NEXT attempt; a running attempt keeps
     *           the limit it started with.
     */
    void setCrankMaxMs(uint16_t ms) { crankMaxMs_ = crankMaxMsOrDefault(ms); }

    /** @brief Starter time limit in use for the next attempt, ms */
    uint16_t getCrankMaxMs() const { return crankMaxMs_; }

    /**
     * @brief Set front light state
     * @param on true to turn light ON, false for OFF
     */
    void setFrontLight(bool on);

    /**
     * @brief Front-wheel lock request.
     * @param locked requested lock state
     *
     * Called only for the web `set_wheel_lock` command and the GCS lock command
     * (MAV_CMD_USER_2); no RC / MAVLink servo channel drives the lock (since 1.5.34).
     *
     * Fitted (RELAY_WHEEL_LOCK_FITTED = 1; aztec: Relay_4+5+6, quad: Relay_5+6): drives the
     * whole wheel-lock mask (RELAY_SET_WHEEL_LOCK) with a verified whole-port write.
     * A LOCK request first releases every web test relay. Refused while the expander
     * is unavailable.
     *
     * Not fitted (RELAY_WHEEL_LOCK_FITTED = 0): there is no relay behind
     * this function, so a LOCK request is rejected: nothing is written to the port, the
     * reported state stays "released", and the first LOCK request after boot is logged
     * once.
     * @return true when applied or already in the requested state; false when the
     *         request cannot be honoured (expander unavailable, or LOCK while not fitted)
     */
    bool setWheelLock(bool locked);

    /**
     * @brief Web relay test: energize or release one relay by its board number.
     * @param relayNumber 1..8 (Relay_N, mapped to its IO bit through relayIoMask())
     * @param on          true to energize, false to release
     * @param reason      set to a human-readable error when the request is refused
     * @return true if applied (or already in the requested state)
     *
     * Turning a relay ON is refused unless the expander is available, the ignition is
     * OFF, no crank is armed, the front light is off and the wheel lock (where fitted)
     * is released. Turning OFF is always accepted
     * while the expander is available.
     */
    bool setRelayTest(uint8_t relayNumber, bool on, const char*& reason);

    /**
     * @brief Relays currently energized by the web relay test, in relay-number order
     * (bit0 = Relay_1 … bit7 = Relay_8), derived from the output shadow byte through
     * the IO routing. 0 while the expander is unavailable.
     */
    uint8_t getRelayTestBits() const;

    /**
     * @brief Port mask of relay `relayNumber` (1..8) on the ACTIVE board (RelayBoardLaw.h
     * table: PCA9557 Relay.PrjPcb routing, XL9535 identity or the TCA9554 Relay_v2
     * routing); 0 for any other number
     * and while no board was detected.
     */
    uint8_t relayIoMask(uint8_t relayNumber) const {
        return table_ ? relayTableMask(*table_, relayNumber) : (uint8_t)0;
    }

    // ---- Headlight washer (Relay_8, timed pulse) ----

    /**
     * @brief Start (or restart) a headlight-washer pulse.
     * @param reason    set to the refusal text when refused ("washer not fitted - enable it
     *                  in Calibration", "relay board unavailable", "ignition is OFF",
     *                  "engine start in progress")
     * @param restarted set true when a running pulse was restarted
     * @return true when the pulse runs (the write verified)
     *
     * Clears every web test relay before the write. The pulse length in force now
     * (getWasherPulseMs()) is latched for this pulse.
     */
    bool requestWasher(const char*& reason, bool& restarted);

    /**
     * @brief End a running pulse early (journal `washer_abort why=<why>`); no-op when none
     * runs. Writes the port when the board is available.
     */
    void stopWasher(const char* why);

    /** @brief True while a washer pulse runs (false while the board is unavailable) */
    bool isWasherOn() const { return isAvailable() && washerOn_; }

    /** @brief Remaining time of the running pulse, ms; 0 when none runs */
    uint32_t getWasherRemainingMs() const;

    /**
     * @brief Pulse length for the next wash (RAM only); a value outside
     * WASHER_PULSE_MS_MIN..MAX is replaced by WASHER_PULSE_MS_DEFAULT. A running pulse
     * keeps the length it started with.
     */
    void setWasherPulseMs(uint16_t ms) { washerPulseMs_ = washerPulseMsOrDefault(ms); }

    /** @brief Pulse length for the next wash, ms */
    uint16_t getWasherPulseMs() const { return washerPulseMs_; }

    /**
     * @brief Washer fitted switch (RAM only; VehicleController persists it). Off refuses
     * every wash request and ends a running pulse (`washer_abort why=not_fitted`). The web
     * relay test ignores it.
     */
    void setWasherFitted(bool fitted);

    /** @brief Washer fitted switch in use */
    bool isWasherFitted() const { return washerFitted_; }

    /** @brief True if relays are wired behind the wheel-lock function (RELAY_WHEEL_LOCK_FITTED) */
    static constexpr bool isWheelLockFitted() { return RELAY_WHEEL_LOCK_FITTED != 0; }

    /**
     * @brief Update cranking state based on engine RPM
     *
     * Call this method periodically (every loop iteration) to monitor cranking.
     * Engages an armed crank once the ignition line has been powered for the configured
     * pre-crank dwell (crankArmedDecide(), CrankLaw.h), or suppresses it if the engine is
     * already running. Automatically stops cranking if:
     * - Engine RPM exceeds threshold (engine started)
     * - the starter time limit latched when the attempt entered CRANKING elapsed without
     *   engine start (crankTimedOut(), CrankLaw.h; setCrankMaxMs(), default CRANKING_TIMEOUT)
     *
     * While the driver is faulted this instead re-attempts the safe-state port
     * write (one attempt per call) and, every RELAY_RECOVER_MS, re-initializes the
     * relay port seeded with the shadow (attemptRecovery()) until it verifies.
     *
     * @param engineRpm EFFECTIVE engine RPM (tacho when fitted, CAN otherwise; 0 when none is valid —
     *                  the CAN value is also cleared at ignition OFF)
     */
    void update(uint16_t engineRpm);

    /**
     * @brief Get current ignition state
     * @return Current ignition state; OFF whenever the expander is unavailable
     */
    IgnitionState getIgnitionState() const {
        return isAvailable() ? currentIgnitionState_ : IgnitionState::OFF;
    }

    /**
     * @brief True while the starter relay output bit is set in the port shadow — a crank
     * (IgnitionState::CRANKING) or a web relay test of the starter relay. Used to suppress
     * the 12 V battery low warning during the cranking sag.
     */
    bool isStarterEnergized() const { return (outputShadow_ & maskStarter_) != 0; }

    /**
     * @brief Get current front light state
     * @return true if light is ON, false if OFF
     */
    bool getFrontLight() const { return frontLightOn_; }

    /**
     * @brief True while a dwell-gated crank is armed (requestCrank() → pre-crank dwell).
     * The reported state is ACC meanwhile; IGN_STATE shows it as CRANKING.
     */
    bool isCrankPending() const { return isAvailable() && crankArmed_; }

    /**
     * @brief Get current front-wheel lock state
     * @return the commanded lock state when fitted; always false when not fitted
     *         (see isWheelLockFitted())
     */
#if RELAY_WHEEL_LOCK_FITTED
    bool getWheelLock() const { return wheelLockOn_; }
#else
    bool getWheelLock() const { return false; }
#endif

    /**
     * @brief True when the relay expander failed to initialize or a port write
     * could not be verified. Published in telemetry as `io_relay_fault`.
     */
    bool isFaulted() const { return !initialized_ || faulted_; }

    /** @brief True when relay commands are actually reaching the hardware */
    bool isAvailable() const { return initialized_ && !faulted_; }

    // ---- Relay board selection (telemetry relay_board / _addr / _cfg / _reboot / _error) ----

    /** @brief Board in use, latched at boot (NONE when detection failed) */
    RelayBoardKind getBoardKind() const { return boardKind_; }

    /** @brief 7-bit address of the board in use; 0 when none */
    uint8_t getBoardAddress() const { return boardKind_ == RelayBoardKind::NONE ? 0 : boardAddr_; }

    /** @brief Setting used for detection at boot (out-of-range stored values read as AUTO) */
    RelayBoardSetting getBootSetting() const { return bootSetting_; }

    /** @brief Setting currently stored in NVS (changes apply after reboot) */
    RelayBoardSetting getStoredSetting() const { return storedSetting_; }

    /** @brief True while the stored setting differs from the one used at boot */
    bool isBoardRebootPending() const { return storedSetting_ != bootSetting_; }

    /** @brief Why no board is in use / the boot init failed; NONE otherwise */
    RelayBoardError getBoardError() const { return boardError_; }

    /**
     * @brief Persist a new relay board setting (NVS `relay`/`board`). The running board,
     * address and masks are untouched — the value is used from the next boot.
     * @return true when NVS holds the new value (RAM copy updated only then)
     */
    bool saveBoardSetting(RelayBoardSetting setting);

    /**
     * @brief Fail-safe: turn ignition, starter, front light and the headlight washer OFF
     * and release every web test relay. The front-wheel lock (where fitted) deliberately holds its last
     * state; every other relay ends up off.
     */
    void allOff();

private:
    // Every driver is a member (no heap); port_ points at the detected one. The XL9535 and
    // the TCA9554 can sit at any of 0x20..0x27, so there is one instance of each per address
    // (each is bound to its address at construction; xl_[] also serves as that address's
    // detection probe).
    PCA9557Expander pca_;
    XL9535Expander xl_[8];
    TCA9554Expander tca_[8];
    IRelayPort* port_;               // nullptr until a board is detected
    const uint8_t (*table_)[8];      // active Relay_N -> port bit table; nullptr while none

    // Board selection (latched in begin())
    RelayBoardKind boardKind_;
    uint8_t boardAddr_;
    RelayBoardSetting bootSetting_;
    RelayBoardSetting storedSetting_;
    RelayBoardError boardError_;

    // Function port masks, built in begin() from RELAY_SET_* and the active table
    uint8_t maskIgnition_;
    uint8_t maskStarter_;
    uint8_t maskFrontLight_;
#if RELAY_WHEEL_LOCK_FITTED
    uint8_t maskWheelLock_;
#endif
    uint8_t maskWasher_;
    uint8_t maskReserved_;

    uint8_t outputShadow_;   // whole-port shadow; bits per the runtime masks above

    bool initialized_;       // begin() succeeded
    bool faulted_;           // a port write could not be verified
    bool starterInhibit_;    // crank requests refused until a write verifies clean again
    bool allOffEscalation_;  // repeat the all-off write on every update() while faulted
    bool initPending_;       // boot initPort failed: only the timed recovery may touch the port
    uint32_t lastRecoverMs_; // millis() of the fault raise / last recovery attempt
    bool recoverFailLogged_; // a failed recovery attempt is logged once per fault episode

    // State tracking
    IgnitionState currentIgnitionState_;
    bool frontLightOn_;
#if RELAY_WHEEL_LOCK_FITTED
    bool wheelLockOn_;             // commanded lock state (held through allOff())
#else
    bool wheelLockRejectLogged_;   // the "wheel lock not fitted" message is logged once per boot
#endif

    // Cranking state tracking
    uint32_t crankingStartTime_;   // Time when cranking started (milliseconds)
    bool isCranking_;              // True if currently in cranking state

    // Web relay test
    uint8_t testMask_;                 // port bits (IO) energized by the relay test
    uint32_t testOnSince_[8];          // millis() each test relay (index = relay number - 1) went on

    // Pre-crank dwell tracking
    uint32_t ignitionHighSince_;   // millis() when the ignition/ECU line went LOW->HIGH; 0 while OFF
    bool crankArmed_;              // True if a dwell-gated crank is pending
    uint16_t precrankDwellMs_;     // configured pre-crank dwell, ms (setPrecrankDwellMs())

    // Starter time limit (change add-crank-time-limit-setting)
    uint16_t crankMaxMs_;          // configured limit for the next attempt, ms (setCrankMaxMs())
    uint16_t crankLimitMs_;        // limit latched by the running attempt on entering CRANKING

    // Headlight washer (change add-headlight-washer-relay)
    bool washerOn_;                // a pulse is running (maskWasher_ in the shadow)
    bool washerFitted_;            // fitted switch (setWasherFitted(), default off)
    uint32_t washerSince_;         // millis() of the (re)start
    uint16_t washerLimitMs_;       // pulse length latched at the (re)start
    uint16_t washerPulseMs_;       // configured length for the next wash (setWasherPulseMs())

    /**
     * @brief Mark a running pulse ended early and journal `washer_abort why= left_ms=`
     * (no port write — the caller writes next).
     * @return true if a pulse was running
     */
    bool abortWasher(const char* why);

    /** @brief Recompute the shadow byte from the tracked state and write the port */
    void updateRelays();

    /** @brief Shadow byte for the tracked functions plus the active test bits */
    uint8_t computeShadow() const;

    /**
     * @brief Drop every web test bit (no port write — the caller writes next).
     * @param why logged when any test bit was actually set
     * @return true if any test bit was set
     */
    bool clearRelayTests(const char* why);

    /** @brief Release test relays whose auto-off time has elapsed */
    void expireRelayTests();

    /** @brief Port bits -> relay-number bitfield (bit0 = Relay_1 … bit7 = Relay_8), active table */
    uint8_t getRelayTestBitsFromMask(uint8_t portBits) const;

    /** @brief Read the stored setting from NVS (absent / out-of-range → AUTO, logged, not rewritten) */
    static RelayBoardSetting loadBoardSetting();

    /** @brief Log the detection fault (with the kind-probe verdict) and the 0x18..0x27 scan */
    void logDetectionFault(uint16_t ackMask, const RelayKindProbeResult& probe);

    /**
     * @brief Read-only XL9535 / TCA9554 kind probe at `address` (design D3): run twice,
     * address-only / pointer 0x03 / pointer 0x06 / address-only, NO data byte. Raw `Wire`
     * transactions on the bus bound at construction, not through IRelayPort.
     */
    RelayKindProbeResult runKindProbe(uint8_t address);

    /** @brief Starter escalation: all-off shadow + write, ignition latched OFF, crank inhibit */
    void escalateStarter();

    /**
     * @brief Timed recovery while faulted: initPort(shadow) (starter never seeded) and one
     * verified write of the shadow. Bounded: four init transactions + one write + one read.
     */
    void attemptRecovery();

    /**
     * @brief Write the whole port and verify it by reading the PINS back (readPins()).
     * Retries up to `attempts` times. On persistent failure raises the fault and,
     * if any starter-mask bit was set, runs the starter escalation (all-off,
     * ignition OFF, crank inhibit).
     * @param value    port byte to write
     * @param attempts verification attempts (the faulted-path retry in update() uses
     *                 1, so a wedged bus cannot cost the control loop several I2C
     *                 timeouts per iteration)
     * @return true if the write verified
     */
    bool writePort(uint8_t value, uint8_t attempts = RELAY_WRITE_RETRIES);

    /** @brief Immediate best-effort all-relays-off write (no retry loop) */
    void forceAllOffWrite();

    /**
     * @brief Set or clear a whole function mask in the shadow byte.
     *
     * A mask may cover more than one relay (none do on aztec today, but the quad
     * bike pairs relays), so every bit of the mask moves together.
     */
    static uint8_t withMask(uint8_t value, uint8_t mask, bool on) {
        return on ? (uint8_t)(value | mask) : (uint8_t)(value & (uint8_t)~mask);
    }
};

/**
 * @brief Get ignition state name as string
 * @param state Ignition state enum
 * @return State name string
 */
inline const char* getRelayIgnitionStateName(RelayController::IgnitionState state) {
    switch (state) {
        case RelayController::IgnitionState::OFF: return "OFF";
        case RelayController::IgnitionState::ACC: return "ACC";
        case RelayController::IgnitionState::IGNITION: return "IGNITION";
        case RelayController::IgnitionState::CRANKING: return "CRANKING";
        default: return "UNKNOWN";
    }
}

#endif // RELAY_CONTROLLER_H
