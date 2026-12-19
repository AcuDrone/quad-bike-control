#ifndef BRAKE_CURRENT_SENSE_H
#define BRAKE_CURRENT_SENSE_H

#include <Arduino.h>
#include <Wire.h>
#include "Constants.h"
#include "PCA9557Expander.h"

/**
 * @brief Brake actuator motor current sense + stroke recorder (change
 * add-brake-current-contact-control, stage 1 = firmware 1.6.10: measured, displayed and recorded
 * only — the brake logic does not use it).
 *
 * Hardware (Control_v0): each BTS7960 IS pin goes through a 4.7 kΩ / 10 kΩ / BAV199 / 100 nF
 * network into the CD4051 8:1 mux U1; its common output is read on PIN_ADC_IS_MUX (GPIO3, ADC1).
 * The mux select / enable lines come from the on-board PCA9557 U2 @ PCA9557_ADDR_IS_MUX (0x1C) on
 * I2C2 (Wire1): INH = IO2, A = IO5, B = IO6, C = IO7 (IS_MUX_BIT_*). The brake actuator on X7 uses
 * CH1 (L_IS, retract) and CH2 (R_IS, extend).
 *
 * U2 (design D3): begin() writes the output register 0x04 FIRST (INH high = mux off, selects low,
 * unused bits low), then the configuration register 0x00 (all outputs, so the unconnected pins
 * never float), and reads both back. After that U2 is written ONLY when the drive direction asks
 * for another channel (extend → CH2 = 0x40, retract → CH1 = 0x20; stopped keeps the last
 * channel): one 3-byte write + one read-back, no traffic while the direction holds. A failed write
 * or a read-back mismatch marks the sense invalid (journal `I2C W ismux_fail addr=0x1C err=<n>`);
 * a re-configuration is retried every BRAKE_IS_RECOVER_MS, each retry first asking the main-owned
 * I2cBusRecovery::recover("ismux", err) — the only code that restarts Wire1 — and a success
 * journals `I2C I ismux_ok`. Every transaction is bounded by I2C_TIMEOUT_MS; nothing here ever
 * blocks or touches the brake drive.
 *
 * Sampling (design D4): every BRAKE_IS_SAMPLE_MS the pin is read BRAKE_IS_ADC_AVG times
 * (calibrated mV, averaged); the BRAKE_IS_SETTLE_SAMPLES sample(s) after a channel switch are
 * discarded. The published quantity is node millivolts; amps are only a display estimate
 * (BRAKE_IS_MV_PER_A, nominal). A reading ≥ BRAKE_IS_SAT_MV is flagged saturated, not rejected.
 * About zero is a valid reading (the retract channel reads zero once the actuator's own limit
 * switch has opened): validity is the U2 side only.
 *
 * Recorder (design D20): a static RAM buffer of BRAKE_TRACE_SAMPLES × 6 B (no heap). States idle
 * / armed / recording / ready. Armed, it starts on the first update() with a non-zero drive (or at
 * once if the drive is already non-zero) and records one sample per sampling tick until the buffer
 * is full or recStop(). Arming again discards the old trace (the trace sequence number changes,
 * which also ends a download in progress early). The web server reads the ready trace from its
 * own task through the static trace*() accessors.
 *
 * Main loop only (update(), begin(), recArm(), recStop()); the trace*() readers are safe from the
 * AsyncTCP task while the state is READY (nothing writes the buffer then).
 */
class BrakeCurrentSense {
public:
    /** @brief Recorder state, telemetry `brake_rec` */
    enum class RecState : uint8_t { IDLE = 0, ARMED = 1, RECORDING = 2, READY = 3 };

    /** @brief One recorded sample, 6 B (design D20) */
    struct TraceSample {
        uint16_t t;      // ms from the start of the recording
        uint16_t mv;     // node mV; TRACE_MV_NONE = sense invalid or the sample discarded after a switch
        int8_t drive;    // drive in force, scaled to −127…127 (traceDriveToRaw() restores −255…255)
        uint8_t flags;   // TRACE_F_*
    };

    static constexpr uint16_t TRACE_MV_NONE    = 0xFFFF;
    static constexpr uint8_t  TRACE_F_CH2      = 0x01;   // mux channel 2 (R_IS, extend), else 1
    static constexpr uint8_t  TRACE_F_IN5      = 0x02;   // raw In5 "released" asserted (diagnostic)
    static constexpr uint8_t  TRACE_F_SAT      = 0x04;   // mv ≥ BRAKE_IS_SAT_MV
    static constexpr uint8_t  TRACE_F_SETTLE   = 0x08;   // sample discarded after a channel switch
    // bits 4-7: brake state (stage 2)

    /** @brief Values printed in the trace CSV header, captured when the recording starts */
    struct TraceMeta {
        uint32_t startUptimeMs;
        uint16_t travelMs;
        uint8_t holdPwm;
    };

    explicit BrakeCurrentSense(TwoWire& bus = Wire1);

    /**
     * @brief Attach the ADC pin (ADC_11db) and configure U2 (output 0x04, config 0x00, both
     * read back). The bus must already be open (main.cpp).
     * @return true when U2 is configured and verified (the sense is valid)
     */
    bool begin();

    /**
     * @brief Channel follow + sampling + recorder. Call every loop, right before the brake control.
     * @param nowMs millis()
     * @param drive the drive in force (BTS7960Controller::lastSpeed(), −255…255, + = extend)
     * @param in5   raw In5 "released" asserted (recorded only)
     */
    void update(uint32_t nowMs, int16_t drive, bool in5);

    /** @brief True when U2 is configured and verified (the samples may be used) */
    bool isValid() const { return valid_; }

    /** @brief Latest kept sample in mV; −1 when invalid or before the first sample */
    int32_t lastMv() const { return (valid_ && hasSample_) ? (int32_t)lastMv_ : -1; }

    /** @brief Highest kept sample since the previous call in mV, then reset; −1 when invalid */
    int32_t peakMvAndReset();

    /** @brief Selected mux channel (1 / 2), 0 = none yet (mux off) */
    uint8_t channel() const { return channel_; }

    /** @brief Latest kept sample was ≥ BRAKE_IS_SAT_MV */
    bool saturated() const { return valid_ && lastSat_; }

    /**
     * @brief The latest sampling tick as taken (USB brake console stream / status). `seq` counts
     * the ticks since boot (one per BRAKE_IS_SAMPLE_MS at most, one per update() at most), so a
     * reader polling once per loop sees every tick. `mv` −1 = sense invalid, no channel yet, or the
     * sample discarded after a channel switch.
     */
    struct TickSample {
        uint32_t seq;
        uint32_t ms;     // millis() of the tick
        int16_t drive;   // drive in force, −255…255
        uint8_t ch;      // mux channel 0 / 1 / 2
        int32_t mv;
        bool sat;
    };
    TickSample lastTick() const { return tick_; }

    // ---- Stroke recorder (main loop) ----
    /** @brief Arm (discards any old trace); the header values are those in use now */
    void recArm(uint16_t travelMs, uint8_t holdPwm);
    /** @brief Stop: RECORDING → READY (IDLE if nothing was recorded), ARMED → IDLE. @return samples */
    uint16_t recStop();
    RecState recState() const { return traceState(); }

    // ---- Trace readers (any task) ----
    static RecState traceState();
    static uint32_t traceSeq();
    static uint16_t traceCount();
    static bool traceSample(uint16_t i, TraceSample& out);
    static TraceMeta traceMeta();
    /** @brief Stored drive (−127…127) back to the −255…255 scale (exact at 0 and ±full) */
    static int16_t traceDriveToRaw(int8_t d);

private:
    bool configure();                 // output 0x04, config 0x00, read back both
    bool selectChannel(uint8_t ch);   // write + read back; false on failure / mismatch
    void fault(const char* why);
    void sample(uint32_t nowMs, int16_t drive, bool in5);
    static uint8_t channelByte(uint8_t ch);

    PCA9557Expander expander_;
    bool valid_;
    uint8_t channel_;        // selected channel, 0 = mux off
    uint8_t wantChannel_;    // channel the drive direction asks for (0 = none yet)
    uint8_t settleLeft_;     // samples still to discard after a switch
    uint32_t lastSampleMs_;
    bool sampledOnce_;
    uint32_t lastRetryMs_;
    uint8_t lastErr_;
    uint16_t lastMv_;
    bool lastSat_;
    bool hasSample_;
    int32_t peakMv_;         // −1 = no sample since the last read
    uint32_t recStartMs_;
    TickSample tick_;        // latest sampling tick (lastTick())
};

#endif // BRAKE_CURRENT_SENSE_H
