#include "BrakeCurrentSense.h"
#include "Debug.h"
#include "EventJournal.h"
#include "I2cBusRecovery.h"
#include "BrakeDiagLaw.h"

static_assert(sizeof(BrakeCurrentSense::TraceSample) == 6, "trace sample must stay 6 B (design D20)");
static_assert(BRAKE_IS_SETTLE_SAMPLES <= 255, "settle count is a uint8_t");

namespace {
// Static, not heap (design D20): 800 × 6 B = 4.8 KB.
BrakeCurrentSense::TraceSample s_trace[BRAKE_TRACE_SAMPLES];
volatile uint8_t s_state = (uint8_t)BrakeCurrentSense::RecState::IDLE;
volatile uint32_t s_seq = 0;
volatile uint16_t s_count = 0;
BrakeCurrentSense::TraceMeta s_meta = {0, 0, 0};
// Header values handed over at arm time, copied into s_meta when the recording starts.
uint16_t s_armTravelMs = 0;
uint8_t s_armHoldPwm = 0;
}  // namespace

BrakeCurrentSense::BrakeCurrentSense(TwoWire& bus)
    : expander_(bus, PCA9557_ADDR_IS_MUX),
      valid_(false),
      channel_(0),
      wantChannel_(0),
      settleLeft_(0),
      lastSampleMs_(0),
      sampledOnce_(false),
      lastRetryMs_(0),
      lastErr_(0),
      lastMv_(0),
      lastSat_(false),
      hasSample_(false),
      peakMv_(-1),
      recStartMs_(0),
      tick_{0, 0, 0, 0, -1, false} {
}

uint8_t BrakeCurrentSense::channelByte(uint8_t ch) {
    if (ch == 0) {
        return (uint8_t)(1u << IS_MUX_BIT_INH);   // 0x04: mux off, selects low, unused low
    }
    // INH low; A/B/C = the channel number's bits 0/1/2. CH1 → 0x20, CH2 → 0x40.
    return (uint8_t)(((ch & 0x01) ? (1u << IS_MUX_BIT_A) : 0u) |
                     ((ch & 0x02) ? (1u << IS_MUX_BIT_B) : 0u) |
                     ((ch & 0x04) ? (1u << IS_MUX_BIT_C) : 0u));
}

bool BrakeCurrentSense::configure() {
    // Output register FIRST, so the pins come up as "mux off" the moment they become outputs.
    const uint8_t off = channelByte(0);
    if (!expander_.writeOutputs(off)) { lastErr_ = expander_.lastError(); return false; }
    if (!expander_.setDirection(0x00)) { lastErr_ = expander_.lastError(); return false; }
    uint8_t out = 0, cfg = 0xFF;
    if (!expander_.readOutputRegister(out)) { lastErr_ = expander_.lastError(); return false; }
    if (!expander_.readConfigRegister(cfg)) { lastErr_ = expander_.lastError(); return false; }
    if (out != off || cfg != 0x00) {
        lastErr_ = 0;   // the bus worked, the device did not keep the value
        Debug::printfFeature(DebugFeature::BRAKE,
            "[ISMUX] read-back mismatch: out=0x%02X (want 0x%02X) cfg=0x%02X (want 0x00)\n",
            out, off, cfg);
        return false;
    }
    channel_ = 0;
    return true;
}

bool BrakeCurrentSense::selectChannel(uint8_t ch) {
    const uint8_t want = channelByte(ch);
    if (!expander_.writeOutputs(want)) { lastErr_ = expander_.lastError(); return false; }
    uint8_t got = 0;
    if (!expander_.readOutputRegister(got)) { lastErr_ = expander_.lastError(); return false; }
    if (got != want) {
        lastErr_ = 0;
        Debug::printfFeature(DebugFeature::BRAKE,
            "[ISMUX] channel %u read-back 0x%02X, want 0x%02X\n", (unsigned)ch, got, want);
        return false;
    }
    channel_ = ch;
    settleLeft_ = BRAKE_IS_SETTLE_SAMPLES;
    return true;
}

void BrakeCurrentSense::fault(const char* why) {
    // Called on a failed boot configuration and on the valid → invalid edge only (a failed retry
    // stays silent in the journal), so the warning is written once per fault episode.
    valid_ = false;
    channel_ = 0;
    hasSample_ = false;
    peakMv_ = -1;
    lastRetryMs_ = millis();
    EventJournal::log(JSrc::I2C, JLvl::W, "ismux_fail", "addr=0x%02X err=%u",
                      (unsigned)PCA9557_ADDR_IS_MUX, (unsigned)lastErr_);
    Debug::printfFeature(DebugFeature::BRAKE,
        "[ISMUX] FAULT (%s, err=%u) - brake current unavailable, retry every %d ms\n",
        why, (unsigned)lastErr_, BRAKE_IS_RECOVER_MS);
}

bool BrakeCurrentSense::begin() {
    // ADC1 attach the same way as GPIO9 (see VehicleController::initBoostRail()): one throwaway
    // analogRead() attaches the pin, then the per-pin attenuation takes effect.
    (void)analogRead(PIN_ADC_IS_MUX);
    analogSetPinAttenuation(PIN_ADC_IS_MUX, ADC_11db);

    if (!configure()) {
        fault("init");
        return false;
    }
    valid_ = true;
    lastRetryMs_ = millis();
    Debug::printfFeature(DebugFeature::BRAKE,
        "[ISMUX] U2 @0x%02X configured (out 0x%02X, cfg 0x00): brake current on GPIO%d, CH%d retract / CH%d extend\n",
        PCA9557_ADDR_IS_MUX, channelByte(0), (int)PIN_ADC_IS_MUX,
        IS_MUX_CH_BRAKE_RETRACT, IS_MUX_CH_BRAKE_EXTEND);
    return true;
}

int32_t BrakeCurrentSense::peakMvAndReset() {
    // No new sample since the last frame: the peak is the latest sample (or −1 without one).
    const int32_t pk = !valid_ ? -1 : (peakMv_ >= 0 ? peakMv_ : lastMv());
    peakMv_ = -1;
    return pk;
}

void BrakeCurrentSense::update(uint32_t nowMs, int16_t drive, bool in5) {
    // Channel the drive direction asks for; stopped keeps the last one.
    if (drive > 0) {
        wantChannel_ = IS_MUX_CH_BRAKE_EXTEND;
    } else if (drive < 0) {
        wantChannel_ = IS_MUX_CH_BRAKE_RETRACT;
    }

    if (!valid_) {
        // Slow retry: bus recovery (acts only on bus evidence, rate-limited across callers) first,
        // then a full re-configuration and the wanted channel.
        if ((uint32_t)(nowMs - lastRetryMs_) >= BRAKE_IS_RECOVER_MS) {
            lastRetryMs_ = nowMs;
            (void)I2cBusRecovery::recover("ismux", lastErr_);
            if (configure() && (wantChannel_ == 0 || selectChannel(wantChannel_))) {
                valid_ = true;
                EventJournal::log(JSrc::I2C, JLvl::I, "ismux_ok", "addr=0x%02X",
                                  (unsigned)PCA9557_ADDR_IS_MUX);
                Debug::printlnFeature(DebugFeature::BRAKE, "[ISMUX] U2 recovered - brake current available");
            } else {
                Debug::printfFeature(DebugFeature::BRAKE, "[ISMUX] retry failed (err=%u)\n",
                                     (unsigned)lastErr_);
            }
        }
    } else if (wantChannel_ != 0 && wantChannel_ != channel_) {
        if (!selectChannel(wantChannel_)) {
            fault("select");
        }
    }

    // Sampling tick (also while invalid, so a recording keeps its time base and drive column).
    if (!sampledOnce_ || (uint32_t)(nowMs - lastSampleMs_) >= BRAKE_IS_SAMPLE_MS) {
        sampledOnce_ = true;
        lastSampleMs_ = nowMs;
        sample(nowMs, drive, in5);
    }
}

void BrakeCurrentSense::sample(uint32_t nowMs, int16_t drive, bool in5) {
    uint16_t mv = TRACE_MV_NONE;
    bool sat = false;
    bool discarded = false;
    if (valid_ && channel_ != 0) {
        uint32_t sum = 0;
        for (uint8_t i = 0; i < BRAKE_IS_ADC_AVG; i++) {
            sum += analogReadMilliVolts(PIN_ADC_IS_MUX);
        }
        uint32_t avg = sum / BRAKE_IS_ADC_AVG;
        if (avg >= TRACE_MV_NONE) avg = TRACE_MV_NONE - 1;
        mv = (uint16_t)avg;
        sat = mv >= BRAKE_IS_SAT_MV;
        if (settleLeft_ > 0) {
            settleLeft_--;
            discarded = true;
        } else {
            lastMv_ = mv;
            lastSat_ = sat;
            hasSample_ = true;
            if ((int32_t)mv > peakMv_) peakMv_ = mv;
        }
    }

    tick_.seq++;
    tick_.ms = nowMs;
    tick_.drive = drive;
    tick_.ch = channel_;
    tick_.mv = (mv == TRACE_MV_NONE || discarded) ? -1 : (int32_t)mv;
    tick_.sat = sat && !discarded;

    // Recorder
    RecState st = (RecState)s_state;
    if (st == RecState::ARMED && drive != 0) {
        recStartMs_ = nowMs;
        s_meta.startUptimeMs = nowMs;
        s_meta.travelMs = s_armTravelMs;
        s_meta.holdPwm = s_armHoldPwm;
        s_count = 0;
        s_state = (uint8_t)RecState::RECORDING;
        st = RecState::RECORDING;
    }
    if (st == RecState::RECORDING) {
        const uint16_t n = s_count;
        if (n < BRAKE_TRACE_SAMPLES) {
            TraceSample& s = s_trace[n];
            const uint32_t t = nowMs - recStartMs_;
            s.t = (uint16_t)(t > 0xFFFFu ? 0xFFFFu : t);
            s.mv = discarded ? TRACE_MV_NONE : mv;
            int32_t d = drive;
            if (d > 255) d = 255;
            if (d < -255) d = -255;
            // −255…255 → −127…127, rounded half away from zero (exact at 0 and ±255)
            s.drive = (int8_t)((d >= 0) ? ((d * 127 + 127) / 255) : -(((-d) * 127 + 127) / 255));
            uint8_t f = 0;
            if (channel_ == IS_MUX_CH_BRAKE_EXTEND) f |= TRACE_F_CH2;
            if (in5) f |= TRACE_F_IN5;
            if (sat && !discarded) f |= TRACE_F_SAT;
            if (discarded) f |= TRACE_F_SETTLE;
            s.flags = f;
            s_count = (uint16_t)(n + 1);
        }
        if (s_count >= BRAKE_TRACE_SAMPLES) {
            s_state = (uint8_t)RecState::READY;
            Debug::printfFeature(DebugFeature::BRAKE, "[BRAKE] Stroke recording full (%u samples)\n",
                                 (unsigned)s_count);
        }
    }
}

void BrakeCurrentSense::recArm(uint16_t travelMs, uint8_t holdPwm) {
    s_state = (uint8_t)RecState::IDLE;   // readers see "no trace" before the sequence moves
    s_seq = s_seq + 1;
    s_count = 0;
    s_armTravelMs = travelMs;
    s_armHoldPwm = holdPwm;
    s_state = (uint8_t)RecState::ARMED;
}

uint16_t BrakeCurrentSense::recStop() {
    const RecState st = (RecState)s_state;
    if (st == RecState::RECORDING) {
        s_state = (uint8_t)((s_count > 0) ? RecState::READY : RecState::IDLE);
    } else if (st == RecState::ARMED) {
        s_count = 0;
        s_state = (uint8_t)RecState::IDLE;
    }
    return s_count;
}

BrakeCurrentSense::RecState BrakeCurrentSense::traceState() { return (RecState)s_state; }
uint32_t BrakeCurrentSense::traceSeq() { return s_seq; }
uint16_t BrakeCurrentSense::traceCount() { return s_count; }
BrakeCurrentSense::TraceMeta BrakeCurrentSense::traceMeta() { return s_meta; }

bool BrakeCurrentSense::traceSample(uint16_t i, TraceSample& out) {
    if (i >= s_count || i >= BRAKE_TRACE_SAMPLES) return false;
    out = s_trace[i];
    return true;
}

int16_t BrakeCurrentSense::traceDriveToRaw(int8_t d) {
    return brakeTraceDriveToRaw(d);   // include/BrakeDiagLaw.h (native-tested)
}
