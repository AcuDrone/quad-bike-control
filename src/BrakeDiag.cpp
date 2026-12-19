#include "BrakeDiag.h"
#include "SteerDiagLaw.h"   // steerDiagMoving(): the same standstill predicate as the steering console

static const BrakeDiagLimits BRAKE_DIAG_LIMITS = {
    BRAKE_TEST_MS_MIN,
    BRAKE_TEST_MS_MAX,
    BRAKE_DIAG_STREAM_MAX_S,
    BRAKE_DIAG_STREAM_DEFAULT_S,
    BRAKE_DIAG_STREAM_EVERY_MAX,
    BRAKE_DIAG_JOURNAL_TAIL_MAX,
};

static const char* recStateToken(BrakeCurrentSense::RecState s) {
    switch (s) {
        case BrakeCurrentSense::RecState::ARMED:     return "armed";
        case BrakeCurrentSense::RecState::RECORDING: return "recording";
        case BrakeCurrentSense::RecState::READY:     return "ready";
        default:                                     return "idle";
    }
}

static const char* sourceToken(InputSource s) {
    switch (s) {
        case InputSource::MAVLINK: return INPUT_SOURCE_NAME_MAVLINK;
        case InputSource::WEB:     return INPUT_SOURCE_NAME_WEB;
        default:                   return INPUT_SOURCE_NAME_FAILSAFE;
    }
}

BrakeDiag::BrakeDiag(VehicleController& vc, BrakeCurrentSense& sense, const SpeedSensor& speed)
    : vc_(vc),
      sense_(sense),
      speed_(speed),
      lastSeq_(0),
      statusPeak_(-1),
      streaming_(false),
      streamStartMs_(0),
      streamEndMs_(0),
      streamEvery_(1),
      streamTicks_(0),
      streamLines_(0),
      streamDrop_(0),
      dumping_(false),
      dumpSeq_(0),
      dumpCount_(0),
      dumpHdr_(-2),
      dumpRow_(0),
      dumpLastProgressMs_(0),
      dumpInfo_(),
      journaling_(false),
      jStream_(),
      jTail_(0),
      jChunk_{},
      jChunkLen_(0),
      jChunkPos_(0),
      jAcc_{},
      jAccLen_(0),
      jAccTrunc_(false),
      jAccReady_(false),
      jEof_(false),
      jBegun_(false),
      jLines_(0),
      jTrunc_(0),
      jLastProgressMs_(0),
      usbTestOwned_(false),
      usbTargetSet_(false),
      usbTarget_(0.0f) {
}

// ---------------------------------------------------------------------------
// Gating
// ---------------------------------------------------------------------------

bool BrakeDiag::moving() const {
    return steerDiagMoving(speed_.isValid(), speed_.getSpeedMs(), BRAKE_DIAG_MAX_SPEED_KMH);
}

// Refusal reason for a USB test stroke / brake target now (nullptr = OK). FAILSAFE (a bare bench)
// and WEB are accepted; MAVLink would overwrite the target every loop and owns the brake.
const char* BrakeDiag::actuateRefusal() const {
    if (vc_.getInputSource() == InputSource::MAVLINK) return "mavlink";
    if (vc_.getTransmission().isGearChangeActive()) return "gear";
    if (moving()) return "speed";
    return nullptr;
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------

bool BrakeDiag::handleLine(const char* line) {
    const BrakeDiagCmd c = brakeDiagParse(line, BRAKE_DIAG_LIMITS);
    switch (c.type) {
        case BrakeDiagCmdType::NOT_BRAKE:
            return false;
        case BrakeDiagCmdType::INVALID:
            Serial.printf("E,%s,%s\n", c.name, c.error ? c.error : "bad_arg");
            return true;
        case BrakeDiagCmdType::HELP:
            printHelp();
            return true;
        case BrakeDiagCmdType::STATUS:
            printStatus();
            return true;
        case BrakeDiagCmdType::STREAM:
            startStream(c.streamS, c.every);
            return true;
        case BrakeDiagCmdType::STREAM_OFF:
            if (streaming_) endStream("off");
            Serial.println("OK brake_stream_off");
            return true;
        case BrakeDiagCmdType::REC_ARM:
            if (dumping_) endDump(false, "rearmed");
            sense_.recArm(vc_.getBrakeTravelMs(), vc_.getBrakeHoldPwm());
            Serial.println("OK brake_rec_arm");
            return true;
        case BrakeDiagCmdType::REC_STOP: {
            const uint16_t n = sense_.recStop();
            Serial.printf("OK brake_rec_stop,n=%u,rec=%s\n", (unsigned)n, recStateToken(sense_.recState()));
            return true;
        }
        case BrakeDiagCmdType::REC_DUMP:
            if (sense_.recState() != BrakeCurrentSense::RecState::READY) {
                Serial.println("E,brake_rec_dump,no_trace");
                return true;
            }
            if (dumping_) endDump(false, "superseded");
            Serial.println("OK brake_rec_dump");
            startDump();
            return true;
        case BrakeDiagCmdType::TEST: {
            const char* why = actuateRefusal();
            if (why) {
                Serial.printf("E,brake_test,%s\n", why);
                return true;
            }
            vc_.startBrakeTestUsb(c.duty, c.ms);
            usbTestOwned_ = true;
            Serial.printf("OK brake_test,duty=%ld,drive=%d,ms=%lu\n", (long)c.duty,
                          (int)brakeTestDutyToDrive(c.duty), (unsigned long)c.ms);
            return true;
        }
        case BrakeDiagCmdType::ABORT:
            vc_.abortBrakeTest("aborted");   // the end line comes from update() if it was ours
            Serial.println("OK brake_abort");
            return true;
        case BrakeDiagCmdType::SET: {
            const char* why = actuateRefusal();
            if (why) {
                Serial.printf("E,brake_set,%s\n", why);
                return true;
            }
            vc_.setBrakeTargetUsb((float)c.pct);
            usbTarget_ = vc_.getBrakeTargetPct();   // applyBrake() maps < 5 % to 0
            usbTargetSet_ = true;
            Serial.printf("OK brake_set,target=%.0f\n", (double)usbTarget_);
            return true;
        }
        case BrakeDiagCmdType::STOP:
            stopAll();
            return true;
        case BrakeDiagCmdType::BOOT:
            printBoot();
            return true;
        case BrakeDiagCmdType::JOURNAL:
            if (journaling_) endJournal(false, "superseded");
            Serial.printf("OK brake_journal,tail=%lu\n", (unsigned long)c.tail);
            startJournal(c.tail);
            return true;
    }
    return true;
}

void BrakeDiag::stopAll() {
    vc_.abortBrakeTest("stop");
    if (streaming_) endStream("stop");
    if (dumping_) endDump(false, "stop");
    if (journaling_) endJournal(false, "stop");
    // Release only a target this console set (never undo a web operator's brake), and never under
    // MAVLink (it re-applies its own value every loop). Not speed-gated: this is the way out.
    bool released = false;
    if (usbTargetSet_ && vc_.getBrakeTargetPct() == usbTarget_ &&
        vc_.getInputSource() != InputSource::MAVLINK && usbTarget_ != 0.0f) {
        vc_.setBrakeTargetUsb(0.0f);
        released = true;
    }
    usbTargetSet_ = false;
    Serial.printf("OK brake_stop,released=%d,target=%.0f\n", released ? 1 : 0, (double)vc_.getBrakeTargetPct());
}

// ---------------------------------------------------------------------------
// Main poll
// ---------------------------------------------------------------------------

void BrakeDiag::update() {
    const uint32_t now = millis();

    // A USB test stroke that has ended (by time or any abort path): one report line.
    if (usbTestOwned_ && !vc_.isBrakeTestActive()) {
        usbTestOwned_ = false;
        Serial.printf("I,brake_test,end,reason=%s,ran_ms=%lu,rec=%s,n=%u\n", vc_.getBrakeTestEndReason(),
                      (unsigned long)vc_.getBrakeTestRanMs(), recStateToken(sense_.recState()),
                      (unsigned)BrakeCurrentSense::traceCount());
    } else if (usbTestOwned_ && moving()) {
        vc_.abortBrakeTest("speed");   // reported on the next update()
    }

    // The target set here was replaced (web slider, MAVLink): no longer ours to release.
    if (usbTargetSet_ && vc_.getBrakeTargetPct() != usbTarget_) usbTargetSet_ = false;

    // New sampling tick (at most one per loop: sampling runs inside VehicleController::update()).
    const BrakeCurrentSense::TickSample t = sense_.lastTick();
    if (t.seq != lastSeq_) {
        lastSeq_ = t.seq;
        if (t.mv > statusPeak_) statusPeak_ = t.mv;
        if (streaming_) serviceStream(t);
    }
    if (streaming_ && (int32_t)(now - streamEndMs_) >= 0) endStream("time");

    if (dumping_) serviceDump(now);
    if (journaling_) serviceJournal(now);
}

// ---------------------------------------------------------------------------
// Stream
// ---------------------------------------------------------------------------

void BrakeDiag::startStream(uint32_t seconds, uint32_t every) {
    if (streaming_) endStream("superseded");
    const uint32_t now = millis();
    streaming_ = true;
    streamStartMs_ = now;
    streamEndMs_ = now + seconds * 1000UL;
    streamEvery_ = every;
    streamTicks_ = 0;
    streamLines_ = 0;
    streamDrop_ = 0;
    // Only ticks taken after this point: this loop's tick (sampled before the command line was
    // read) would carry a time before the stream start.
    lastSeq_ = sense_.lastTick().seq;
    Serial.printf("OK brake_stream,s=%lu,every=%lu\n", (unsigned long)seconds, (unsigned long)every);
}

void BrakeDiag::endStream(const char* reason) {
    streaming_ = false;
    Serial.printf("I,brake_stream,end,reason=%s,lines=%lu,drop=%lu\n", reason, (unsigned long)streamLines_,
                  (unsigned long)streamDrop_);
}

void BrakeDiag::serviceStream(const BrakeCurrentSense::TickSample& t) {
    if ((streamTicks_++ % streamEvery_) != 0) return;
    char buf[48];
    const int n = snprintf(buf, sizeof(buf), "B,%lu,%d,%u,%ld\n", (unsigned long)(t.ms - streamStartMs_),
                           (int)t.drive, (unsigned)t.ch, (long)t.mv);
    if (n <= 0) return;
    const size_t len = (size_t)(n < (int)sizeof(buf) ? n : (int)sizeof(buf) - 1);
    if (!brakeDiagFits(Serial.availableForWrite(), len, BRAKE_DIAG_TX_RESERVE)) {
        streamDrop_++;   // never block the control loop on USB
        return;
    }
    Serial.write(reinterpret_cast<const uint8_t*>(buf), len);
    streamLines_++;
}

// ---------------------------------------------------------------------------
// Trace dump (paced, whole lines only, never blocks)
// ---------------------------------------------------------------------------

void BrakeDiag::startDump() {
    dumping_ = true;
    dumpSeq_ = BrakeCurrentSense::traceSeq();
    dumpCount_ = BrakeCurrentSense::traceCount();
    dumpHdr_ = -2;
    dumpRow_ = 0;
    dumpLastProgressMs_ = millis();
    const BrakeCurrentSense::TraceMeta m = BrakeCurrentSense::traceMeta();
    dumpInfo_ = BrakeTraceHeaderInfo{FIRMWARE_VERSION, BOARD_NAME, millis(), m.startUptimeMs, dumpCount_,
                                     BRAKE_IS_SAMPLE_MS, m.travelMs, m.holdPwm, BRAKE_IS_MV_PER_A,
                                     BRAKE_IS_SAT_MV};
}

void BrakeDiag::endDump(bool ok, const char* reason) {
    dumping_ = false;
    if (ok) {
        Serial.printf("I,brake_trace,end,rows=%u,seq=%lu\n", (unsigned)dumpRow_, (unsigned long)dumpSeq_);
    } else {
        Serial.printf("E,brake_trace,aborted,reason=%s\n", reason);
    }
}

void BrakeDiag::serviceDump(uint32_t now) {
    if (BrakeCurrentSense::traceSeq() != dumpSeq_ ||
        BrakeCurrentSense::traceState() != BrakeCurrentSense::RecState::READY) {
        endDump(false, "rearmed");
        return;
    }
    char line[200];
    for (int i = 0; i < BRAKE_DIAG_DUMP_LINES_PER_LOOP; ++i) {
        int n = 0;
        int nextHdr = dumpHdr_;
        uint16_t nextRow = dumpRow_;
        bool last = false;
        if (dumpHdr_ == -2) {
            n = snprintf(line, sizeof(line), "I,brake_trace,begin,n=%u,seq=%lu\n", (unsigned)dumpCount_,
                         (unsigned long)dumpSeq_);
            nextHdr = 0;
        } else if (dumpHdr_ >= 0) {
            n = brakeTraceHeaderLine(dumpHdr_, line, sizeof(line), dumpInfo_);
            nextHdr = dumpHdr_ + 1;
            if (n <= 0) {   // past the header block: rows next
                dumpHdr_ = -1;
                continue;
            }
        } else if (dumpRow_ < dumpCount_) {
            BrakeCurrentSense::TraceSample smp;
            if (!BrakeCurrentSense::traceSample(dumpRow_, smp)) {
                endDump(false, "rearmed");
                return;
            }
            const int mv = (smp.mv == BrakeCurrentSense::TRACE_MV_NONE) ? -1 : (int)smp.mv;
            n = brakeTraceRowLine(line, sizeof(line), smp.t, BrakeCurrentSense::traceDriveToRaw(smp.drive),
                                  (smp.flags & BrakeCurrentSense::TRACE_F_CH2) != 0, mv,
                                  (smp.flags & BrakeCurrentSense::TRACE_F_IN5) != 0,
                                  (smp.flags & BrakeCurrentSense::TRACE_F_SAT) != 0);
            nextRow = (uint16_t)(dumpRow_ + 1);
        } else {
            last = true;
        }
        if (last) {
            endDump(true, nullptr);
            return;
        }
        if (n <= 0) { endDump(false, "format"); return; }
        if (!brakeDiagFits(Serial.availableForWrite(), (size_t)n, BRAKE_DIAG_TX_RESERVE)) break;
        Serial.write(reinterpret_cast<const uint8_t*>(line), (size_t)n);
        dumpHdr_ = nextHdr;
        dumpRow_ = nextRow;
        dumpLastProgressMs_ = now;
    }
    if (dumping_ && brakeDiagStalled(dumpLastProgressMs_, now, BRAKE_DIAG_DUMP_STALL_MS)) {
        endDump(false, "stall");
    }
}

// ---------------------------------------------------------------------------
// Reset reason + event journal over USB (added 2026-12-18 after the bench USB incident).
// Read-only: nothing here changes the journal configuration or its contents.
// ---------------------------------------------------------------------------

void BrakeDiag::printBoot() {
    const EventJournal::BootInfo bi = EventJournal::bootInfo();
    const BrakeBootInfo b{EventJournal::bootNumber(), bi.reset, millis(), (uint32_t)ESP.getFreeHeap(),
                          (uint32_t)ESP.getMinFreeHeap(), bi.replay, bi.replayLines, bi.replayLost,
                          bi.replayFromBoot, EventJournal::flashWritesEnabled(), FIRMWARE_VERSION};
    char line[200];
    const int n = brakeBootLine(line, sizeof(line), b);
    if (n > 0) Serial.write(reinterpret_cast<const uint8_t*>(line), (size_t)n);
}

void BrakeDiag::startJournal(uint32_t tail) {
    jStream_ = EventJournal::openStream(tail);   // RAM lines copied now; files read as the dump runs
    journaling_ = true;
    jTail_ = tail;
    jChunkLen_ = 0;
    jChunkPos_ = 0;
    jAccLen_ = 0;
    jAccTrunc_ = false;
    jAccReady_ = false;
    jEof_ = false;
    jBegun_ = false;
    jLines_ = 0;
    jTrunc_ = 0;
    jLastProgressMs_ = millis();
}

void BrakeDiag::endJournal(bool ok, const char* reason) {
    journaling_ = false;
    jStream_.reset();   // frees the RAM copy, releases the rotation hold
    if (ok) {
        Serial.printf("I,brake_journal,end,lines=%lu,trunc=%lu\n", (unsigned long)jLines_, (unsigned long)jTrunc_);
    } else {
        Serial.printf("E,brake_journal,aborted,reason=%s\n", reason);
    }
}

void BrakeDiag::serviceJournal(uint32_t now) {
    char line[160];
    if (!jBegun_) {
        const int n = snprintf(line, sizeof(line), "I,brake_journal,begin,boot=%lu,tail=%lu,ram_lines=%u,jfs=%d\n",
                               (unsigned long)EventJournal::bootNumber(), (unsigned long)jTail_,
                               jStream_ ? (unsigned)jStream_->ramLines() : 0U,
                               EventJournal::flashWritesEnabled() ? 1 : 0);
        if (n <= 0 || !brakeDiagFits(Serial.availableForWrite(), (size_t)n, BRAKE_DIAG_TX_RESERVE)) {
            if (brakeDiagStalled(jLastProgressMs_, now, BRAKE_DIAG_DUMP_STALL_MS)) endJournal(false, "stall");
            return;
        }
        Serial.write(reinterpret_cast<const uint8_t*>(line), (size_t)n);
        jBegun_ = true;
        jLastProgressMs_ = now;
    }
    int reads = 0;
    for (int i = 0; i < BRAKE_DIAG_DUMP_LINES_PER_LOOP; ++i) {
        // Assemble the next complete line (it may span stream reads); a complete line that did not
        // fit the TX buffer last time is still in jAcc_ (jAccReady_).
        bool ready = jAccReady_;
        while (!ready) {
            if (jChunkPos_ >= jChunkLen_) {
                if (jEof_) break;
                if (reads >= BRAKE_DIAG_JOURNAL_READS_PER_LOOP || !jStream_) break;
                ++reads;
                const size_t r = jStream_->read(reinterpret_cast<uint8_t*>(jChunk_), sizeof(jChunk_));
                if (r == EventJournal::Stream::TRY_AGAIN) break;   // a flush holds the file: next loop
                if (r == 0) {
                    jEof_ = true;
                    ready = jAccLen_ > 0;   // a last line without a newline
                    break;
                }
                jChunkLen_ = r;
                jChunkPos_ = 0;
            }
            ready = brakeJournalTake(jChunk_, jChunkLen_, jChunkPos_, jAcc_, sizeof(jAcc_), jAccLen_, jAccTrunc_);
        }
        jAccReady_ = ready;
        if (!ready) {
            if (jEof_ && jChunkPos_ >= jChunkLen_) {
                endJournal(true, nullptr);
                return;
            }
            break;   // more next loop
        }
        const int n = brakeJournalLine(line, sizeof(line), jAcc_, jAccLen_);
        if (n <= 0) { endJournal(false, "format"); return; }
        if (!brakeDiagFits(Serial.availableForWrite(), (size_t)n, BRAKE_DIAG_TX_RESERVE)) break;   // line kept in jAcc_
        Serial.write(reinterpret_cast<const uint8_t*>(line), (size_t)n);
        jLines_++;
        if (jAccTrunc_) jTrunc_++;
        jAccLen_ = 0;
        jAccTrunc_ = false;
        jAccReady_ = false;
        jLastProgressMs_ = now;
    }
    if (journaling_ && brakeDiagStalled(jLastProgressMs_, now, BRAKE_DIAG_DUMP_STALL_MS)) {
        endJournal(false, "stall");
    }
}

// ---------------------------------------------------------------------------
// Status / help
// ---------------------------------------------------------------------------

void BrakeDiag::printStatus() {
    const float kmh = speed_.getSpeedMs() * 3.6f;
    Serial.printf("I,brake_status,valid=%d,ch=%u,mv=%ld,pk=%ld,sat=%d,rec=%s,n=%u,seq=%lu,target=%.0f,pos=%.1f,"
                  "drive=%d,in5=%d,src=%s,test=%d,test_left=%lu,gear_chg=%d,speed=%.1f,speedValid=%d,"
                  "travel_ms=%u,hold_pwm=%u,fw=%s\n",
                  sense_.isValid() ? 1 : 0, (unsigned)sense_.channel(), (long)sense_.lastMv(), (long)statusPeak_,
                  sense_.saturated() ? 1 : 0, recStateToken(sense_.recState()),
                  (unsigned)BrakeCurrentSense::traceCount(), (unsigned long)BrakeCurrentSense::traceSeq(),
                  (double)vc_.getBrakeTargetPct(), (double)vc_.getBrakePositionPct(), (int)vc_.getBrakeDrive(),
                  vc_.isBrakeReleased() ? 1 : 0, sourceToken(vc_.getInputSource()), vc_.isBrakeTestActive() ? 1 : 0,
                  (unsigned long)vc_.getBrakeTestMsLeft(), vc_.getTransmission().isGearChangeActive() ? 1 : 0,
                  (double)kmh, speed_.isValid() ? 1 : 0, (unsigned)vc_.getBrakeTravelMs(),
                  (unsigned)vc_.getBrakeHoldPwm(), FIRMWARE_VERSION);
    statusPeak_ = -1;
}

void BrakeDiag::printHelp() {
    Serial.println("I,brake_help,brake status|brake stream [s] [every=n]|brake stream off|brake rec arm|"
                   "brake rec stop|brake rec dump|brake test <duty -100..100> <ms 100..4000>|brake test 0|"
                   "brake abort|brake set <0..100>|brake stop|brake boot|brake journal [<n 1..500>]");
}
