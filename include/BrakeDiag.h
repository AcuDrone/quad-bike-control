#ifndef BRAKE_DIAG_H
#define BRAKE_DIAG_H

#include <Arduino.h>
#include "Constants.h"
#include "BrakeCurrentSense.h"
#include "BrakeDiagLaw.h"
#include "EventJournal.h"
#include "SpeedSensor.h"
#include <memory>
#include "VehicleController.h"

/**
 * @brief USB brake bench console (change add-brake-current-contact-control, stage-1 addition
 * 2026-12-18, so the bench can be driven over USB without the board's WiFi). Host side:
 * tools/brake_diag.py.
 *
 * Shares the USB-CDC `Serial` line reader of the steering console (SteerDiag): every line whose
 * first word is `brake` is handed here, everything else stays with SteerDiag. Never UART0/UART2.
 * Polled from loop() after VehicleController::update(); never blocks: replies are single lines,
 * the stream and the trace dump write whole lines only when the USB TX ring buffer has room
 * (BRAKE_DIAG_TX_RESERVE bytes left for other writers), at most BRAKE_DIAG_DUMP_LINES_PER_LOOP
 * dump lines per loop.
 *
 * COMMANDS (one per line, case-insensitive, CR / LF / CRLF):
 *   brake | brake help          list the commands
 *   brake status                one I,brake_status line
 *   brake stream [<s>] [every=<n>]
 *                               B lines for <s> seconds (1…BRAKE_DIAG_STREAM_MAX_S, default
 *                               BRAKE_DIAG_STREAM_DEFAULT_S), one per <n> sampling ticks (10 ms);
 *                               ends by itself
 *   brake stream off            end the stream
 *   brake rec arm | stop        the stroke recorder (as the web brake_rec_arm / brake_rec_stop)
 *   brake rec dump              print the ready trace as the GET /api/brake/trace CSV
 *   brake test <duty> <ms>      bench test stroke, duty −100…100 % (+ = extend), ms
 *                               BRAKE_TEST_MS_MIN…MAX; `brake test 0` = abort
 *   brake abort                 abort a running test stroke (any one, web or USB)
 *   brake set <pct>             normal brake target 0…100 % through applyBrake() (as the web slider)
 *   brake stop | brake s        abort the test stroke, end the stream / dumps, and set the target
 *                               to 0 if the target in force is the one this console set
 *   brake boot                  one I,brake_boot line: boot counter, reset reason, uptime, heap,
 *                               RTC-ring replay (added 2026-12-18 after the bench USB incident)
 *   brake journal [<n>]         the event journal as text (as GET /api/events/download; with <n>
 *                               1…BRAKE_DIAG_JOURNAL_TAIL_MAX the last <n> lines, as
 *                               GET /api/events?tail=<n>), replayed previous-boot lines included.
 *                               Read-only: never changes the journal configuration.
 *
 * GATING (test and set): refused with E,<cmd>,mavlink while the input source is MAVLINK (the
 * autopilot owns the brake and would overwrite it every loop), E,<cmd>,gear during a gear change,
 * E,<cmd>,speed while the trusted speed exceeds BRAKE_DIAG_MAX_SPEED_KMH. WEB and FAILSAFE (a bare
 * bench: no MAVLink, no web client) are accepted. A running USB test stroke is aborted by any
 * input-source change, fail-safe entry and a web set_brake (all inside VehicleController, exactly
 * as for the web test stroke), and by speed appearing (here). `brake stop`, `brake abort`, the
 * recorder, status and stream are never gated.
 *
 * OUTPUT LINES (other firmware logs and the steering console's `K` keepalive may interleave —
 * the host keeps only lines with these prefixes):
 *   OK <cmd>[,key=value…]              accepted (brake_test, brake_set, brake_rec_arm, …)
 *   E,<cmd>,<reason>                   refused (unknown_cmd, bad_arg, range, missing_arg,
 *                                      mavlink, gear, speed, no_trace)
 *   I,brake_status,valid=0|1,ch=<0-2>,mv=<n|-1>,pk=<n|-1>,sat=0|1,rec=idle|armed|recording|ready,
 *       n=<samples>,seq=<trace seq>,target=<%>,pos=<%>,drive=<-255..255>,in5=0|1,src=<source>,
 *       test=0|1,test_left=<ms>,gear_chg=0|1,speed=<km/h>,speedValid=0|1,travel_ms=<n>,
 *       hold_pwm=<n>,fw=<version>          (pk = highest kept mV since the previous status)
 *   I,brake_test,end,reason=<why>,ran_ms=<n>,rec=<state>,n=<samples>
 *                                      a test stroke started here has ended (done, aborted,
 *                                      set_brake, source change, failsafe, speed, stop)
 *   B,<t_ms>,<drive>,<ch>,<mv>         stream sample (t_ms from the stream start, mv −1 = none);
 *                                      dropped (counted) when the TX buffer is full
 *   I,brake_stream,end,reason=time|off|stop|superseded,lines=<n>,drop=<n>
 *   I,brake_trace,begin,n=<rows>,seq=<seq>
 *       … the exact CSV of GET /api/brake/trace (`#` header lines, `t_ms,drive,ch,mv,in5,sat`,
 *       one row per sample) …
 *   I,brake_trace,end,rows=<n>,seq=<seq>  |  E,brake_trace,aborted,reason=rearmed|stall|stop
 *   I,brake_boot,boot=<n>,reset=<POWERON|EXT|SW|PANIC|INT_WDT|TASK_WDT|WDT|DEEPSLEEP|BROWNOUT|SDIO|
 *       USB|JTAG|UNKNOWN>,uptime_ms=<n>,heap=<n>,heap_min=<n>,replay=0|1,replay_n=<n>,
 *       replay_lost=<n>,replay_from=<boot>,jfs=0|1,fw=<version>
 *   OK brake_journal,tail=<n>          (tail=0 = whole journal)
 *   I,brake_journal,begin,boot=<n>,tail=<n>,ram_lines=<n>,jfs=0|1
 *   J,<journal line>                   one per journal line (`#` header / label lines included);
 *                                      a line longer than 127 B ends with `~`
 *   I,brake_journal,end,lines=<n>,trunc=<n>  |  E,brake_journal,aborted,reason=stall|stop|superseded
 *   The journal dump is paced like the trace dump: whole lines only when they fit the USB TX ring
 *   with the reserve, at most BRAKE_DIAG_DUMP_LINES_PER_LOOP lines and
 *   BRAKE_DIAG_JOURNAL_READS_PER_LOOP stream reads per loop, abandoned after
 *   BRAKE_DIAG_DUMP_STALL_MS without progress. Opening the journal stream copies the RAM lines
 *   (≤ JOURNAL_RAM_BUF_BYTES); journal files on LittleFS (only if flash writes were ever on) are
 *   read through the same EventJournal::Stream as the HTTP handlers.
 */
class BrakeDiag {
public:
    BrakeDiag(VehicleController& vc, BrakeCurrentSense& sense, const SpeedSensor& speed);

    /** @brief Handle one console line. @return true when it was a `brake …` line (consumed) */
    bool handleLine(const char* line);

    /** @brief Stream, dump pacing, test-stroke end report, speed abort — every loop() */
    void update();

    /** @brief A stream or a dump is writing lines (the steering console's keepalive pauses) */
    bool outputFlowing() const { return streaming_ || dumping_ || journaling_; }

private:
    VehicleController& vc_;
    BrakeCurrentSense& sense_;
    const SpeedSensor& speed_;

    uint32_t lastSeq_;          // last sampling tick seen
    int32_t statusPeak_;        // highest kept mV since the previous status (−1 = none)

    // Stream
    bool streaming_;
    uint32_t streamStartMs_;
    uint32_t streamEndMs_;
    uint32_t streamEvery_;
    uint32_t streamTicks_;
    uint32_t streamLines_;
    uint32_t streamDrop_;

    // Dump
    bool dumping_;
    uint32_t dumpSeq_;
    uint16_t dumpCount_;
    int32_t dumpHdr_;           // −2 = begin marker next, 0.. = header line, −1 = rows
    uint16_t dumpRow_;
    uint32_t dumpLastProgressMs_;
    BrakeTraceHeaderInfo dumpInfo_;

    // Journal dump
    bool journaling_;
    std::shared_ptr<EventJournal::Stream> jStream_;
    uint32_t jTail_;
    char jChunk_[256];          // last stream read
    size_t jChunkLen_;
    size_t jChunkPos_;
    char jAcc_[128];            // the journal line being assembled (no newline)
    size_t jAccLen_;
    bool jAccTrunc_;
    bool jAccReady_;            // jAcc_ holds a complete line not yet written (TX buffer was full)
    bool jEof_;
    bool jBegun_;               // begin line written
    uint32_t jLines_;
    uint32_t jTrunc_;
    uint32_t jLastProgressMs_;

    // Ownership
    bool usbTestOwned_;         // the running test stroke was started here
    bool usbTargetSet_;         // the target in force may be the one set here
    float usbTarget_;

    bool moving() const;
    const char* actuateRefusal() const;
    void printStatus();
    void printHelp();
    void startStream(uint32_t seconds, uint32_t every);
    void endStream(const char* reason);
    void serviceStream(const BrakeCurrentSense::TickSample& t);
    void startDump();
    void endDump(bool ok, const char* reason);
    void serviceDump(uint32_t now);
    void printBoot();
    void startJournal(uint32_t tail);
    void endJournal(bool ok, const char* reason);
    void serviceJournal(uint32_t now);
    void stopAll();
};

#endif // BRAKE_DIAG_H
