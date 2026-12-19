// BrakeDiagLaw.h — pure logic of the USB brake bench console (change
// add-brake-current-contact-control, stage 1 addition 2026-12-18): the `brake …` command-line
// parser, the stroke-trace CSV text shared by the web download (GET /api/brake/trace) and the
// console dump, and the stored-drive conversion. Added 2026-12-18 after the bench USB incident:
// `brake boot` (one line: boot counter, reset reason, uptime, heap, RTC replay) and
// `brake journal [<n>]` (the event journal as text, framed and paced) — the boot-line text and the
// journal line splitter / framing are here.
//
// NO Arduino / Constants.h dependency: compiled by the native unit tests (test/test_brake_diag).
// The Arduino side (include/BrakeDiag.h, src/WebPortal.cpp, src/BrakeCurrentSense.cpp) passes the
// constants in.
#pragma once

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

// ---------------------------------------------------------------------------
// Command parser
// ---------------------------------------------------------------------------

enum class BrakeDiagCmdType : uint8_t {
  NOT_BRAKE,   // the line's first word is not `brake` (the steering console handles it)
  INVALID,     // see BrakeDiagCmd::error
  HELP, STATUS,
  STREAM, STREAM_OFF,
  REC_ARM, REC_STOP, REC_DUMP,
  TEST, ABORT,
  SET, STOP,
  BOOT, JOURNAL,
};

struct BrakeDiagCmd {
  BrakeDiagCmdType type = BrakeDiagCmdType::NOT_BRAKE;
  int32_t duty = 0;          // test: −100…100 % (0 = abort)
  uint32_t ms = 0;           // test
  int32_t pct = 0;           // set: 0…100 %
  uint32_t streamS = 0;      // stream: seconds
  uint32_t every = 1;        // stream: one line per `every` samples
  uint32_t tail = 0;         // journal: last <tail> lines, 0 = the whole journal
  const char* name = "brake";   // reply token: brake_status, brake_test, …
  const char* error = nullptr;  // INVALID: unknown_cmd, bad_arg, range, missing_arg
};

struct BrakeDiagLimits {
  uint32_t testMsMin;        // BRAKE_TEST_MS_MIN
  uint32_t testMsMax;        // BRAKE_TEST_MS_MAX
  uint32_t streamMaxS;       // BRAKE_DIAG_STREAM_MAX_S
  uint32_t streamDefaultS;   // BRAKE_DIAG_STREAM_DEFAULT_S
  uint32_t everyMax;         // BRAKE_DIAG_STREAM_EVERY_MAX
  uint32_t journalTailMax;   // BRAKE_DIAG_JOURNAL_TAIL_MAX
};

static inline char brakeDiagLower(char c) { return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c; }
static inline bool brakeDiagSpace(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; }

static inline bool brakeDiagParseInt(const char* s, long& out) {
  if (!s || !*s) return false;
  char* end = nullptr;
  long v = strtol(s, &end, 10);
  if (end == s || *end != '\0') return false;
  out = v;
  return true;
}

static inline BrakeDiagCmd brakeDiagInvalid(const char* name, const char* why) {
  BrakeDiagCmd c;
  c.type = BrakeDiagCmdType::INVALID;
  c.name = name;
  c.error = why;
  return c;
}

/**
 * @brief Parse one console line (case-insensitive, surrounding whitespace / CR / LF ignored).
 * Lines whose first word is not `brake` return NOT_BRAKE (left to the steering console).
 *   brake | brake help | brake ?          brake status
 *   brake stream [<s>] [every=<n>]        brake stream off
 *   brake rec arm | stop | dump
 *   brake test <duty %> <ms>              (duty −100…100, 0 = abort; + = extend)
 *   brake abort                           brake set <0…100>            brake stop
 *   brake boot                            brake journal [<n>]          (read-only)
 */
static inline BrakeDiagCmd brakeDiagParse(const char* line, const BrakeDiagLimits& lim) {
  char buf[128];
  size_t n = 0;
  for (const char* p = line; p && *p && n < sizeof(buf) - 1; ++p) buf[n++] = brakeDiagLower(*p);
  buf[n] = '\0';

  char* tok[8];
  int nt = 0;
  char* p = buf;
  while (*p && nt < 8) {
    while (*p && brakeDiagSpace(*p)) *p++ = '\0';
    if (!*p) break;
    tok[nt++] = p;
    while (*p && !brakeDiagSpace(*p)) ++p;
  }
  BrakeDiagCmd c;
  if (nt == 0 || strcmp(tok[0], "brake") != 0) return c;   // NOT_BRAKE
  if (*p) return brakeDiagInvalid("brake", "bad_arg");      // too many tokens

  if (nt == 1 || strcmp(tok[1], "help") == 0 || strcmp(tok[1], "?") == 0) {
    c.type = BrakeDiagCmdType::HELP;
    c.name = "brake_help";
    return c;
  }
  const char* sub = tok[1];

  if (strcmp(sub, "status") == 0) {
    if (nt != 2) return brakeDiagInvalid("brake_status", "bad_arg");
    c.type = BrakeDiagCmdType::STATUS;
    c.name = "brake_status";
    return c;
  }

  if (strcmp(sub, "stream") == 0) {
    c.name = "brake_stream";
    if (nt == 3 && strcmp(tok[2], "off") == 0) { c.type = BrakeDiagCmdType::STREAM_OFF; return c; }
    c.streamS = lim.streamDefaultS;
    c.every = 1;
    bool secondsSeen = false;
    for (int i = 2; i < nt; ++i) {
      char* eq = strchr(tok[i], '=');
      long v;
      if (eq) {
        *eq = '\0';
        if (strcmp(tok[i], "every") != 0) return brakeDiagInvalid("brake_stream", "bad_arg");
        if (!brakeDiagParseInt(eq + 1, v)) return brakeDiagInvalid("brake_stream", "bad_arg");
        if (v < 1 || (uint32_t)v > lim.everyMax) return brakeDiagInvalid("brake_stream", "range");
        c.every = (uint32_t)v;
      } else {
        if (secondsSeen || !brakeDiagParseInt(tok[i], v)) return brakeDiagInvalid("brake_stream", "bad_arg");
        if (v < 1 || (uint32_t)v > lim.streamMaxS) return brakeDiagInvalid("brake_stream", "range");
        c.streamS = (uint32_t)v;
        secondsSeen = true;
      }
    }
    c.type = BrakeDiagCmdType::STREAM;
    return c;
  }

  if (strcmp(sub, "rec") == 0) {
    if (nt != 3) return brakeDiagInvalid("brake_rec", "missing_arg");
    if (strcmp(tok[2], "arm") == 0) { c.type = BrakeDiagCmdType::REC_ARM; c.name = "brake_rec_arm"; return c; }
    if (strcmp(tok[2], "stop") == 0) { c.type = BrakeDiagCmdType::REC_STOP; c.name = "brake_rec_stop"; return c; }
    if (strcmp(tok[2], "dump") == 0) { c.type = BrakeDiagCmdType::REC_DUMP; c.name = "brake_rec_dump"; return c; }
    return brakeDiagInvalid("brake_rec", "bad_arg");
  }

  if (strcmp(sub, "test") == 0) {
    c.name = "brake_test";
    long d, ms = 0;
    if (nt < 3) return brakeDiagInvalid("brake_test", "missing_arg");
    if (!brakeDiagParseInt(tok[2], d)) return brakeDiagInvalid("brake_test", "bad_arg");
    if (d == 0 && nt == 3) {   // `brake test 0` = abort, like the web brake_test duty 0
      c.type = BrakeDiagCmdType::ABORT;
      return c;
    }
    if (nt != 4) return brakeDiagInvalid("brake_test", "missing_arg");
    if (!brakeDiagParseInt(tok[3], ms)) return brakeDiagInvalid("brake_test", "bad_arg");
    if (d == 0) { c.type = BrakeDiagCmdType::ABORT; return c; }
    if (d < -100 || d > 100 || ms < (long)lim.testMsMin || ms > (long)lim.testMsMax) {
      return brakeDiagInvalid("brake_test", "range");
    }
    c.duty = (int32_t)d;
    c.ms = (uint32_t)ms;
    c.type = BrakeDiagCmdType::TEST;
    return c;
  }

  if (strcmp(sub, "abort") == 0) {
    if (nt != 2) return brakeDiagInvalid("brake_test", "bad_arg");
    c.type = BrakeDiagCmdType::ABORT;
    c.name = "brake_test";
    return c;
  }

  if (strcmp(sub, "set") == 0) {
    c.name = "brake_set";
    if (nt != 3) return brakeDiagInvalid("brake_set", "missing_arg");
    long v;
    if (!brakeDiagParseInt(tok[2], v)) return brakeDiagInvalid("brake_set", "bad_arg");
    if (v < 0 || v > 100) return brakeDiagInvalid("brake_set", "range");
    c.pct = (int32_t)v;
    c.type = BrakeDiagCmdType::SET;
    return c;
  }

  if (strcmp(sub, "stop") == 0 || strcmp(sub, "s") == 0) {
    if (nt != 2) return brakeDiagInvalid("brake_stop", "bad_arg");
    c.type = BrakeDiagCmdType::STOP;
    c.name = "brake_stop";
    return c;
  }

  if (strcmp(sub, "boot") == 0) {
    if (nt != 2) return brakeDiagInvalid("brake_boot", "bad_arg");
    c.type = BrakeDiagCmdType::BOOT;
    c.name = "brake_boot";
    return c;
  }

  if (strcmp(sub, "journal") == 0) {
    c.name = "brake_journal";
    if (nt > 3) return brakeDiagInvalid("brake_journal", "bad_arg");
    c.tail = 0;
    if (nt == 3) {
      long v;
      if (!brakeDiagParseInt(tok[2], v)) return brakeDiagInvalid("brake_journal", "bad_arg");
      if (v < 1 || (uint32_t)v > lim.journalTailMax) return brakeDiagInvalid("brake_journal", "range");
      c.tail = (uint32_t)v;
    }
    c.type = BrakeDiagCmdType::JOURNAL;
    return c;
  }

  return brakeDiagInvalid("brake", "unknown_cmd");
}

/** @brief Test-stroke duty % → BTS7960 drive −255…255 (same rounding as the web brake_test) */
static inline int16_t brakeTestDutyToDrive(int32_t dutyPct) {
  return (int16_t)lroundf((float)dutyPct * 255.0f / 100.0f);
}

// ---------------------------------------------------------------------------
// Stroke trace CSV text (one source for GET /api/brake/trace and `brake rec dump`)
// ---------------------------------------------------------------------------

/** @brief Stored drive (−127…127) back to the −255…255 scale (exact at 0 and ±full) */
static inline int16_t brakeTraceDriveToRaw(int8_t d) {
  const int32_t v = d;
  return (int16_t)((v >= 0) ? ((v * 255 + 63) / 127) : -(((-v) * 255 + 63) / 127));
}

struct BrakeTraceHeaderInfo {
  const char* firmware;
  const char* board;
  uint32_t uptimeMs;
  uint32_t recStartUptimeMs;
  uint16_t samples;
  int sampleMs;
  uint16_t travelMs;
  uint8_t holdPwm;
  int mvPerA;
  int satMv;
};

/**
 * @brief Line i (0-based) of the CSV header block, newline included. Every line is shorter than
 * 200 B, so it fits the USB-CDC TX ring buffer (256 B) as one whole write. Returns the length
 * (truncated to cap − 1), 0 when i is past the last line (the column header `t_ms,…` is the last).
 */
static inline int brakeTraceHeaderLine(int i, char* buf, size_t cap, const BrakeTraceHeaderInfo& h) {
  if (!buf || cap == 0) return 0;
  int n = 0;
  switch (i) {
    case 0: n = snprintf(buf, cap, "# brake stroke trace, firmware %s, board %s\n", h.firmware, h.board); break;
    case 1: n = snprintf(buf, cap, "# uptime_ms=%lu rec_start_uptime_ms=%lu samples=%u sample_ms=%d\n",
                         (unsigned long)h.uptimeMs, (unsigned long)h.recStartUptimeMs, (unsigned)h.samples,
                         h.sampleMs); break;
    case 2: n = snprintf(buf, cap, "# travel_ms=%u hold_pwm=%u (0-255 scale)\n", (unsigned)h.travelMs,
                         (unsigned)h.holdPwm); break;
    case 3: n = snprintf(buf, cap, "# is_mv_per_a=%d (nominal: 10 kOhm IS resistor, kILIS 8500 - amps are an estimate)\n",
                         h.mvPerA); break;
    case 4: n = snprintf(buf, cap, "# drive: -255..255, + = extend (stored with 7 bits, exact at 0 and +-255)\n"); break;
    case 5: n = snprintf(buf, cap, "# ch: mux channel 1 = X7 L_IS (retract), 2 = X7 R_IS (extend)\n"); break;
    case 6: n = snprintf(buf, cap, "# mv: ADC node mV, -1 = sample discarded after a channel switch or sense unavailable\n"); break;
    case 7: n = snprintf(buf, cap, "# in5: raw In5 released sensor; sat: mv >= %d\n", h.satMv); break;
    case 8: n = snprintf(buf, cap, "t_ms,drive,ch,mv,in5,sat\n"); break;
    default: return 0;
  }
  if (n < 0) return 0;
  return (size_t)n < cap ? n : (int)cap - 1;
}

/** @brief One CSV data row `t_ms,drive,ch,mv,in5,sat\n` (mv −1 = none); returns the length */
static inline int brakeTraceRowLine(char* buf, size_t cap, uint16_t tMs, int16_t driveRaw, bool ch2, int mv,
                                    bool in5, bool sat) {
  if (!buf || cap == 0) return 0;
  const int n = snprintf(buf, cap, "%u,%d,%d,%d,%d,%d\n", (unsigned)tMs, (int)driveRaw, ch2 ? 2 : 1, mv,
                         in5 ? 1 : 0, sat ? 1 : 0);
  if (n < 0) return 0;
  return (size_t)n < cap ? n : (int)cap - 1;
}

// ---------------------------------------------------------------------------
// Console output pacing
// ---------------------------------------------------------------------------

/**
 * @brief A console line of len bytes may be written now without blocking: the USB TX ring buffer
 * has room for it plus `reserve` bytes left for other writers (whole lines only, never a part).
 */
static inline bool brakeDiagFits(int availableForWrite, size_t len, size_t reserve) {
  return availableForWrite >= 0 && (size_t)availableForWrite >= len + reserve;
}

/** @brief A paced output (dump) made no progress for stallMs: give up (host not reading) */
static inline bool brakeDiagStalled(uint32_t lastProgressMs, uint32_t now, uint32_t stallMs) {
  return (uint32_t)(now - lastProgressMs) >= stallMs;
}

// ---------------------------------------------------------------------------
// `brake boot` line and `brake journal` text (added 2026-12-18 after the bench USB incident)
// ---------------------------------------------------------------------------

struct BrakeBootInfo {
  uint32_t boot;             // NVS boot counter (EventJournal::bootNumber())
  const char* reset;         // reset reason of this boot, as the journal names it (POWERON, PANIC, …)
  uint32_t uptimeMs;
  uint32_t heap;             // free heap now
  uint32_t heapMin;          // minimum free heap since boot
  bool replay;               // the previous boot's RTC ring was kept (reset not power-on, ring valid)
  uint32_t replayLines;      // lines replayed from it into this boot's journal
  uint32_t replayLost;       // lines of it that could not be replayed (overwritten / corrupt)
  uint32_t replayFromBoot;   // boot number that wrote them (0 = none)
  bool journalFs;            // journal flash writes on
  const char* firmware;
};

/**
 * @brief `I,brake_boot,boot=<n>,reset=<R>,uptime_ms=<n>,heap=<n>,heap_min=<n>,replay=0|1,
 * replay_n=<n>,replay_lost=<n>,replay_from=<boot>,jfs=0|1,fw=<v>\n`; returns the length.
 */
static inline int brakeBootLine(char* buf, size_t cap, const BrakeBootInfo& b) {
  if (!buf || cap == 0) return 0;
  const int n = snprintf(buf, cap,
                         "I,brake_boot,boot=%lu,reset=%s,uptime_ms=%lu,heap=%lu,heap_min=%lu,replay=%d,"
                         "replay_n=%lu,replay_lost=%lu,replay_from=%lu,jfs=%d,fw=%s\n",
                         (unsigned long)b.boot, b.reset ? b.reset : "UNKNOWN", (unsigned long)b.uptimeMs,
                         (unsigned long)b.heap, (unsigned long)b.heapMin, b.replay ? 1 : 0,
                         (unsigned long)b.replayLines, (unsigned long)b.replayLost,
                         (unsigned long)b.replayFromBoot, b.journalFs ? 1 : 0, b.firmware ? b.firmware : "?");
  if (n < 0) return 0;
  return (size_t)n < cap ? n : (int)cap - 1;
}

/**
 * @brief Journal line splitter: consume journal text from src[pos..n) into acc (accLen bytes so far,
 * no newline kept, CR dropped) until a newline. Returns true when acc holds one complete, non-empty
 * line (the caller writes it and sets accLen = 0). A line longer than cap − 1 keeps its first
 * cap − 2 bytes followed by `~` (the journal's own overflow mark) and sets `truncated`. A partial
 * line stays in acc across calls (the next chunk continues it). Empty lines are skipped.
 */
static inline bool brakeJournalTake(const char* src, size_t n, size_t& pos, char* acc, size_t cap,
                                    size_t& accLen, bool& truncated) {
  if (!src || !acc || cap < 3) { pos = n; return false; }
  while (pos < n) {
    const char ch = src[pos++];
    if (ch == '\n') {
      if (accLen > 0) return true;
      continue;
    }
    if (ch == '\r') continue;
    if (accLen < cap - 1) {
      acc[accLen++] = ch;
    } else {
      acc[cap - 2] = '~';
      truncated = true;
    }
  }
  return false;
}

/** @brief One console line `J,<journal line>\n` from acc[0..accLen); returns the length */
static inline int brakeJournalLine(char* buf, size_t cap, const char* acc, size_t accLen) {
  if (!buf || cap == 0) return 0;
  const int n = snprintf(buf, cap, "J,%.*s\n", (int)accLen, acc ? acc : "");
  if (n < 0) return 0;
  return (size_t)n < cap ? n : (int)cap - 1;
}
