## ADDED Requirements
### Requirement: USB Brake Bench Console
From stage 1 (firmware 1.6.10) the firmware SHALL accept brake bench commands on the USB-CDC
`Serial` console (never UART0 or UART2), through the same line reader as the USB steering
diagnostics console: every line whose first word is `brake` SHALL be handled by the brake console,
every other line by the steering console. Lines SHALL be accepted with CR, LF or CRLF endings,
case-insensitively. The commands SHALL be `brake status`, `brake stream [<s>] [every=<n>]`,
`brake stream off`, `brake rec arm`, `brake rec stop`, `brake rec dump`,
`brake test <duty> <ms>`, `brake test 0`, `brake abort`, `brake set <pct>`, `brake stop`,
`brake boot`, `brake journal [<n>]` and `brake help`. Output SHALL be machine-readable with fixed prefixes: `OK <cmd>[,key=value…]`,
`E,<cmd>,<reason>`, `I,brake_status,…`, `I,brake_test,end,…`, `B,<t_ms>,<drive>,<ch>,<mv>`,
`I,brake_stream,end,…`, `I,brake_boot,…`, the trace dump framed by `I,brake_trace,begin,…` and
`I,brake_trace,end,…` (or `E,brake_trace,aborted,reason=…`), and the journal dump framed by
`I,brake_journal,begin,…` and `I,brake_journal,end,…` (or `E,brake_journal,aborted,reason=…`). The console SHALL never block the
main loop: stream and dump lines (trace and journal) SHALL be written as whole lines only when the USB transmit buffer
has room for them plus a reserve for other writers; stream lines that do not fit SHALL be dropped
and counted, and the dump SHALL continue in a later loop iteration.

#### Scenario: Status line
- **WHEN** `brake status` is received
- **THEN** one `I,brake_status` line SHALL report the current-sense validity, the selected mux
  channel, the latest kept mV, the highest kept mV since the previous status, the saturation flag,
  the recorder state, sample count and trace sequence, the brake target %, the position estimate
  %, the drive in force, the raw In5 state, the input source, whether a test stroke runs and its
  time left, whether a gear change runs, the speed and its validity, `travel_ms`, `hold_pwm` and
  the firmware version

#### Scenario: Live stream ends by itself
- **WHEN** `brake stream <s>` is received with `<s>` within 1…`BRAKE_DIAG_STREAM_MAX_S` (60 s)
  and `every=<n>` within 1…`BRAKE_DIAG_STREAM_EVERY_MAX` (50)
- **THEN** one `B,<t_ms>,<drive>,<ch>,<mv>` line SHALL be written for every `<n>`-th sampling tick
  taken after the command, with `t_ms` from the stream start and `mv` −1 for no kept sample
- **AND** the stream SHALL end by itself after `<s>` seconds, on `brake stream off` or on
  `brake stop`, with one `I,brake_stream,end,reason=…,lines=<n>,drop=<n>` line

#### Scenario: Recorder and trace dump
- **WHEN** `brake rec arm` or `brake rec stop` is received
- **THEN** the stroke recorder SHALL be armed or stopped exactly as by the web commands
  `brake_rec_arm` / `brake_rec_stop` (accepted from any input source)
- **WHEN** `brake rec dump` is received and a trace is ready
- **THEN** the firmware SHALL write `I,brake_trace,begin,n=<rows>,seq=<seq>`, then the same CSV text
  as `GET /api/brake/trace` (the same `#` header lines, the column line `t_ms,drive,ch,mv,in5,sat`
  and one row per sample, produced by the same formatting code), then
  `I,brake_trace,end,rows=<n>,seq=<seq>`
- **AND** the dump SHALL end with `E,brake_trace,aborted,reason=…` when the recorder is armed again
  meanwhile, on `brake stop`, or when no line could be written for `BRAKE_DIAG_DUMP_STALL_MS`
  (5 s)
- **AND** without a ready trace the reply SHALL be `E,brake_rec_dump,no_trace`

#### Scenario: USB test stroke
- **WHEN** `brake test <duty> <ms>` is received with a duty of −100…100 % (non-zero, positive =
  extend) and a time of `BRAKE_TEST_MS_MIN`–`BRAKE_TEST_MS_MAX` (100–4000 ms)
- **AND** the input source is not MAVLINK, no gear change is active, and the trusted speed does not
  exceed `BRAKE_DIAG_MAX_SPEED_KMH` (0.5 km/h)
- **THEN** the same bench test stroke as the web `brake_test` SHALL run (recorder armed, the drive
  `round(duty × 255 / 100)` for that time, the brake control bypassed, the estimate 100 %
  afterwards), with the reply `OK brake_test,duty=…,drive=…,ms=…`
- **AND** when it ends for any reason one `I,brake_test,end,reason=<why>,ran_ms=<n>,rec=…,n=…` line
  SHALL be written

#### Scenario: USB test stroke refused or aborted
- **WHEN** `brake test` or `brake set` arrives while the input source is MAVLINK, during a gear
  change, or above `BRAKE_DIAG_MAX_SPEED_KMH`
- **THEN** it SHALL be refused with `E,<cmd>,mavlink`, `E,<cmd>,gear` or `E,<cmd>,speed` and the
  actuator SHALL NOT be commanded
- **AND** a running USB test stroke SHALL be aborted by an input-source change, fail-safe entry, a
  web `set_brake`, a `brake set`, `brake abort`, `brake test 0`, `brake stop`, and by the trusted
  speed exceeding `BRAKE_DIAG_MAX_SPEED_KMH`

#### Scenario: Normal brake target from USB
- **WHEN** `brake set <pct>` is received with 0…100 and the gating above passes
- **THEN** a running test stroke SHALL be aborted and the brake target SHALL be set through the
  same `applyBrake()` path as the web brake slider, so the normal brake control (including the
  retract time bound) drives the actuator
- **AND** in the FAILSAFE input source the target SHALL stay in force (fail-safe stops the brake
  only once, on entry), until a web or MAVLink brake command, another `brake set` or `brake stop`

#### Scenario: Stop
- **WHEN** `brake stop` is received
- **THEN** a running test stroke SHALL be aborted, the stream and the dump ended, and the brake
  target set to 0 only when the target in force is still the one the USB console set and the
  input source is not MAVLINK; the reply SHALL be `OK brake_stop,released=0|1,target=<pct>`
- **AND** `brake stop` and `brake abort` SHALL never be refused for speed, source or gear

#### Scenario: Reset reason over USB
- **WHEN** `brake boot` is received (accepted from any input source, never gated)
- **THEN** one line `I,brake_boot,boot=<n>,reset=<R>,uptime_ms=<n>,heap=<n>,heap_min=<n>,replay=0|1,
  replay_n=<n>,replay_lost=<n>,replay_from=<boot>,jfs=0|1,fw=<version>` SHALL report the journal's
  boot counter, the reset reason of this boot under the same name the journal's `# boot=` header
  uses (POWERON, EXT, SW, PANIC, INT_WDT, TASK_WDT, WDT, DEEPSLEEP, BROWNOUT, SDIO, USB, JTAG,
  UNKNOWN), the uptime, the free and the minimum free heap, whether the previous boot's RTC ring
  was replayed (with the replayed and lost line counts and the boot number that wrote it), and the
  journal flash-write setting
- **AND** the command SHALL change nothing

#### Scenario: Event journal over USB
- **WHEN** `brake journal` is received, or `brake journal <n>` with `<n>` within
  1…`BRAKE_DIAG_JOURNAL_TAIL_MAX` (500)
- **THEN** the reply SHALL be `OK brake_journal,tail=<n>` (0 = whole journal), then
  `I,brake_journal,begin,boot=<n>,tail=<n>,ram_lines=<n>,jfs=0|1`, then one `J,<line>` per journal
  line with the content of `GET /api/events/download` (whole journal) or `GET /api/events?tail=<n>`
  (the last `<n>` lines), read through the same journal stream, including the `#` header and label
  lines and the lines replayed from the previous boot, then
  `I,brake_journal,end,lines=<n>,trunc=<n>`
- **AND** the dump SHALL be paced like the trace dump (whole lines only when they fit with the
  reserve, at most `BRAKE_DIAG_DUMP_LINES_PER_LOOP` lines and `BRAKE_DIAG_JOURNAL_READS_PER_LOOP`
  stream reads per loop iteration) and SHALL end with `E,brake_journal,aborted,reason=stall|stop|
  superseded` when no line could be written for `BRAKE_DIAG_DUMP_STALL_MS`, on `brake stop`, or on
  a new `brake journal`
- **AND** the command SHALL be read-only: it SHALL NOT change the journal configuration (flash
  writes, clear) or its contents
