## 0. Preconditions
- [x] 0.0 Owner revision 2026-12-18 applied: the pre-take-up never touches the pads (timed to
  learned contact − margin); contact learned only in brake applications and a boot probe; no
  pre-take-up without a learned point.
- [x] 0.0a Owner answers 2026-12-18 applied: probe gate (a); fallback keeps stick dosing; heat cap
  50 % / 5 s as starting values; full drive from standby; deadband kept; slow approach and
  pre-take-up current watch struck; retract time limit moved to stage 1; IS resistor "103"
  expected.
- [x] 0.0b Owner facts 2026-12-18 applied: In5 broken from the factory; zero point found by the
  retract current (internal limit switch); overrun covered by the margin.
- [x] 0.0c Owner decision 2026-12-19 applied: `pwm_max` default 60 % (was 100), fixed without
  vehicle measurements; approach to contact still at full drive; weaker braking accepted as a
  risk and checked in §10.4 / §10.7 / §10.11 (proposal decision 21, design D13 / R23).
- [x] 0.0d Owner decision 2026-12-19 applied: `pwm_min` default 30 % (was 20 %), because at 20 %
  duty the free rod practically does not move (duty sweep, design Context); the stick maps to
  30–60 % by default; the risk that 30 % is too strong for a light brake or does not hold the
  pads is checked in §10.4 (proposal decision 22, design D13).
- [ ] 0.1 Proposal approved by the owner. Open: design Q2 (no usable rise at contact or no clean
  collapse at the internal limit) and Q8 (accept / strike D22); both are decided after §4.
- [ ] 0.2 Hardware check on the quad: visually read the IS resistor marking on the fitted IBT-2;
  "103" (10 kΩ) is expected. If the marking is anything else, report it to the owner before the
  stage-1 bench (§4). With the board powered and the firmware not touching `0x1C`,
  confirm with a meter that U2 IO2 / IO5 / IO6 / IO7 reach CD4051 pins 6 / 11 / 10 / 9 (INH / A /
  B / C), all pulled up to 3V3 (design D3; read from `Control_v0.PDF` p. 2, not yet measured).
  - Not done. The free-rod bench used a separate IBT-2 on a bare board; it says nothing about the
    quad's IS resistor marking (the readings fit a working sense chain on that module only).
- [x] 0.3 Versions still free: `git grep -n '1\.6\.1[01]' master aztec` gives no hits, and the
  pending `add-tca9554-relay-board-detection` still holds 1.6.9. Otherwise take the next two free
  numbers and update proposal / design D16 / tasks.
  (Checked 2026-12-18 before coding: no hits on `master`, `aztec` or `tca9554-relay-board`. The
  TCA9554 change is no longer pending — it is committed on `master` as 1.6.9 (1ca71c0) and merged
  into `aztec` (567a493) — so 1.6.10 / 1.6.11 stay; no renumbering needed.)
- [x] 0.4 Work on `master` only; `aztec` per §9. (Stage 1 done in the `master` working tree only,
  uncommitted; `aztec` and the other worktrees untouched.)
- [ ] 0.5 In5 state check on 1.6.6, before any flash: on the web brake card read the "Endstop" line
  with the rod fully retracted, then during and after a full apply from the slider. Record
  whether In5 is stuck not asserted ("no" always), stuck asserted ("released" always) or works.
  Also listen whether the actuator stays commanded after a release (stuck not asserted: −255 held
  into the open internal switch). Write the result into design Context.
  - Not done. On the bench board nothing is wired to In5 (reads not asserted); the quad's In5
    state is still unknown.

## Stage 1 — current sense, display, recorder, retract time limit (firmware 1.6.10; brake behaviour unchanged except the retract time limit)

## 1. Firmware (`master`)
- [x] 1.1 `include/Constants.h`:
  - rename `PCA9557_ADDR_MUX_RESERVED` → `PCA9557_ADDR_IS_MUX` (0x1C), with the bit map comment
    INH IO2 / A IO5 / B IO6 / C IO7, IO0/1/3/4 NC, R3–R6 pull-ups;
  - `IS_MUX_BIT_INH` / `_A` / `_B` / `_C`, `IS_MUX_CH_BRAKE_RETRACT` 1 (X7 L_IS),
    `IS_MUX_CH_BRAKE_EXTEND` 2 (X7 R_IS);
  - `BRAKE_IS_SAMPLE_MS` 10, `BRAKE_IS_ADC_AVG` 4, `BRAKE_IS_SETTLE_SAMPLES` 1,
    `BRAKE_IS_RECOVER_MS` 1000, `BRAKE_IS_SAT_MV` 3000, `BRAKE_IS_MV_PER_A` 476 (nominal,
    display only);
  - `BRAKE_TRACE_SAMPLES` 800, `BRAKE_TEST_MS_MIN` / `_MAX` 100 / 4000;
  - `BRAKE_RETRACT_LIMIT_FACTOR` 2;
  - update the `PIN_ADC_IS_MUX` comment ("sampled since 1.6.10") and the I2C2 bus map comment;
  - `FIRMWARE_VERSION` "1.6.10".
- [x] 1.2 New `BrakeCurrentSense` (`include/BrakeCurrentSense.h`, `src/BrakeCurrentSense.cpp`):
  - `PCA9557Expander(Wire1, PCA9557_ADDR_IS_MUX)`;
  - `begin()`: output `0x04` first, then config `0x00`, read back both; ADC attach +
    `ADC_11db` (throwaway `analogRead()` first, as GPIO9);
  - `update(nowMs, drive)` selects the channel only on a direction change (write + read-back),
    samples every 10 ms (4 × `analogReadMilliVolts`), and discards one sample after each switch;
  - getters: `isValid()`, `lastMv()`, `peakMvAndReset()`, `channel()`, `saturated()`;
  - fault: invalid, retry every 1000 ms after `I2cBusRecovery::recover("ismux", err)`, journal
    `I2C W ismux_fail addr=0x1C err=` / `I2C I ismux_ok` (design D3).
  - Note (implementation): the configuration read-back needed a read of register 0x03, which
    `PCA9557Expander` did not expose; a one-line `readConfigRegister()` accessor over its existing
    `readRegister()` was added (no new register code). `ismux_fail` is journaled once per fault
    episode (failed boot configuration, or the valid → invalid edge); failed retries are console
    only. `ismux_ok` carries `addr=0x1C`. `peakMvAndReset()` returns the latest sample when no new
    one arrived since the previous frame; `lastMv()` is −1 before the first sample.
- [x] 1.3 `src/main.cpp`: construct on `Wire1`, `begin()` after the opto-input expander, boot
  log line. `VehicleController` gets a reference and calls `update()` right before
  `updateBrakeControl()`, with the drive in force (a new `BTS7960Controller::lastSpeed()` override returning `currentSpeed_`; today only the `IMotorDriver` default returning 0 exists).
- [x] 1.4 Stroke recorder (design D20): static 800 × 6 B buffer, states idle / armed / recording /
  ready, trace sequence number; commands `brake_rec_arm` and `brake_rec_stop` (any input source;
  replies "Brake recording armed" / "Brake recording stopped (N samples)").
  - Note (implementation): the recorder lives in `BrakeCurrentSense` (static buffer, one sample per
    10 ms tick, also while the sense is invalid so the time base and drive column continue).
    `brake_rec_stop` on an armed recorder that never started returns it to idle (0 samples).
- [x] 1.5 Bench test stroke (design D20): `brake_test` (`duty` −100…100 %, `ms` 100–4000). Refused
  outside the WEB source ("Brake test needs web control"), during a gear change, or with out-of-range
  values. Arms + starts the recorder, drives the BTS7960 directly, bypasses `updateBrakeControl()`
  while running. Aborted by `set_brake`, a source change, fail-safe, or `brake_test` duty 0.
  Afterwards the estimate is 100 %. Replies "Brake test N % for M ms" / "Brake test aborted".
  - Note (implementation): the other refusals read "Brake test refused during a gear change" and
    "Brake test out of range (duty -100-100 %, 100-4000 ms)"; the time travels in a new
    `WebCommand::ms` field (JSON `"ms"`). `brake_test` with duty 0 always answers "Brake test
    aborted" (also when nothing runs). `set_brake` during a test answers "Brake test aborted" and
    then its usual "Brake set to N%". A new `brake_test` while one runs replaces it.
- [x] 1.6 `src/WebPortal.cpp`: `GET /api/brake/trace` → chunked `text/csv` attachment
  `<ssid>-brake-trace.csv`, `#` header lines, columns `t_ms,drive,ch,mv,in5,sat`; 409 when no
  trace is ready; ends early if the sequence changes. Registered before any broader route.
  - Note (implementation): the column set is kept exactly; a sample discarded after a channel
    switch (flag bit 3) or taken with the sense invalid is written with `mv` = −1, and the drive
    is restored from its 7-bit storage (exact at 0 and ±255, ±1 elsewhere). The `#` header also
    carries the board, the recording start uptime, the sample count and a column legend. No other
    route starts with `/api/brake`.
- [x] 1.7 Telemetry: `brake_is_mv` (int, −1 when invalid), `brake_is_pk` (peak since the last
  frame, −1 when invalid), `brake_is_ok` (bool), `brake_rec` (0–3) in `WebPortal::Telemetry`,
  `TelemetryManager`, `createTelemetryJSON()`. Capacity comment +4 slots (≈ 64 B, ≈ 75 B JSON,
  worst case ≈ 9.07 KB of 10240, size unchanged).
- [x] 1.8 `include/EventJournalLaw.h`: `JSrc::BRAKE` after `RTC`, before `COUNT`, token "BRAKE"
  (same position as on `aztec`). Stage-1 event: `retract_bound` (info, once per boot). The `ismux_*` lines stay on
  `I2C`.
  - Also: `test_event_journal` checks the token / position / line, and the web journal's source
    filter gained `BRAKE`. aztec's BRAKE `state` dedupe exemption is not brought to master.
- [x] 1.9 Retract time bound (design D15, owner decision 9), silent:
  - `include/BrakeLaw.h`: pure wrap-safe `brakeRetractTimedOut(startMs, nowMs, travelMs)` using
    `BRAKE_RETRACT_LIMIT_FACTOR` (literal mirrored with a `static_assert`);
  - `VehicleController::updateBrakeControl()`: record the start when a retraction toward target 0
    begins (restart on each new start); keep today's In5 path unchanged; if the bound passes
    first → `stop()` once, estimate 0, debug line, and `BRAKE I retract_bound ms=<n>` only the
    first time in the boot (never a warning); nothing driven until the next non-zero target;
  - the test-stroke end (estimate 100 %, then retract) runs under the same bound.
  - Note (implementation): the clock starts on the first loop that drives −255 toward target 0
    (move branch, or the In5 overrun); the In5 path ending the retraction clears it. A bound stop
    while the In5 overrun was running (In5 asserted late) is console-only, no journal line.

- [x] 1.10 USB brake bench console (design D23; added 2026-12-18 at the owner's request so the
  bench can be driven over USB; command set = implementer's proposal):
  - `include/BrakeDiagLaw.h` (pure): `brake …` parser, trace CSV header / row text, stored-drive
    conversion, pacing predicates; `GET /api/brake/trace` switched to the same text (the header
    legend split into one `#` line per column group, each line < 200 B);
  - `include/BrakeDiag.h`, `src/BrakeDiag.cpp`: status, stream, recorder arm / stop / dump, test
    stroke, abort, set, stop; gating MAVLINK / gear change / speed > 0.5 km/h; never blocks
    (whole lines only when they fit the USB TX ring buffer, dump ≤ 16 lines per loop, 5 s stall);
  - `SteerDiag` hands `brake` lines over and pauses its `K` keepalive while brake lines flow;
    `main.cpp` constructs it, wires it, polls it after `steerDiag.update()`, prints
    `I,brake_diag,ready,fw=…`;
  - `BrakeCurrentSense::lastTick()` (per-tick snapshot for the stream and the status peak);
  - `VehicleController`: `startBrakeTestUsb()` / `beginBrakeTest()` (shared with the web path),
    `setBrakeTargetUsb()`, `abortBrakeTest()`, getters for target / drive / test end;
  - `Constants.h` `BRAKE_DIAG_*`;
  - `tools/brake_diag.py`: status, stream, normal stroke, test stroke, cycles, analyze; every
    command ends by itself and sends `brake abort` + `brake stop` on exit and Ctrl-C;
  - `test/test_brake_diag` + `platformio.ini` (`test_filter`, header comment).
  - `include/Changelog.h` 1.6.10: one more line (uk + en), as for the steering console.
  - Note (bench 2026-12-18): opening the USB port resets the board on this Mac, so a whole bench
    sequence must run in one connection; the sampling ticks come every 10–22 ms (mean ≈ 12 ms),
    limited by the loop period.
  - Note (bench 2026-12-19, 20 cycles): ticks 10–23 ms apart, median 10, mean 11.9 ms.
- [x] 1.11 Reset reason + event journal over USB (design D23; added 2026-12-18 after the bench USB
  incident; implementer's proposal): read-only `brake boot` (`I,brake_boot,boot=…,reset=…,
  uptime_ms=…,heap=…,heap_min=…,replay=…,replay_n=…,replay_lost=…,replay_from=…,jfs=…,fw=…`) and
  `brake journal [<n 1..500>]` (`OK` + `I,brake_journal,begin,…` + `J,<line>`… +
  `I,brake_journal,end,lines=…,trunc=…`, paced like the trace dump):
  - `EventJournal::bootInfo()` (reset token, replay flag / counts / source boot, kept by `begin()`);
  - `BrakeDiagLaw.h`: parser (`boot`, `journal [n]`), `brakeBootLine()`, `brakeJournalTake()` line
    splitter, `brakeJournalLine()`; `test/test_brake_diag` +5 cases;
  - `BrakeDiag`: `printBoot()`, journal dump state machine (`outputFlowing()` includes it, `brake
    stop` ends it); `Constants.h` `BRAKE_DIAG_JOURNAL_TAIL_MAX` 500,
    `BRAKE_DIAG_JOURNAL_READS_PER_LOOP` 4;
  - `tools/brake_diag.py`: `boot` and `journal [--tail N] [--print]` subcommands,
    `BrakeConsole.boot()` / `.journal()`.

## 2. Web (`master`, stage 1)
- [x] 2.1 Tests → manual brake control:
  - line "Струм гальма: N мВ (≈ X.X А)" / "Brake current: N mV (≈ X.X A)" plus the peak, or
    "датчик недоступний" / "sensor unavailable" when `brake_is_ok` is false
    (implemented with the spec-delta wording: "Струм гальма: датчик струму недоступний" /
    "Brake current: current sensor unavailable");
  - button "Записати хід (8 с)" / "Record stroke (8 s)" with the state from `brake_rec`, and link
    "Завантажити CSV" / "Download CSV" (enabled when `brake_rec` = 3); while armed or recording
    the same button reads "… — скасувати / зупинити" / "… — cancel / stop" and sends
    `brake_rec_stop` (the only UI for the stop command);
  - test-stroke row: direction (Натиснути / Відпустити — Apply / Release), duty slider 10–100 %
    step 5 labelled "% ШІМ" / "% duty", time slider 0.1–4 s, button "Тест" / "Test" (disabled
    unless web control), reply line.
- [x] 2.2 Calibration → brake card: the same current line, read-only, under the endstop line (no
  new setting in stage 1).
- [x] 2.3 i18n uk + en for every new string; help text: the reading is node millivolts, amps are
  an estimate (nominal 10 kΩ / kILIS 8500), the record → download flow.

## 3. Tests, docs, release (stage 1)
- [x] 3.0 `test/test_brake_law`: retract-bound cases: not timed out just below 2 × `travel_ms`,
  timed out at it, scales with `travel_ms` (1000 / 1500 / 3000), wrap-safe across the `millis()`
  rollover.
- [x] 3.1 `pio run -e esp32-s3-devkitc-1`, `pio run -t buildfs`, `pio test -e native` green
  (existing suites plus 3.0; the U2 driver is hardware-bound, covered on the bench).
- [x] 3.2 `include/Changelog.h` 1.6.10 (uk + en): brake motor current on the page, stroke
  recording, test stroke; the brake motor is now switched off 2 × the travel time after each
  release instead of staying on (the In5 sensor is broken on the quad); brake behaviour otherwise
  unchanged; upload LittleFS
  (download the journal first).
- [x] 3.3 `GPIO_PINOUT_CUSTOM_BOARD_S3.md`: U2 bit map, channel table, "sampled since 1.6.10";
  `WEB_PORTAL_SETUP.md`: new lines, commands, `/api/brake/trace`, telemetry keys.
- [x] 3.4 Archive-ready gpio-expander / vehicle-systems / web-* stage-1 parts:
  `openspec validate add-brake-current-contact-control --strict`.
- [ ] 3.5 Commit on `master` when the owner asks; push from the main session.
  - Stage 1 committed on `master` on 2026-12-19 at the owner's request ("коміть"); push from the
    main session still pending.

## 4. Stage-1 bench — the gate for stage 2 (quad, wheels off the ground)
- [ ] 4.1 Flash 1.6.10 + LittleFS. Boot scan still shows 0x1A 0x1C + relay board; boot log shows
  U2 configured; `brake_is_ok` true; no `ismux_fail`. Disconnect U2's bus (or force a write
  error) → `ismux_fail`, sense invalid, the brake still works from the slider; reconnect →
  `ismux_ok`.
  - Bench 2026-12-19 (free rod, bare Control_v0 on USB, IBT-2 on a bench supply; design Context): 1.6.10 flashed on the bench board
    (not the quad). Sense valid in every status line, no `ismux_fail` in the journals. Missing: the
    quad, LittleFS / boot scan check on the quad, the forced U2 fault and recovery.
- [ ] 4.1a Retract time bound: full apply → release from the slider, several times. The rod reaches
  the internal limit every time (by eye / mark); the drive stops at the bound (stuck
  not-asserted In5) or after the 1 s overrun (stuck asserted), as found in 0.5; exactly one
  `BRAKE I retract_bound` per boot in the first case and none in the second; no warning; the next
  brake command works.
  - Bench 2026-12-19 (free rod, bare Control_v0 on USB, IBT-2 on a bench supply; design Context): the drive stopped at 2 × `travel_ms` =
    3000 ms, one `BRAKE I retract_bound ms=3000` per boot (boot retraction), no warning; every free
    retract reached the internal switch (current collapsed to 0 mV). Missing: slider apply /
    release on the quad with the brake fitted, the quad's In5 state (0.5), the next brake command
    there.
- [ ] 4.2 With the existing slider (0 → 100 → hold → 0): record a full stroke. The CSV shows
  inrush, a flat free-travel plateau, a clear rise at pad contact, the hold at 30/255, and the
  retract on CH1 into the internal limit.
  - Bench 2026-12-19 (free rod, bare Control_v0 on USB, IBT-2 on a bench supply; design Context): one normal stroke 0 → 100 → hold
    → 0 recorded: inrush (0.8–2.0 V), flat free-travel plateau (≈ 310–460 mV), the hold at 30/255
    reads 0 mV throughout, the retract on CH1 collapses to 0 mV at the internal limit. Missing:
    the rise at pad contact (no pads on the bench).
  - Bench 2026-12-19 afternoon (obstacle instead of pads, same bench; design Context "Obstacle
    bench"): a clear rise at contact with a hard obstacle — rigid stop at 100 %: free ≈ 305–320 mV
    → peaks 1673–2392 mV (× 5–9 within 50–150 ms), saturating ≈ 150 ms after contact when not
    aborted; hand-held obstacle at 50 %: × ≈ 2.3–3.7. Missing: the rise at the real pads on the
    quad (hydraulic, softer than the rigid stop), the hold and the retract after a loaded apply.
- [ ] 4.3 Test strokes at 100 %, 50 % and 25 % duty, plus one held into stall for ≤ 2 s. From the
  CSVs fix (write the numbers into design D5 / D9 / D15):
  - blanking time;
  - baseline window;
  - rise ratio and minimum delta in duty-normalised mV;
  - confirm count;
  - contact time from the start of the extend at the retracted limit, at full drive (`C`);
  - whether duty normalisation holds across 100 / 50 %;
  - the stall reading (≥ saturation?);
  - whether a smaller step marks the start of master-cylinder piston travel before the
    pad-contact rise (design R3).
  - Bench 2026-12-19 (free rod, bare Control_v0 on USB, IBT-2 on a bench supply; design Context): only 100 % free strokes. Inrush
    ≈ 40–80 ms plus a second bump at ≈ 130–155 ms on extend (D5 notes: blanking ≈ 170–200 ms
    suggested); free baseline 228–460 mV, noise std ≈ 42–50 mV; no saturation (peak 2024 mV).
    Missing: 50 % / 25 % strokes, the stall, any contact rise, `C`, the piston step, normalisation
    across duties (at 30/255 the reading is 0 mV).
  - Bench 2026-12-19 afternoon (obstacle, design Context "Obstacle bench", D5 notes): 1 free 50 %
    stroke, 2 hand-held-obstacle 50 % strokes, 9 clamped-obstacle 100 % strokes. Measured:
    - 50 % current visible (raw ≈ 70–130 mV free), rod speed ≈ 38–39 % of full at 50 % duty (not
      proportional, R22);
    - normalisation across 100 / 50 %: does **not** hold here (normalised 50 % level ≈ 0.5 × the
      100 % level);
    - contact rise on a rigid stop at 100 %: × 5–9 within 50–150 ms; the D5 rule (1.4 / +100 mV /
      3) replayed: every contact confirmed 20–47 ms after the first raised sample, no false
      trigger at 100 %; on the free 50 % stroke it fired falsely (baseline drift, R24);
    - stall: a rigid stop at 100 % reaches saturation (≥ 3000 mV) ≈ 150 ms after contact (one
      stroke, aborted at once; no 2 s stall was run, and should not be with this result);
    - blanking: the extend bump at ≈ 134–164 ms seen again, harmless to detection.
    Still missing: everything on the real pads (`C`, rise at pads, piston step, R3), 25 % strokes,
    other supply voltages. No placeholder changed.
  - Duty sweep 2026-12-19 afternoon (free rod, 13.7 V, one stroke each at 20 / 30 / 40 %; design
    Context "Duty sweep, free rod"; speeds from the following full-drive retract time at
    ≈ 22.4 mm/s, ±10 %):
    - 20 % (drive 51), 4 s: ≈ 13 mV flat; the retract drew no current at all ⇒ the rod did not
      leave the internal switch (≈ 0 mm, not the analyser's "108 ms ≈ 2 mm");
    - 30 % (drive 77): ≈ 8–13 mV (many 0 mV samples), ≈ 21 mV after 2.5 s, max 55; aborted at
      2793 ms by the host 2 × stall rule with no obstacle (false); retract collapse 447 ms ⇒
      ≈ 10 mm ⇒ ≈ 3.6 mm/s (≈ 16 % of full);
    - 40 % (drive 102), 4 s: ≈ 40 → 50 mV, max 141; retract collapse 1179 ms ⇒ ≈ 26 mm ⇒
      ≈ 6.6 mm/s (≈ 30 %); the D5 rule replayed fires falsely at 2728 ms;
    - 50 % (earlier stroke): ≈ 8.5 mm/s (≈ 38 %).
    Interpretation: the rod starts moving between 20 and 30 %; the current is reliably visible
    only from ≈ 40 %; normalisation fails more the lower the duty; contact cannot be searched by
    current at reduced duty (R21, R22, R24). Force at the pads per duty not measured (free rod).
- [ ] 4.3a Restart blanking: from the slider, stop the rod a few mm short of the pads (by eye /
  feeler), then a 100 % test stroke. Read the start-up inrush length → `BRAKE_IS_RESTART_BLANK_MS`.
  Check that contact is still confirmed within margin + 70 ms.
  - Not done (needs the pads). The free-rod inrush from an end limit settles in ≈ 40–80 ms, so
    the 40 ms placeholder may be short.
  - Obstacle bench 2026-12-19: not done either (every stroke started at the retract limit).
- [ ] 4.4 Repeat 4.2 cold and after ten strokes (warm), and at the lowest and highest battery
  voltage available.
  - The relative rise must stay clear in all cases, or Q2 applies.
  - Record the spread of `C`: it sets `BRAKE_STANDBY_MARGIN_PCT` / `_MS` (design D9). The margin
    must exceed the observed spread with room to spare.
  - Bench 2026-12-19 (free rod, bare Control_v0 on USB, IBT-2 on a bench supply; design Context): cold vs warm (20 cycles,
    extend first-5 mean 2300.8 ms vs last-5 2243.2 ms) and two supplies (≈ 12 V on 2026-12-18,
    13.7 V on 2026-12-19: travel time ≈ 17 % longer at the lower one, design R19). Missing: the
    relative rise at contact and the spread of `C` (no pads), the quad's real battery range.
  - Bench 2026-12-19 afternoon (obstacle): a relative rise at a hard obstacle at one voltage
    (13.7 V), warm actuator only. Missing: the rise at the pads, cold vs warm and low / high
    battery with the pads.
- [ ] 4.6 Retract into the internal limit: record ≥ 5 retractions from mid-stroke and from full
  apply (slider release and −100 % test strokes of 2–3 s). From the CSVs fix (design D21):
  - retract blanking (`BRAKE_RETRACT_BLANK_MS`);
  - the retract current level and its change along the stroke → `BRAKE_RETRACT_SEEN_MV`,
    reference length;
  - the collapse signature: how fast and how far it falls, the at-limit reading (IS offset, R16)
    → `BRAKE_RETRACT_COLLAPSE_PCT` / `_CONFIRM`;
  - a −100 % test stroke started already at the limit: zero from the first sample (the "at limit"
    case of D21);
  - on the next extend, the diode section: any step when the switch recloses, and whether it
    falls inside `BRAKE_IS_BLANK_MS` (D5 hypothesis).
  - Bench 2026-12-19 (free rod, bare Control_v0 on USB, IBT-2 on a bench supply; design Context): 23 free retracts from the
    extend limit (−255) and 3 −100 % test strokes started at the limit. Collapse to exactly 0 mV,
    in one sample or with one 29–99 mV sample before it; at-limit reading 0 mV (no IS offset, R16
    not seen); the D21 rule replayed on all 46 strokes detects every collapse, no false trip;
    retract inrush ≈ 40–80 ms plus a bump at ≈ 86–109 ms; a stroke started at the limit reads 0 from
    the first sample; on extend a bump at ≈ 130–155 ms, possibly the diode section (D5 / D21 notes).
    Missing: retractions from mid-stroke and from a loaded full apply (slider release on the
    quad), the load change along a real retract, `BRAKE_RETRACT_EXPECT_MS`.
- [ ] 4.7 Zero-point repeatability: ≥ 20 cycles of full retract into the internal limit → 100 %
  extend test stroke to pad contact, spread over cold / warm and the lowest / highest battery
  voltage. Report min / max / spread of the contact time measured from the start of the extend.
  Measure the coast mechanically too (mark on the rod, caliper, ≥ 10 retractions). Repeat ≥ 10
  cycles with the last part of the retract at 40 % duty (test strokes) for D22 / Q8.
  - Bench 2026-12-19 (free rod, bare Control_v0 on USB, IBT-2 on a bench supply; design Context): 20 cycles of full
    retract → full extend to the extend limit (not to pad contact) at 13.7 V: cycles 6–20 extend
    mean 2241.8 ms, std 8.4, spread 29 ms (≈ 0.65 mm); retract mean 2229.8 ms, std 6.9, spread
    26 ms; 3 cycles at ≈ 12 V: 2670–2772 ms. Missing: the contact time to the pads, the low / high
    battery spread on the quad, the caliper measurement of the coast, the 40 % retract cycles.
  - Bench 2026-12-19 afternoon (obstacle, design D9 note): 5 strokes from the retract limit to a
    rigidly clamped obstacle at 100 %, 13.7 V: contact (first sample > 600 mV) 563 / 580 / 573 /
    590 / 583 ms, spread 27 ms ≈ 0.6 mm, std ≈ 10 ms ≈ 0.2 mm; D5 contact time 559–583 ms (spread
    24 ms). Missing: ≥ 20 cycles to the real pads, cold / warm and low / high battery, the
    caliper coast, the 40 % retract cycles — and they must now also time the slow section, since
    speed is not proportional to duty (D22 note, R22).
  - Duty sweep 2026-12-19 (free rod, extend): 40 % ran at ≈ 6.6 mm/s (≈ 30 % of full, ±10 %), so
    D22's 200 ms slow window would take ≈ 0.6–0.75 s (≈ 0.4–0.55 s extra, not 0.3 s); the 40 %
    free current (≈ 40–50 mV raw, single samples ≈ 15 mV) puts a 30 %-of-reference collapse test
    near the noise; don't go below 40 % for the slow section (design D22 note). The 40 % retract
    cycles themselves are still missing.
- [ ] 4.8 Margin sizing from 4.7: `BRAKE_STANDBY_MARGIN_MS` ≥ spread + 60 ms (design D9). If the
  needed margin exceeds ≈ 40 % of `C`, report to the owner before stage 2.
  - Not possible yet (no `C`). Free-rod data: the end-point spread at one voltage is ≈ 29 ms, but
    the ≈ 15 % speed change between engine-off and running bus voltage dominates (design D9 /
    R19); the 25 % term is what covers it.
  - Obstacle bench 2026-12-19: contact spread at one voltage 27 ms (rigid stop), so spread + 60 ms
    ≈ 90 ms, far inside the 250 ms floor; still not a `C` to the pads, and voltage still dominates.
- [ ] 4.9 Owner review of the figures (4.3–4.8, Q2, Q8); update design D5 / D9 / D21 and the stage-2
  constants before §5 starts.
  - Items for the owner from the obstacle bench (2026-12-19, design D13 note, R22–R24): full stick
    with `pwm_max` 100 keeps 100 % into the pads until the 5 s heat cap, while 100 % into a rigid
    stop saturated the sense in ≈ 150 ms (the `pwm_max` default / heat-cap time); D22's cost
    figure assumes speed ∝ duty, which the data contradicts.
  - Owner decision 2026-12-19 (decision 21, design D13 / R23): `pwm_max` default **60 %**, fixed
    now without vehicle measurements; only the duty after contact is capped, the approach stays at
    full drive. Accepted risk: weaker braking than 1.6.10. The vehicle check of braking strength
    at 60 % is listed in §10.4 (force at full stick), §10.7 (slope hold) and §10.11 (stopping
    distance vs 1.6.10); if it is too weak, raise `pwm_max` from the card and report to the owner.
    Still open for this review: whether the heat cap (50 % / 5 s) is still wanted next to a 60 %
    ceiling (design D15 note).
  - Owner decision 2026-12-19 (decision 22, design D13): `pwm_min` default **30 %** (was 20 %):
    at 20 % the free rod practically does not move (duty sweep, 4.3 note). With both defaults the
    stick maps to 30–60 % after contact; the heat cap then acts above ≈ 68 % stick. For this
    review: D22's slow-finish cost re-estimated from the sweep (4.7 note).

## Stage 2 — contact control (firmware 1.6.11; only after §4.9)

## 5. Firmware (`master`)
- [ ] 5.1 New `include/BrakeContactLaw.h` (pure, Arduino-free; literals mirrored from
  `Constants.h` with `static_assert`s in `VehicleController.cpp`):
  - `BrakeState` enum: RELEASED, PROBE, PRETAKEUP, STANDBY, TAKEUP, APPLY, RELAX, RETREAT,
    TIMEBASED;
  - `brakePwmPct(B, min, max)`, `brakeDrive(pct)`;
  - `contactDetect`: fresh-baseline mode (blanking / baseline) and stored-baseline mode (restart
    blanking), ratio / delta / confirm, duty-normalised, early-contact flag (from standby only);
  - search limit (end of stroke);
  - `standbyMarginMs(C)` = max(250, 25 % C), `standbyMs(C)`;
  - learned-contact rules: valid range 500 ms…`travel_ms`, learning-stroke eligibility
    (from a zero of kind `current`, uninterrupted full-drive extend; boot probe from a `time` zero
    provisional until its retreat collapses), ±25 % accept / invalidate, reasons
    `jump` / `fallback` / `retract_timeout` / `early`;
  - boot-probe gate `probeGate(resetPowerOn, senseOk, pulseTotal, ignitionOff, canRpmTurning,
    B, T, msSinceBoot)` returning the first failed condition;
  - zero detection (D21): retract blanking, "seen" confirm, sliding reference, collapse confirm,
    the bound, the outcome table (`current` / silent `time` / `no_retract` / `retract_timeout`)
    with `BRAKE_RETRACT_EXPECT_MS`, and what each zero kind allows;
  - D11 mode choice (stored baseline or fresh baseline);
  - stick deadband;
  - heat-cap timer;
  - fallback reasons (`is_fault`, `bad_base`, `no_rise`, `no_retract`) and latching (probe never
    latches);
  - wrap-safe time helpers.
- [ ] 5.2 `include/BrakeLaw.h`: `pwm_min` / `pwm_max` validation and or-default helpers (5–100,
  min ≤ max, defaults 30 / 60, owner decisions 22 / 21); hold-drive helpers removed with their constants.
- [ ] 5.3 `include/Constants.h`: the stage-2 constants with the bench values from §4.9:
  - `BRAKE_IS_BLANK_MS`, `BRAKE_IS_BASE_MS`, `BRAKE_IS_RESTART_BLANK_MS`,
    `BRAKE_IS_MIN_BASE_MV`, `BRAKE_CONTACT_RATIO`, `BRAKE_CONTACT_MIN_RISE_MV`,
    `BRAKE_CONTACT_CONFIRM`;
  - `BRAKE_RETRACT_BLANK_MS`, `BRAKE_RETRACT_SEEN_MV`, `BRAKE_RETRACT_SEEN_CONFIRM`,
    `BRAKE_RETRACT_REF_SAMPLES`, `BRAKE_RETRACT_COLLAPSE_PCT`, `BRAKE_RETRACT_COLLAPSE_CONFIRM`,
    `BRAKE_RETRACT_EXPECT_MS` (D21, from §4.6);
  - `BRAKE_CONTACT_MIN_MS` 500, `BRAKE_CONTACT_JUMP_PCT` 25;
  - `BRAKE_STANDBY_MARGIN_MS` 250 (owner-requested larger margin; ≥ spread of `C` + 60 ms from
    §4.8), `BRAKE_STANDBY_MARGIN_PCT` 25;
  - `BRAKE_PROBE_WINDOW_MS` 30000;
  - `BRAKE_RELAX_MS` 200, `BRAKE_RELEASE_BACKOFF_MS` 100;
  - `BRAKE_STANDBY_TIMEOUT_MS` 5000;
  - `BRAKE_STICK_DEADBAND_PCT` 2;
  - `BRAKE_HEAT_CAP_PCT` 50, `BRAKE_HEAT_AFTER_MS` 5000;
  - `BRAKE_PWM_MIN_*` / `BRAKE_PWM_MAX_*` (`BRAKE_PWM_MIN_DEFAULT` 30, owner decision 22;
    `BRAKE_PWM_MAX_DEFAULT` 60, owner decision 21), NVS keys `pwm_min` / `pwm_max`;
  - remove `BRAKE_HOLD_*` (`hold_pwm` documented as orphaned);
  - `FIRMWARE_VERSION` "1.6.11".
- [ ] 5.4 `VehicleController`:
  - throttle-command input (MAVLink `getThrottle()` / WEB `webThrottleDemandPct_`) and its
    falling edge (latched during RETREAT);
  - `updateBrakeControl()` rewritten as the state machine of design D6, with:
    - learned `C` in RAM (D7);
    - boot probe (D8), gate inputs `esp_reset_reason()`, `speedSensor_.getPulseTotal()`,
      `getIgnitionState()`, CAN RPM ≥ `ENGINE_HOURS_MIN_RPM`, `millis()`;
    - timed pre-take-up with baseline capture, no contact monitoring (D9 / D12);
    - stored baseline;
    - fallback (D14);
    - zero point by retract current with the zero kind (D21); In5 no longer read by the brake
      logic (kept for telemetry and the recorder);
    - heat cap (D15); the stage-1 retract bound kept for RETREAT and TIMEBASED, its outcome
      classified per D21;
  - the time estimate kept in every state, set to 0 when a retreat ends and to `S` after a RELAX;
  - boot state RETREAT with zero kind `unknown`;
  - `applyFailsafe()` unchanged (D18);
  - getters for state, fallback reason, zero kind, `C`, `pwm_min` / `pwm_max`;
  - load / persist `pwm_min` / `pwm_max` (persist first, then apply; invalid stored → logged,
    default, not rewritten).
- [ ] 5.5 Web commands:
  - `set_brake_pwm_min` / `set_brake_pwm_max` (rounded, validated, any input source). Replies:
    "Brake PWM min set to N %", "Brake PWM max set to N %", "Brake PWM min out of range (5-100 %,
    not above max)", "Brake PWM max out of range (min-100 %)", "Failed to save the brake setting".
  - `set_brake_hold_pwm` → "Brake hold setting removed - use brake PWM min / max".
- [ ] 5.6 Journal events on the `BRAKE` source from stage 1: `fallback` (reasons incl.
  `no_retract`), `fallback_end`, `retract_timeout` (warning, current seen but never collapsed),
  `heat_cap`, `probe`, `probe_skip`, `probe_fail` (incl. `no_zero`), `contact_invalid` (reasons
  `jump` / `fallback` / `retract_timeout` / `early`) (design D7 / D8 / D14 / D21). The stage-1
  `retract_bound` info line is not emitted from stage 2; a retreat that ends by the bound is
  classified per D21, and the TIMEBASED retraction ends silently.
- [ ] 5.7 Telemetry: add `brake_state` (static token `released` / `probe` / `pretakeup` /
  `standby` / `takeup` / `apply` / `relax` / `retreat` / `timebased`), `brake_fb` (`""` /
  `is_fault` / `bad_base` / `no_rise` / `no_retract`), `brake_zero` (`current` / `time` /
  `unknown`), `brake_contact_ms` (0 = not learned), `brake_pwm_min`, `brake_pwm_max`; remove
  `brake_hold_pwm`. Capacity comment (+6 −1, worst case ≈ 9.16 KB).
- [ ] 5.8 Recorder: also records in stage 2. The CSV header carries `pwm_min` / `pwm_max` and
  `C`; the flags gain the state (bits 4–7).

## 6. Web (`master`, stage 2)
- [ ] 6.1 Calibration → brake card:
  - travel slider unchanged, help text reworded (fallback, search and retract limits);
  - hold row replaced by two sliders "ШІМ найлегшого гальмування, %" / "Lightest brake PWM, %"
    (5–100 step 5, default 30) and "ШІМ повного гальмування, %" / "Full brake PWM, %" (5–100
    step 5, default 60), one command each on `change`, with a drag guard;
  - local check min ≤ max;
  - status lines: In5 relabelled "Датчик In5 (не використовується)" / "In5 sensor (not used)",
    current, zero kind, state (incl. probe / pre-take-up), fallback reason (warning
    colour), learned contact or "не визначено — перше гальмування з повною затримкою" / "not
    learned — the first brake has the full delay";
  - reply filter adds "Brake PWM" and "Brake hold setting removed".
- [ ] 6.2 i18n uk + en; the help explains:
  - the zero point found by the retract current (the actuator's own limit switch), In5 not used;
  - the probe touch after power-on (vehicle stationary);
  - the timed pre-take-up short of the pads;
  - the current search only when braking;
  - standby, release and retreat (5 s / throttle);
  - the full delay with no learned point;
  - the fallback;
  - that the PWM sliders are % duty, and that both are the duty after pad contact (the approach
    to the pads always runs at full drive): lightest 30 %, full 60 % by default; below ≈ 30 %
    the rod may not move at all (bench: none at 20 %).

## 7. Tests (stage 2)
- [ ] 7.1 `test/test_brake_contact_law` (+ `platformio.ini` `test_filter` and header comment):
  - PWM law: 5 % → min, 100 % → max, monotonic, min = max;
  - zero detection (D21): blanking honoured; current seen then collapse → `current` at the first
    collapse sample; 2 collapse samples → none; collapse below 30 % but above `SEEN_MV` → none;
    **zero from the first sample** at boot → silent `time`; same from a retreat started ≥
    `BRAKE_RETRACT_EXPECT_MS` out → `no_retract`; same from a short extend (< expect) → silent
    `time`; seen but no collapse at the bound → `unknown` + `retract_timeout`; bound wrap-safe;
    zero-kind permissions (pre-take-up only from `current`; learning only from `current`, probe
    from `time` provisional and committed only by a `current` probe retreat, else `no_zero`);
  - fresh-baseline detection: no contact during blanking; baseline below min → `bad_base`; rise
    below ratio or below delta → none; 2 samples → none, 3 → contact at the first; normalisation
    across a duty step;
  - stored-baseline detection: stored baseline used, restart blanking honoured, early contact
    flagged;
  - search limit at the end of the stroke;
  - margin: 250 ms floor at and below `C` = 1000 (`C` = 600 → 250), 25 % above (`C` = 1500 →
    375), `S` = `C` − margin (`C` = 1000 → 750);
  - learned rules: below 500 ms or above `travel_ms` not stored; ±25 % accepted, outside →
    invalidated and not adopted; eligibility (probe / take-up from a `current` zero /
    continuation of a pre-take-up / first after pre-take-up yes; from a `time` or `unknown` zero
    / after RELAX / started during RETREAT / early no);
  - probe gate: each condition alone fails with its reason (non-power-on reset, sense invalid,
    pulse total 1, ignition ACC, RPM 300, B or T non-zero, 30 000 ms); all true → run;
  - probe failure does not latch a fallback;
  - D11: stored baseline → stored-baseline mode; none → fresh-baseline mode;
  - deadband;
  - heat cap: starts after 5000 ms above 50 %, releases when B ≤ 50 %, timer restarts;
  - fallback latching (`is_fault` clears, `bad_base` / `no_rise` / `no_retract` latch) and `C`
    invalidated on every fallback.
- [ ] 7.2 `test/test_brake_law`: pwm min / max ranges and or-default; hold cases removed.
- [ ] 7.3 `pio test -e native` green; `pio run` and `buildfs` build without new warnings.

## 8. Docs, release (stage 2)
- [ ] 8.1 `include/Changelog.h` 1.6.11 (uk + en, operator wording):
  - after power-on the brake briefly touches the pads once to learn the contact point (vehicle
    standing);
  - on throttle release the rod moves to just short of the pads, without braking;
  - force follows the stick;
  - releases after 5 s or on throttle;
  - the first brake without a learned point has the old delay;
  - two PWM sliders replace "hold"; after the pads are reached the stick presses from 30 %
    (lightest) to 60 % (full) (raise full brake in the card if braking is too weak, lower or raise
    the lightest brake if the first touch is too harsh or does not hold);
  - the rod's zero is now found by the motor current (the In5 sensor is broken and no longer
    used); the card's In5 line is a diagnostic only;
  - falls back to the old timing, stick still dosing, with a journal warning;
  - upload LittleFS.
- [ ] 8.2 `WEB_PORTAL_SETUP.md` (card, commands, telemetry, journal lines).
- [ ] 8.3 `openspec validate add-brake-current-contact-control --strict` and `openspec validate
  --all --strict`.
- [ ] 8.4 Commit on `master` when the owner asks; push from the main session.

## 9. `aztec` (design D17)
- [ ] 9.1 At the next `master` → `aztec` merge:
  - brake control, brake card, brake telemetry, recorder, test stroke and probe resolve to aztec's
    iBooster / parking-brake code;
  - `BrakeCurrentSense` may merge but is not constructed / started on aztec;
  - `JSrc::BRAKE` already at the same position;
  - aztec's gpio-expander spec keeps "Reserved On-Board Mux Expander" (re-base the deltas before
    archiving there);
  - single version / changelog line per aztec's convention.

## 10. Stage-2 bench (quad; wheels off first, then on the ground)
- [ ] 10.1 Flash 1.6.11 + LittleFS; the card shows min 30 / max 60; the hold row is gone; an old
  page's `set_brake_hold_pwm` gets the "removed" reply; reboot keeps the PWM values.
- [ ] 10.2 Boot probe:
  - power-on, vehicle standing, ignition off → after the boot retreat the rod touches the pads
    once, then it retreats into the internal limit with a collapse (`brake_zero` = `current`),
    and only then `BRAKE I probe ms=…` appears, matching §4.7; the wheel turns freely afterwards;
  - `probe_skip` after a software reboot (OTA / web reboot);
  - `probe_skip` with the ignition turned on within the window;
  - `probe_skip` when 30 s pass before the retreat ends (simulate);
  - `probe_fail reason=aborted` when the throttle is opened during the probe;
  - with the IS lead disconnected → `probe_fail`, no fallback latched, no learned point.
- [ ] 10.2a Zero point by current:
  - every retreat from standby / after a brake ends with `brake_zero` = `current`, the motor
    stopped at the collapse, no `retract_timeout`, 20 times;
  - boot with the rod parked at the limit → boot retreat ≈ 2 × `travel_ms`, `brake_zero` =
    `time`, silent;
  - throttle returned ≈ 50 ms into a pre-take-up → silent, no `no_retract`;
  - L_IS (CH1) lead disconnected, retreat from standby → `BRAKE W fallback reason=no_retract`;
  - In5 state has no effect on any of this (compare with 0.5).
- [ ] 10.3 Throttle release with a learned point:
  - the rod goes to standby by time and **never touches the pads**: no "peck" felt or heard,
    wheel free, no `contact_invalid reason=early` at the following brake, repeated 20 times at the lowest and highest battery
    voltage;
  - measure the remaining delay from stick-below-neutral to the brake biting (expected ≈ 0.25 s
    at `C` ≈ 1000 ms; adjust `BRAKE_STANDBY_MARGIN_*` toward a safe gap first, owner decision
    20, then delay); check the wheel turns freely and the pads do not rub while in standby;
  - after 5 s → retreat → released; throttle up from standby → retreat.
- [ ] 10.4 Brake from standby: braking starts with the short delay; force rises and falls with the
  stick; neutral → relax → standby, wheel free (else raise the margin or the relax time); after
  several apply / release cycles the next throttle release still does not peck. Tune `pwm_min` /
  `pwm_max`.
  - Braking strength at the default `pwm_max` 60 % (owner decision 21, accepted risk R23): full
    stick on the ground must brake at least as hard as 1.6.10 (same stop, compared by feel and by
    the stopping distance of §10.11); the take-up to the
    pads visibly at full drive, the duty dropping to ≤ 60 % at contact (recorder CSV); actuator
    and IBT-2 temperature after repeated full-stick stops. If too weak, raise `pwm_max` in steps
    of 10 and report the value to the owner.
  - Lightest brake at the default `pwm_min` 30 % (owner decision 22; set from free-rod data only,
    force at the pads unmeasured): the first stick movement past the deadband must give a gentle,
    noticeable brake without a jolt, and the pads must stay pressed (no creeping back, wheel
    dragged); residual risk: 30 % may be more than a light brake needs (jolt) or may not hold the
    pads. Tune in steps of 5 and report the value to the owner.
- [ ] 10.5 Without a learned point (probe skipped, after a software reboot): throttle release
  leaves the rod at the zero point; the first brake has the full ≈ 1 s delay and learns `C` only
  if its zero was `current` (after a parked boot it is `time`, so the second brake learns); then
  the next throttle release pre-takes-up. Brake from released with `C` learned: full-drive take-up to
  the pads, as in 1.6.10 (R13).
- [ ] 10.6 Fallback:
  - U2 bus disconnected → `BRAKE W fallback reason=is_fault`, `contact_invalid reason=fallback`,
    no pre-take-up, the brake works by time, `fallback_end` after reconnect;
  - IS lead to the mux disconnected → `bad_base` (or `no_rise`), latched, the brake still works.
- [ ] 10.7 Strong brake held > 5 s → heat cap at 50 %, `heat_cap` journaled; check the vehicle
  holds on the steepest expected slope at the capped duty (else report to the owner to raise the
  cap); with `pwm_min` 30 / `pwm_max` 60 the cap only trims stick above ≈ 68 % from 60 to 50 %
  (design D15), so also check the hold at 60 % (stick > 68 %, < 5 s); actuator and
  BTS7960 temperature after a 2 min light hold.
- [ ] 10.8 Retract timeout: simulate "current seen, never collapses" (hold the rod against a
  temporary stop short of the internal limit, or lower `BRAKE_RETRACT_COLLAPSE_PCT` in a test
  build) → retreat stops at 2 × `travel_ms`, `BRAKE W retract_timeout` and `contact_invalid
  reason=retract_timeout` journaled, `brake_zero` = `unknown`, no pre-take-up until the next
  `current` zero and relearn.
- [ ] 10.9 Fail-safe (RC / link loss) while braking, at neutral and while throttling: the brake
  keeps the last command as before; a fail-safe during the boot probe aborts it.
- [ ] 10.10 Web control: brake slider and web throttle follow the same cycle.
- [ ] 10.11 Road test at low speed: no peck on throttle release, no jolt at light braking, no
  drag while driving, stopping distance not worse than 1.6.10 at the default `pwm_max` 60 % (owner
  decision 21; a longer distance is the accepted risk R23 materialising: report to the owner).

## 11. Archive
- [ ] 11.1 Archive on `master` after §10; `openspec validate --all --strict`.
