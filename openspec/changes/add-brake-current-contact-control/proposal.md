# Change: Quad service brake — motor-current sense, learned pad contact, pre-take-up short of the pads, force by PWM

## Why
The quad's service brake is a generic 12 V linear actuator ("TGA-50": 50 mm stroke, 20 mm/s,
≈ 1.2 A no-load, ≈ 2.8 A at 800 N, built-in end switches) on a BTS7960 (IBT-2) at X7. Today
`VehicleController::updateBrakeControl()` (`src/VehicleController.cpp:2721-2850`) turns the stick
into an open-loop position by time: it drives ±255 until the time estimate reaches the target
(`travel_ms`, default 1500 ms for the whole stroke), then pushes with `hold_pwm` (30 on the 0–255
scale, ≈ 12 %). The only feedback in the code is the "released" sensor on In5, but on this quad
that sensor is **broken from the factory** (owner, 2026-12-18); the actuator's own internal limit
switch is what really ends every retraction.

The owner's complaint (2026-12-18): braking starts about 1 s late. The rod first has to cross
the free travel: the mechanical gap plus the master-cylinder piston travel up to the pads. The
braking force itself is fine and the working stroke after pad contact is small. Because the
stick maps to a position, about the first two thirds of stick travel do nothing.

The board already has the hardware to see pad contact. Each BTS7960 IS pin goes through a
4.7 kΩ / 10 kΩ / BAV199 / 100 nF network into a CD4051 8:1 mux, and the mux output goes to GPIO3
(`PIN_ADC_IS_MUX`, ADC1). The mux select and enable lines come from PCA9557 U2 @ `0x1C` on I2C2.
The firmware never addresses U2 (`PCA9557_ADDR_MUX_RESERVED`, gpio-expander requirement
"Reserved On-Board Mux Expander").

A second fault found in the same code: if the estimate reaches 0 % but In5 never asserts (as with
a sensor stuck "not asserted"), the last `setSpeed(-255)` is never cancelled, so the motor stays
commanded at full retract after every release (design Context, both stuck states).

## Owner decisions (2026-12-18)
All of these were made on 2026-12-18. Decision 1 was revised the same day (see "Revision" below),
decisions 10–17 were added with that revision and with the answers to the open questions, and
18–19 came with the owner's facts about In5 and the actuator, and 20 with the owner's request for
a larger margin.

1. **Pre-take-up never touches the pads.** When the throttle command falls to zero, the rod runs
   **by time** from the zero point to (learned contact time − safety margin) and stops there with
   the motor off (the standby point). There is no current-based contact search and no current
   watch on throttle release.
2. **Force by PWM.** While the stick is below neutral, the actuator gets a continuous PWM
   proportional to the stick deflection for as long as the brake is commanded. The motor stays
   energised because the hydraulics push the rod back (technician, 2026-12-18). On a brake
   command the rod covers the remaining gap at **full drive**, finds contact **by current**, then
   switches to the stick PWM.
3. **Force follows the stick both ways.** When the stick moves, the PWM changes with it.
4. **Stick back to neutral.** PWM goes to zero and the rod returns to the standby point.
5. **Retreat.** When the throttle returns, the rod retreats to the zero point. It also retreats when
   the throttle has been at zero for **more than 5 s without braking**.
6. **No free-travel setting.** The end of free travel is found by current only, with a
   self-referencing threshold. The baseline is measured on the vehicle, on each stroke from the
   zero point and during each pre-take-up, and contact is a rise above that baseline.
7. **Fallback = today's time-based behaviour with the stick still dosing.** If the current does
   not show contact (dead signal, mux or expander fault, no rise within the full-stroke time),
   the stick maps to a time-based position at full drive, the hold uses the stick PWM, and a
   journal warning is written. It is **not** "always a full brake". The brake must always still
   work.
8. **Heat limit: 50 % after 5 s.** A strong brake held longer than a limit drops to a hold PWM.
   The owner accepted 50 % duty after 5 s as the starting values; both are bench-tunable.
9. **Retract time limit, in stage 1.** Retraction gets a time limit (2 × `travel_ms`). It ships in
   stage 1 (firmware 1.6.10). Because In5 is broken (decision 18), in stage 1 the limit is a
   normal, silent stop (one info line per boot at most); the warning `retract_timeout` exists
   from stage 2 only, for "retract current seen but never collapsed".
10. **Contact is learned only where touching the pads is intended:**
    (a) during real brake applications, where the contact time is re-learned on each one;
    (b) once after power-on, by a probe touch with the vehicle stationary.
    If the probe fails or is skipped, there is simply no learned point yet.
11. **No learned point → no pre-take-up.** The rod waits at the zero point, and the first brake
    application runs the full take-up with contact search, with the **full free-travel delay**
    (≈ 1 s, as today).
12. **Boot-probe gate.** The automatic gate, all conditions required:
    - power-on reset only;
    - valid current sense;
    - no speed pulse since boot;
    - ignition relays OFF and no CAN RPM ≥ 300;
    - brake and throttle commands 0;
    - within 30 s of boot.

    No gear-N condition and no web button. The gate cannot prove standstill; that residual risk
    stays recorded (design R7).
13. **Final approach from standby at full drive.** No reduced-duty approach.
14. **No slow approach anywhere.** Every take-up runs at full drive until contact is detected
    (the implementer's proposal was struck).
15. **No current watch during the pre-take-up** (the implementer's proposal was struck). The
    pre-take-up still measures the baseline for the later search from standby.
16. **2 % stick deadband** (the implementer's proposal, accepted).
17. **IBT-2 IS resistor.** "103" (10 kΩ) is expected. It is checked visually before the bench,
    and a different marking is reported to the owner before the stage-1 bench.
18. **In5 is broken; the zero is found by current** (facts A–C, 2026-12-18). The external
    "brake released" sensor on In5 is broken from the factory on this quad. The rod's zero is
    where the actuator's own internal limit switch cuts the motor, seen as the retract current
    collapsing to about zero. No hardware work; the new logic does not use In5.
19. **Overrun is covered by the margin.** The cheap actuator coasts a variable amount past its
    internal switch, so the zero varies. That variation is covered by the safety margin to the
    pads, sized from a bench measurement of its spread.
20. **Larger standby margin** (2026-12-18). Concerned about pads rubbing while the rod waits near
    them, the owner asked for a bigger gap and accepted a longer remaining delay. Starting
    margin max(250 ms, 25 % of the contact time), was max(120 ms, 12 %); the numbers were chosen
    by the implementer and are bench-tunable from the stage-1 recordings. The spread + 60 ms
    floor and the "report if above ≈ 40 % of the contact time" rule stay.

### Owner decisions (2026-12-19)
21. **Full-brake PWM after contact: 60 % by default** (stage 2, firmware 1.6.11). Fixed now,
    without waiting for vehicle measurements: the owner chose "60 % одразу" over measuring on the
    vehicle first, "100 % but short" and "limit by current". Reason: on the obstacle bench 100 %
    into a stiff stop saturated the current sense ≈ 150 ms after contact and loads the actuator
    beyond its rating (design R23). Only the duty after pad contact is capped; the approach to
    contact (pre-take-up, contact search, boot probe, time-based moves) still runs at full drive.
    `pwm_max` stays an operator setting (`pwm_min`–100). Accepted risk: braking may turn out
    weaker than today's, which only shows on the vehicle (tasks §10.4 / §10.11).
22. **Lightest-brake PWM after contact: 30 % by default** (was 20 %; stage 2, firmware 1.6.11).
    Reason, measured on the bench the same afternoon (free rod, 13.7 V, design Context "Duty
    sweep, free rod"): at 20 % duty the rod practically does not move; at 30 % it moves at
    ≈ 16 % of the full-duty speed. With the defaults the stick now maps to **30–60 %** duty.
    `pwm_min` stays an operator setting (5–100, not above `pwm_max`). Residual risk: 30 % may
    still be more than a light brake needs, or may not hold the pads; force at the pads at each
    duty was not measured (free rod only) and is checked on the vehicle (tasks §10.4).

### Still the implementer's proposal (not owner-decided)
- **USB brake bench console** (design D23): added 2026-12-18 at the owner's request to let the
  bench be driven over USB (by Claude, without the board's WiFi). The owner asked for USB control;
  the command set (`brake status` / `stream` / `rec arm|stop|dump` / `test` / `abort` / `set` /
  `stop`) and its gating (refused under MAVLink, during a gear change, above 0.5 km/h) are the
  implementer's.
- **Reset reason and event journal over USB** (design D23): added 2026-12-18 after the bench USB
  incident (the board's USB died while the extend limit switch opened; the journal was readable
  only over WiFi). Read-only `brake boot` and `brake journal [<n>]`; command names, line formats
  and pacing are the implementer's.
- **Mid-stroke brake command** (design D11): a brake command arriving while the rod is between
  the zero point and the pads.
- **Bench test stroke in stage 1** (design D20): needed to measure the stage-2 numbers.
- **Detailed learning and invalidation rules for the contact time** (design D7), and the
  zero-detection details: placeholder numbers, which zero kinds allow learning, the provisional
  boot-probe rule, and the `no_retract` fallback (design D21).
- **Slow finish of the retreat** (design D22): the last ≈ 200 ms of travel at 40 % duty for a
  smaller, more repeatable coast. Not in the spec; for the owner to accept or strike after the
  stage-1 numbers (Q8).

### Revision (2026-12-18, owner-approved)
The first draft took up the free travel on every throttle release by running into the pads
until the current rose. With ≈ 30–40 ms of detection lag that would give a short brake "peck"
each time the operator lets go of the throttle. The pre-take-up is now a timed move that stops
short of the learned contact by a safety margin, and current is used only where pad contact is
intended.

The expected remaining delay, once a point is learned, is the margin covered at full speed:
≈ 0.25 s at a contact time of ≈ 1000 ms (≈ 0.375 s at 1500 ms) instead of ≈ 1 s, with the larger
margin of decision 20. This is an estimate until the stage-2 bench measures it.

## What Changes
The change ships in **two firmware stages**, flashed and bench-run separately.

### Stage 1 — measure, plus the retract time limit (firmware 1.6.10; brake behaviour unchanged except the retract time limit)
- **U2 driver.** New `BrakeCurrentSense` (`include/BrakeCurrentSense.h`,
  `src/BrakeCurrentSense.cpp`) drives U2 @ `0x1C` through the existing `PCA9557Expander` class.
  - Bits from the schematic (`Control_v0.PDF` p. 2): INH = IO2, A = IO5, B = IO6, C = IO7;
    IO0 / IO1 / IO3 / IO4 not connected. INH, A, B and C each have a 10 kΩ pull-up to 3V3
    (R3–R6), so at power-on the mux is disabled.
  - Channels (p. 1 + p. 2): X7 L_IS (retract) = Analog_3 = CH1, X7 R_IS (extend) = Analog_4 = CH2.
  - The channel follows the drive direction: extend → CH2, retract → CH1. U2 is written only when
    the direction changes, with read-back verification. A failed write marks the sense invalid
    and is retried slowly. Bus recovery goes only through `I2cBusRecovery` (journal
    `I2C W ismux_fail` / `I2C I ismux_ok`).
- **ADC sampling.** GPIO3 is read every 10 ms (4 conversions averaged, calibrated mV), and the
  sample right after a channel switch is discarded. The result is published as node millivolts;
  amps are only an estimate, because kILIS and the IBT-2 IS resistor are not known on this
  vehicle.
- **Stroke recorder.** A RAM buffer (≥ 6 s at 10 ms, static, ≤ 6 KB) records time, drive, mux
  channel, mV and the raw In5 state. The operator arms it from the web, and it starts on the next non-zero
  brake drive.
  - Download: `GET /api/brake/trace` (CSV, chunked).
  - **Bench test stroke** (Tests, web source only): drive the actuator at a chosen duty and
    direction for a chosen time, recorded automatically. This gives the recordings at reduced
    PWM that stage 2 needs.
- **USB brake bench console** (added 2026-12-18 at the owner's request to let the bench be driven
  over USB; design D23). `brake …` lines on the steering console's USB-CDC reader: status, a
  self-ending live current stream, recorder arm / stop / dump (the dump is the web CSV, framed by
  begin / end lines), the test stroke and the normal brake target through `applyBrake()`.
  Accepted in WEB and FAILSAFE (bare bench), refused under MAVLink, during a gear change and above
  0.5 km/h; never blocks the loop. Host tool `tools/brake_diag.py`. Added 2026-12-18 after the
  bench USB incident: read-only `brake boot` (boot counter, reset reason, uptime, heap, RTC replay)
  and `brake journal [<n>]` (the event journal as text, as the HTTP download / tail).
- **Telemetry:** `brake_is_mv`, `brake_is_pk`, `brake_is_ok`, `brake_rec` (4 scalar keys).
- **Web.**
  - Tests → brake area: "Brake motor current" line, "Record stroke" button, "Download" link and
    the test-stroke controls.
  - Calibration → brake card: the current line, read-only.
  - uk + en strings.
- **gpio-expander spec.** U2 stops being "reserved". It is configured once at boot and written
  only on a channel change.
- **Retract time bound** (owner decision 9), without relying on In5. Every retraction toward
  target 0 ends at the latest `BRAKE_RETRACT_LIMIT_FACTOR` (2) × `travel_ms` after it started:
  - the drive stops, the estimate is 0, nothing more until the next non-zero brake target;
  - it is a **normal, silent stop**, because with In5 stuck "not asserted" it ends every release;
    only `BRAKE I retract_bound` is journaled, once per boot;
  - with In5 stuck "asserted" (or working), today's path (1 s overrun after the estimate reaches
    0) stops first and nothing changes;
  - the web card's In5 line stays unchanged in stage 1; task 0.5 uses it to find out which way
    In5 is stuck.

  This brings in the journal source `BRAKE`, at the same enum position as on `aztec`. The rule
  lives in `BrakeLaw.h` and is native-tested in `test_brake_law`.

### Stage 2 — contact control (firmware 1.6.11; starts only after the stage-1 recordings)
- **Brake state machine** in `VehicleController`, with the decisions in a new pure header
  `include/BrakeContactLaw.h` (native test suite `test_brake_contact_law`). States (design D6):
  RELEASED, PROBE, PRETAKEUP (timed, motor stops short of the pads), STANDBY, TAKEUP (brake
  command: gap + current search), APPLY, RELAX, RETREAT, and TIMEBASED (fallback, which
  is today's open-loop logic).
- **Zero point by retract current** (owner decision 18, design D21). A retreat drives −255 on the
  retract channel (X7 L_IS = CH1) until the actuator's internal switch opens:
  - after blanking, retract current must first be **seen**; then a **collapse** (a few samples
    far below a sliding reference) is the zero, kind `current`, and the drive stops;
  - zero current from the start (dead signal, or already at the limit) never counts as a
    collapse: the retreat runs to the time bound and the zero is only **assumed** (kind
    `time`); if the rod was clearly out of the limit, that is a dead retract signal (fallback
    `no_retract`);
  - current seen but no collapse → `BRAKE W retract_timeout`, zero `unknown`;
  - pre-take-up and learning only from a `current` zero (the boot probe may start from a `time`
    zero, provisionally, and is confirmed by its own retreat);
  - zero current is a normal reading and never makes the sense invalid;
  - In5 is not read by the brake logic.
- **Learned contact time** (design D7): the full-drive time from the start of the extend at a zero
  point to pad contact, RAM only. It includes the coast variation at the zero (decision 19).
  - Learned by the boot probe, and re-learned on each brake application whose path since the
    current-confirmed zero was a full-drive extend.
  - Invalidated by a jump > 25 %, any fallback, a retract timeout, or an early contact from
    standby.
- **Boot probe** (design D8, owner decision 12). Runs once after the boot retreat, using the
  automatic gate. It touches the pads at full drive, records the contact time and retreats to the
  zero point; from an assumed (`time`) boot zero the time is adopted only after that retreat ends
  in a collapse. Master has **no signal that proves standstill**; the residual risk is recorded (R7).
- **Standby margin** (design D9, decision 20): max(`BRAKE_STANDBY_MARGIN_MS` 250 ms, 25 % of the
  learned time) at full drive, ≈ 5 mm at 1000 ms. The floor is also at least the measured spread
  of the contact time + 60 ms from the stage-1 repeat test (decision 19). Bench-tunable.
- **Contact detection** (owner decision 6, design D5).
  - All take-ups run at full drive.
  - From the zero point, or with no stored baseline: after inrush blanking, a per-stroke baseline is
    taken.
  - Otherwise (standby, mid-stroke): the baseline stored from the latest pre-take-up or zero-point
    stroke is used, after a short restart blanking.
  - Contact = a confirmed rise above the baseline, relative and by a minimum delta, current
    normalised by duty.
  - The numbers are placeholders until the stage-1 recording fixes them.
- **Stick deadband** 2 % (owner decision 16).
- **Mid-stroke brake command** (design D11, the implementer's proposal).
- **Heat cap** (owner decision 8): after 5 s above 50 % duty the PWM is capped at 50 % until the
  stick drops below the cap or returns to neutral. Bench-tunable constants. With the default
  `pwm_max` 60 it only trims the top of the stick (above ≈ 68 %) from 60 % to 50 % (design D15).
- **Retract timeout** (stage 2 only): retract current was seen but never collapsed before the
  stage-1 time bound → `BRAKE W retract_timeout`, zero `unknown`, learned contact time cleared.
- **Settings** (NVS `"brake"`, Calibration → brake card).
  - New `pwm_min` = PWM for the lightest brake (the duty after pad contact at the first stick
    movement): % duty, 5–100 and not above `pwm_max`, default 30 (owner decision 22; at 20 % the
    free rod barely moved).
  - New `pwm_max` = PWM for full brake (the duty after pad contact at full stick): % duty,
    `pwm_min`–100, default 60 (owner decision 21). With the defaults the stick maps to 30–60 %.
  - Both replace `hold_pwm` (0–100 on the 0–255 scale). The old key stays in NVS unread;
    `set_brake_hold_pwm` gets an explicit "removed" reply.
  - `travel_ms` stays: it drives the time-based fallback, the brake-command search limit, the
    boot-probe limit and the retract limit.
- **Telemetry.** Adds `brake_state`, `brake_fb` (incl. `no_retract`), `brake_zero` (`current` /
  `time` / `unknown`), `brake_contact_ms`, `brake_pwm_min` and `brake_pwm_max`, and removes
  `brake_hold_pwm` (net +5). `brake_released` (raw In5) stays as a diagnostic.
- **Web card.** The In5 line stays, relabelled "In5 sensor (not used)"; a zero-kind line is added.
- **Journal.** On the `BRAKE` source added in stage 1: `fallback`, `fallback_end`,
  `retract_timeout` (warning: retract current seen but never collapsed), `heat_cap`, `probe`,
  `probe_skip`, `probe_fail` and `contact_invalid`. The stage-1 `retract_bound` line is not
  emitted any more.
- **Web brake slider.** The slider (WEB source) goes through the same logic. **Fail-safe
  behaviour is unchanged and out of scope**: fail-safe does not command the brake, and the brake
  keeps acting on the last brake / throttle command, as today.

Out of scope: fail-safe braking, brake–throttle interlock beyond today's, the spec drift in
"Brake Control System" (30 % parking brake at boot, 100 % emergency brake, neither in the code;
see design), the buggy (`aztec` has an iBooster service brake; its X7 is the parking brake), and
the Control_v1 board.

## Impact
- **Affected specs**
  - `gpio-expander`: REMOVED "Reserved On-Board Mux Expander"; ADDED "Current-Sense Mux
    Expander" (stage 1).
  - `vehicle-systems`: ADDED "Brake Motor Current Sense" and "Brake Stroke Recorder and Bench
    Test Stroke" and "Brake Retract Time Limit" (stage 1). ADDED "Brake Zero Point by Retract
    Current", "Brake Contact Detection by Motor Current", "Learned Brake
    Contact Time", "Brake Contact Probe After Power-On", "Brake Pre-Take-Up and Standby",
    "Proportional Brake Force by PWM", "Brake Release and Retreat" and "Brake
    Time-Based Fallback" (stage 2). MODIFIED "Brake Control System" (In5 no longer the release
    reference) and "Degraded Operation on Board I/O Fault" (its brake scenario names the retract
    time bound). RENAMED +
    MODIFIED "Configurable Brake Travel Time and Hold Drive" → "Configurable Brake Travel Time and
    PWM Range" (stage 2).
  - `web-control`: ADDED "Brake Current Display and Stroke Recording" (stage 1); MODIFIED "Brake
    Tuning Card" (stage 2).
  - `web-telemetry`: ADDED "Brake Motor Current Telemetry" (stage 1); MODIFIED "Brake Position
    and Tuning Telemetry" (stage 2).
  - `event-journal`: ADDED "Brake Journal Events" (both stages).
  - `debug-logging`: ADDED "USB Brake Bench Console" (stage 1, added 2026-12-18).
- **Affected code (`master`)**
  - New: `include/BrakeCurrentSense.h`, `src/BrakeCurrentSense.cpp`,
    `include/BrakeContactLaw.h`, `test/test_brake_contact_law/test_main.cpp`.
  - Changed: `include/Constants.h`, `include/BrakeLaw.h`, `include/VehicleController.h`,
    `src/VehicleController.cpp`, `src/main.cpp` (construct and `begin()` the sense on `Wire1`),
    `include/EventJournalLaw.h`, `include/WebPortal.h`, `src/WebPortal.cpp` (telemetry +
    `/api/brake/trace`), `src/TelemetryManager.cpp`, `data/index.html`, `include/Changelog.h`,
    `platformio.ini` (`test_filter`), `test/test_brake_law`, `GPIO_PINOUT_CUSTOM_BOARD_S3.md`,
    `WEB_PORTAL_SETUP.md`.
  - USB brake bench console (stage 1): new `include/BrakeDiag.h`, `src/BrakeDiag.cpp`,
    `include/BrakeDiagLaw.h`, `test/test_brake_diag/test_main.cpp`, `tools/brake_diag.py`;
    changed `include/SteerDiag.h`, `src/SteerDiag.cpp`, `include/BrakeCurrentSense.h`,
    `src/BrakeCurrentSense.cpp`; for `brake boot` / `brake journal` (2026-12-18) also
    `include/EventJournal.h`, `src/EventJournal.cpp` (`bootInfo()`, read-only).
- **Hardware checks before the stage-1 bench** (design D2, task 0):
  - which way In5 is stuck, read on the web card (task 0.5);
  - visual check that the IBT-2 IS resistor reads "103" (10 kΩ, expected by the owner; the
    published schematics say 1 kΩ), with any other marking reported to the owner first;
  - the U2 bit map confirmed with a meter.
- **Versions.** 1.6.10 (stage 1) and 1.6.11 (stage 2), on the shared counter. `aztec` is at
  1.6.8, and the uncommitted `add-tca9554-relay-board-detection` (now in the separate worktree
  `quad-bike-control-tca9554-wt`) claims 1.6.9 (design D16).
- **Branches.** `master` only. At the next `master` → `aztec` merge the brake parts resolve to
  aztec's iBooster code; see design D17 and task 9.
- **Operators.** Both stages need the LittleFS image (download the journal first). After stage 1
  the brake motor is switched off 2 × `travel_ms` after each release (one info line per boot).
  After stage 2:
  - the zero point is found by the motor current; In5 is shown but not used;
  - the hold drive setting is gone, and the two PWM sliders appear with their defaults;
  - after each power-on the brake may touch the pads once, briefly, if the probe gate passes;
  - until a contact point is learned, the first brake application has the old full delay.
