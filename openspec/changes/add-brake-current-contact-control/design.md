# Design: add-brake-current-contact-control

## Context
**Today** (`master` 1.6.6). `applyBrake()` (`src/VehicleController.cpp:2711`) clamps the command:
below 5 % it becomes 0. `updateBrakeControl()` (`:2721-2850`) then drives the BTS7960 on X7
(RPWM GPIO7 = extend, LPWM GPIO6 = retract, 10 kHz, 8 bit) bang-bang at ±255 against a time
estimate. The estimate is `brakeRatePctPerMs(travel_ms)` from `include/BrakeLaw.h`, starts at
100 % at boot and is capped at 100 ms per step. At a non-zero target the actuator pushes with
`hold_pwm` (default 30/255). With target 0, after In5 asserts, it keeps retracting for
`BRAKE_SENSOR_OVERRUN_TIME` (1000 ms) and syncs to 0.

**Owner facts (2026-12-18).**
- The external "brake released" sensor on In5 is **broken from the factory** on this quad. There
  is no working external endstop. The owner did not say which way it is stuck.
- The actuator is cheap. At the retracted end its **own internal limit switch** cuts the motor,
  and the rod coasts a variable amount, so the zero point differs from stroke to stroke.
- The actuator's limit switches are bypassed by diodes (typical for such actuators): a switch
  that has opened still lets current flow in the opposite direction, so the rod can drive out of
  the limit.

**Brake input.** `MavlinkInterface::getBrake()` maps servo channel 2 below 1500 µs to 0–100 %
(1100 µs = 100 %, no deadband of its own). Throttle and brake share one stick. Web `set_brake` is
gated to the WEB source and calls the same `applyBrake()`. A brake target > 0 closes the throttle
(`commandThrottlePct(..., brakeCommanded)`).

**Fail-safe.** `applyFailsafe()` (`:824`) calls `brake_.stop()` once on entry. Nothing updates
the brake target while in FAILSAFE, so from the next loop `updateBrakeControl()` keeps executing
the last target.

**What a broken In5 does today** (read in code on `master`).
- `isBrakeReleased()` (`include/VehicleController.h:176-179`) returns `snap.valid &&
  snap.brakeReleased`. The bit comes from `BoardInputs` (`src/BoardInputs.cpp:188`, In5 =
  `BOARD_IN_BIT_BRAKE_LIMIT` 4, `include/Constants.h:178`). A stale snapshot reads false.
- The release path in `updateBrakeControl()` (`src/VehicleController.cpp:2724-2770`) is entered
  only when target = 0 **and** `isBrakeReleased()` **and** |error| < `BRAKE_TOLERANCE` (1 %,
  `include/Constants.h:787`). Only that path calls `brake_.stop()` for target 0 (`:2758`).

| In5 stuck | What `isBrakeReleased()` returns | What each release does |
|---|---|---|
| **not asserted** (or snapshot invalid) | always false | The move branch (`:2779-2829`) drives `setSpeed(-255)` (`:2795`) while the estimate falls. Once the estimate is within 1 % of 0, neither the release path (`:2724`) nor the hold branch (`:2831`, target ≠ 0 only) runs, so **nothing cancels the last `setSpeed(-255)`**. The motor stays commanded at full retract until the next brake target or a fail-safe `stop()` (`:824-836`). What actually stops the motor on every release is the actuator's internal limit switch. |
| **asserted** | always true (valid snapshot) | The estimate runs down at full retract as usual. When it is within 1 % of 0, the release path starts the overrun timer, keeps −255 for `BRAKE_SENSOR_OVERRUN_TIME` (1000 ms, `:2742`), then `stop()` and sync to 0. Total ≈ estimate time + 1 s, regardless of the rod. The internal switch has normally cut the motor before that. |

With a working sensor the code behaves as in the stuck-asserted row, except that a rod slower than
the estimate keeps −255 until In5 really asserts. So In5 can only **lengthen** a retraction,
never shorten it, and today the only real end of travel on this quad is the internal limit
switch. Task 0.5 reads the In5 state on the web page before the bench; the design works the same
either way (D15, D21).

**Hardware, verified in `Control_v0.PDF`.**
- **U2** (p. 2) is a PCA9557 at A2A1A0 = 100 → `0x1C`. Its lines go to the CD4051 (U1):
  INH = IO2, A = IO5, B = IO6, C = IO7. IO0, IO1, IO3 and IO4 are marked not connected. INH, A,
  B and C each have a 10 kΩ pull-up to 3V3 (R3, R4, R5, R6).
- **CD4051 (U1).** VCC (pin 16) is on **3V3** (C3 100 nF + C4 4.7 µF), VEE (pin 7) and GND
  (pin 8) on GND.
- **Mux inputs.** CH0 Analog_2, CH1 Analog_3, CH2 Analog_4, CH3 Analog_1, CH4 Analog_8,
  CH5 Analog_5, CH6 Analog_7, CH7 Analog_6. COM goes to net "Analog" (GPIO3).
- **X7 = BTS_2** (p. 1): L_IS → ADC_L → Analog_3 = **CH1**, R_IS → ADC_R → Analog_4 = **CH2**.
- **IS network** (p. 3), per IS line: 4.7 kΩ series (R43 / R44), 10 kΩ to GND (R45 / R48),
  BAV199 clamp **to 3V3 and GND** (VD12 / VD11), and 100 nF to GND (C32 / C33) at the ADC side.

**Research facts** (datasheets / web, not measured on the vehicle).
- BTS7960 IS = I_load / kILIS. kILIS is typically 8500, but only specified from 5 A (3000–14000
  at 5 A). The IS offset at zero load is typically 1 µA, at most 200 µA.
- IS carries current only while that half-bridge's high side conducts. After the RC filter the
  node reads about duty × motor current.
- IBT-2 modules reportedly carry 10 kΩ IS resistors to GND; the published schematics say 1 kΩ.
  Not checked on this vehicle.
- Actuator: ≈ 1.2 A no-load, ≈ 2.8 A at 800 N, stall current unknown, duty rating reportedly
  ≈ 3 min on / 18 min off.
- The technician (2026-12-18) says the hydraulics push the rod back under brake load.

**Free-rod bench, stage 1 (measured 2026-12-18 / 2026-12-19, firmware 1.6.10 over the USB console
D23).** Setup: a bare Control_v0 board powered only from the Mac's USB; the IBT-2 fed from a
separate bench supply (13.7 V measured on 2026-12-19; about 12 V on 2026-12-18, the owner's
estimate, not measured); a TGA-50 actuator with a **free rod** (no brake, no pads, no load);
nothing wired to In5 (it reads "not asserted", which says nothing about the quad). Recordings: one
normal stroke (0 → 100 → hold → 0), 3 test strokes, 3 full cycles (2026-12-18) and 20 full cycles
+ a pre-retract (2026-12-19), 46 full strokes in all. These facts apply to the actuator and the
sense chain on this board, **not** to the quad's brake.
- **Idle** (drive 0): 0 mV in every sample. **Hold** at 30/255 at a reached target: 0 mV for the
  whole hold. At low duty the current is not visible with this sampling.
- **Free travel at ±255** (2026-12-19, 20 cycles): extend ≈ 400 mV cold falling to ≈ 310 mV
  after 20 cycles (mean 338 mV); retract ≈ 458 → 386 mV (mean 421 mV). Per-sample noise std
  ≈ 42–50 mV. Lowest steady reading 228 mV (extend, warm cycles 13 / 16 / 17; the lowest on
  2026-12-18 was 261 mV); lowest steady retract reading 291 mV. No saturation anywhere (peak
  2024 mV).
- **Inrush:** 0.8–2.0 V peaks, the main decay done within ≈ 40–80 ms. In most strokes a
  **second, smaller bump** follows: on extend at ≈ 130–155 ms (≈ 1.4–1.9 × the running level,
  17 of 23 extends), on retract at ≈ 86–109 ms (≈ 1.5–2 ×, every retract). Both sit at the edge
  of the placeholder blankings (150 ms extend, 100 ms retract). Every stroke started at an end
  limit, so this fits the diode-section hypothesis (D5 / D21: the internal switch recloses a few
  mm out of the limit); not proven.
- **Internal limit switch at either end:** the reading collapses to **exactly 0 mV**. In 39 of the
  46 strokes (34 of the 40 on 2026-12-19) the last reading before the zero is a normal travel
  reading; in 7 (6) there is one intermediate sample of 29–99 mV, 10–20 ms before the zero. No
  false zero and no dip below 30 % of the running mean in mid-stroke in any of the 46. A −255
  stroke started already at the retract limit reads 0 mV from the first sample (3 strokes).
- **Full 50 mm stroke:** ≈ 2.24 s each way at 13.7 V (cycles 6–20: extend mean 2241.8 ms, std
  8.4, spread 29 ms; retract mean 2229.8 ms, std 6.9, spread 26 ms) → ≈ 22 mm/s; ≈ 2.67–2.77 s
  extend on 2026-12-18 at the lower supply (3 cycles). Warm-up: the first ≈ 5 cycles are slower
  (extend first-5 mean 2300.8 ms vs last-5 2243.2 ms). Implied end-point repeatability after
  warm-up ≈ 0.19 mm std / 0.65 mm spread (extend), which mixes coast, speed drift and the
  sampling granularity.
- **Supply voltage:** travel time changed by ≈ 17 % between ≈ 12 V and 13.7 V (≈ 14 % voltage
  ratio; first-3 extend means 2717 vs 2324 ms).
- **Sampling:** recorder timestamps are 10–23 ms apart (median 10, mean 11.9 ms), set by the main
  loop period, so an "N samples" rule means N × 10–23 ms.
- **Retract time bound** (D15) works: the drive stops at 2 × `travel_ms` = 3000 ms (journal
  `BRAKE I retract_bound ms=3000` / `3008`, one line per boot, from the boot retraction). No
  `ismux_fail` in the journals; the sense was valid in every status line.
- **Not measurable on this bench:** pad contact (a rise above the baseline), the contact time `C`
  and its spread, the contact-to-standby margin, force, the quad's In5 state and the IS resistor
  marking on the quad's IBT-2.

**Obstacle bench, stage 1 (measured 2026-12-19, afternoon, firmware 1.6.10 over the USB console
D23).** Setup as the free-rod bench above: bare Control_v0 on the Mac's USB (Mac on battery, B1),
IBT-2 on the bench supply at 13.7 V, TGA-50. An obstacle in front of the rod, placed **by eye**
≈ 15–20 mm from the retracted rod tip. Every stroke started at the retract limit (pre-retract
first), was a `brake test` started from the USB console, and was ended by a host script that
watched the stream and sent `brake abort` on a current rule (B3). 7 runs, 12 extend strokes.
Figures below are read off the recorder CSVs; "contact" = the first sample of the rise, read on
the raw trace. These facts are for a hard obstacle, **not** for the quad's brake.
- **Free rod at 50 % duty** (drive 128/255; the recorder's 7-bit column shows 129; 4000 ms, one stroke). The current is visible at 50 %
  (unlike 30/255): raw ≈ 73 mV in the 150–250 ms baseline window (≈ 145 mV duty-normalised),
  ≈ 84 mV mean over the stroke, single samples 35–169 mV, the level wandering up to ≈ 110–130 mV
  around 1.7 s and back. The rod did **not** reach the extend limit in 4 s. The following
  full-drive retract collapsed after **1528 ms** ⇒ ≈ 34 mm travelled at ≈ 22.4 mm/s ⇒ ≈ 8.4–8.6
  mm/s at 50 % duty, i.e. **≈ 38–39 % of the full-duty speed**: rod speed is not proportional to
  duty.
- **Duty normalisation across 100 / 50 %.** Duty-normalised free level ≈ 140–170 mV at 50 % against
  ≈ 305–350 mV at 100 % (same actuator, same day): `mV × 255 / |drive|` does **not** equalise the
  two duties here (≈ 0.5 ×). Few strokes, body not fixed in the 50 % runs.
- **Hand-held (yielding) obstacle, 50 %, 2 strokes** (actuator body not fixed; qualitative only):
  - stroke 1: raw ≈ 105 mV before contact → peak 244 mV (× ≈ 2.3, ≈ +140 mV) ≈ 55 ms after the
    first raised sample (1642 ms), then ≈ 165–235 mV;
  - stroke 2: raw ≈ 69 mV before contact → ≈ 250 mV within ≈ 60 ms of the first raised sample
    (1541 ms), then 200–290 mV, max 290 (× ≈ 3.7, ≈ +185 mV);
  - host abort ≈ 0.31–0.32 s after contact.
- **Clamped obstacle, 100 %, actuator body not firmly fixed (3 strokes; it crept ≈ 1 mm per hit,
  owner's observation).** Free level ≈ 340–350 mV (third stroke ≈ 430–470 mV, probably the body
  skewed). Contact (first raised sample) at ≈ 809 / 872 / 894 ms, moving later with each hit: the
  body creeping, not the actuator. The reading rose to 2150 / 2346 / 2583 mV over ≈ 270–420 ms;
  strokes 1 and 3 were still rising at the abort, stroke 2 peaked at 2346 mV and fell to ≈ 1450 mV
  before it (the body giving way). No saturation.
- **Actuator firmly fixed, rigid stop, 100 %, 1 stroke.** Free ≈ 340 mV; first raised sample
  597 ms, first sample above the D5 threshold 607 ms. Means of 50 ms bins from 607 ms: **949 →
  2033 → 2740 → 3123 mV**. The reading reached 2987 mV at 737 ms and the firmware saturation level
  (`BRAKE_IS_SAT_MV` 3000; 3123 mV = the ADC ceiling) at **757 ms, ≈ 150 ms after contact**. The
  script stopped on its saturation rule; the motor pushed ≈ 0.18 s after contact.
- **Same rigid fixing, 100 %, 5 strokes, host abort after 50 ms above its threshold:**
  - first raised sample 563 / 580 / 559 / 572 / 564 ms; first sample above 600 mV 563 / 580 / 573 /
    590 / 583 ms ⇒ spread 27 ms ≈ 0.6 mm, std ≈ 10 ms ≈ 0.2 mm (first-raised: spread 21 ms),
    limited by the 10–23 ms sample spacing; at 22.4 mm/s ≈ 12–13 mm of travel, so the by-eye
    15–20 mm was generous;
  - free-travel level (250 ms to contact, per-stroke means) 305–320 mV, single samples 235–379 mV;
  - peaks 1673–2392 mV, no saturation;
  - the extend drive was still on 57–93 ms after the first sample above 600 mV (last driven
    sample; the stop came within one more sample);
  - boot counter unchanged through the run (41), no USB loss.
- **Inrush and second bump** as on the free rod: the extend bump at ≈ 134–164 ms appears in every
  100 % stroke and sits inside the 150–250 ms baseline window in some of them.
- **Duty sweep, free rod** (same afternoon, same setup, no obstacle; 2 further runs, one stroke per
  duty, plus the free 50 % stroke above). Each
  stroke started at the retract limit and was a `brake test` at the test duty, followed by the
  automatic full-drive retract. The distance travelled is estimated from that retract's time until
  the current collapses to 0 at the internal limit, at the full-drive retract speed (50 mm in
  ≈ 2.23 s ⇒ ≈ 22.4 mm/s, free-rod bench above), so the speeds are **±10 % estimates**. Readings
  are raw mV on the extend channel after the 150 ms blanking; drive values are the firmware's
  (the recorder's 7-bit drive column shows 50 / 76 / 129 for 51 / 77 / 128).

  | Duty (drive) | Extend time | Extend reading, raw | Retract collapse | Distance | Speed (of full) |
  |---|---|---|---|---|---|
  | 20 % (51) | 4000 ms | ≈ 13 mV flat (single samples 7–16), no rise | none: 0 mV from the first sample | ≈ 0 | ≈ 0 |
  | 30 % (77) | 2803 ms, host abort (false) | ≈ 8–13 mV over 0–2.5 s (many samples 0), ≈ 21 mV after 2.5 s, max 55 | 447 ms | ≈ 10 mm | ≈ 3.6 mm/s (≈ 16 %) |
  | 40 % (102) | 4000 ms | ≈ 39–45 mV over 0–2 s → ≈ 48–53 mV over 2–4 s, max 141 | 1179 ms | ≈ 26 mm | ≈ 6.6 mm/s (≈ 30 %) |
  | 50 % (128) | 4000 ms | ≈ 73–105 mV (stroke above) | 1528 ms | ≈ 34 mm | ≈ 8.5 mm/s (≈ 38 %) |

  - 20 %: the retract drew **no current at all**, i.e. the rod had not left the internal retract
    switch; it did not move by more than that switch's release travel (unknown, a few mm at most).
    The host analyser's "collapse 108 ms" for this stroke is an artefact of its retract blanking,
    not a measured collapse.
  - 30 %: the stroke was ended at 2793 ms by the host's stall rule (2 × its 23 mV baseline for
    300 ms) **with no obstacle**: the free level is so small that noise and a slow drift double it.
    The D5 rule replayed on this trace did not fire (2 isolated samples above its threshold).
  - 40 %: the D5 rule replayed on this trace **fired with no obstacle** at 2728 ms (confirmed 2752
    ms): the level drifted from ≈ 31 mV raw in the 150–250 ms baseline window to ≈ 50 mV, with
    single samples to ≈ 100 mV (as at 50 %, R24).
  - Duty-normalised free level (`mV × 255 / drive`): ≈ 25–70 mV at 30 %, ≈ 95–135 mV at 40 %,
    ≈ 145–210 mV at 50 % (500 ms window means), ≈ 305–350 mV at 100 %: the normalisation fails
    more the lower the duty.
  - **Interpretation** (not a measurement): the rod starts moving somewhere between 20 and 30 %
    duty; the current is reliably visible only from about 40 %; contact cannot be searched by
    current at reduced duty (no usable baseline below 40 %, false triggers at 40–50 %); speed vs
    duty is far from proportional (≈ 0 / 16 / 30 / 38 / 100 % of full speed at 20 / 30 / 40 / 50 /
    100 % duty). **Force at each duty on pressed pads is NOT measured** (free rod only).
- **Not measured:** a hydraulic brake with pads (softer than the rigid stop; the real curve should
  lie between the "creeping" and the "rigid" cases), other supply voltages, the obstacle distance
  (by eye only), the quad's In5 state and IS resistor marking. Few strokes; the hand-held runs are
  qualitative.

**What the obstacle bench suggests for stage 2** (interpretation, not a measurement on the brake;
details at D5, D9, D13, D22 and R22–R24):
- Contact is unmistakable in the current at 100 % on a stiff stop (× 5–9 within 50–150 ms), and
  the D5 rule replayed on the traces confirms every contact 20–47 ms after the first raised sample
  (D5 notes).
- Contact repeatability ≈ 0.6 mm at one supply voltage, the same order as the free-rod end-point
  spread; the standby margin covers it many times over. Supply voltage stays the dominant error
  (R19).
- 100 % duty into a stiff stop saturates the sense in ≈ 150 ms and loads the actuator past its
  rating; force cannot be dosed by current at full duty (D13, R23). Owner decision 21
  (2026-12-19): the duty after contact is capped at `pwm_max`, default 60 %; the approach to
  contact stays at full drive.
- Rod speed is not proportional to duty, so timed moves at reduced duty cannot be scaled linearly
  (D22, R22).
- The free rod does not move at 20 % duty and the current is reliably visible only from ≈ 40 %
  (duty sweep; R21, R24). Owner decision 22 (2026-12-19): `pwm_min` default 30 %, so the stick
  maps to 30–60 % after contact (D13).
- The host loop over USB stopped the motor 57–93 ms after contact; an on-board rule at 10–23 ms
  sampling should do at least as well.

## Goals / Non-Goals
- Goals:
  - remove most of the ≈ 1 s free-travel delay **without ever touching the pads on throttle
    release** (owner revision 2026-12-18);
  - make brake force follow the stick from the first millimetre of stick travel;
  - keep the brake working when current sensing fails;
  - bound retraction time;
  - depend on no external sensor: In5 is broken on the quad, so the zero point is found by the
    retract current (owner decision 18);
  - fix the thresholds from a real recording before any current-based control runs.
- Non-goals:
  - fail-safe braking;
  - a closed-loop position or pressure sensor;
  - the buggy;
  - correcting unrelated spec drift;
  - the other mux channels (X6 / X8 / X9 IS lines).

## Decisions

### D1 — Two stages, two versions
Stage 1 (1.6.10) adds:
- the U2 driver;
- ADC sampling and telemetry;
- the stroke recorder and the bench test stroke;
- the retract time limit (owner decision 9, D15), with the `BRAKE` journal source.

The brake behaviour is unchanged **except the retract time limit**. The test stroke is a separate
bench action that bypasses the brake control while it runs.

Stage 2 (1.6.11) adds the state machine and the settings change.

The stage-1 recordings fix the numbers in D5 / D9 / D21 before stage 2 is coded, and task 4 is a
hard gate. Each flash gets its own version and changelog entry, the same as every other flashed
build in this project.

### D2 — Signal size, and why the threshold is relative
With the expected 10 kΩ IS resistor on the IBT-2, the IS current sees 10 kΩ ∥ (4.7 + 10) kΩ, and
the node is 10/14.7 of that. So the node reads I_IS × 4.05 kΩ:

| Case | Node |
|---|---|
| kILIS 8500 (typical) | ≈ 0.48 V/A |
| kILIS 3000 | ≈ 1.35 V/A |
| kILIS 14000 | ≈ 0.29 V/A |
| IS offset, worst case (200 µA) | ≈ 0.81 V |

- **No-load at full duty:** ≈ 0.57 V typical.
- **Filter:** Thevenin (10 + 4.7) kΩ ∥ 10 kΩ ≈ 5.95 kΩ with 100 nF gives a corner of ≈ 270 Hz.
  A 10 ms sample period is far below that.

The unit-to-unit spread and the offset are both of the order of the signal, so an absolute
threshold would need calibration per board. The baseline is therefore re-measured on every
stroke, and contact is a rise above it (owner decision 6).

**Hardware check.** The owner expects "103" (10 kΩ), and task 0.2 is a visual check of the
marking before the bench. With 1 kΩ the gain would drop to ≈ 0.075 V/A (no-load ≈ 90 mV), too
close to ADC noise. A different marking is reported to the owner before the stage-1 bench; no
rework plan is part of this change.

**ADC range.** At `ADC_11db` the ADC reads up to ≈ 3.1 V: ≈ 6.5 A typical, but only ≈ 2.3 A at
kILIS 3000. A saturated reading still shows the rise, so it is flagged (D4), not treated as an
error.

### D3 — U2 driver: written on direction change only
`BrakeCurrentSense` owns a `PCA9557Expander(Wire1, 0x1C)` (the existing class, no new register
code).

**`begin()`:**
1. Write the output register first: INH high = mux off, A/B/C low, unused bits low.
2. Write the configuration register `0x00`: all eight pins outputs, because the unconnected pins
   must not float.
3. Read back both registers.

Byte values (bit 2 = INH, 5 = A, 6 = B, 7 = C):

| State | Output byte |
|---|---|
| off | `0x04` |
| CH1 (L_IS, retract) | `0x20` |
| CH2 (R_IS, extend) | `0x40` |

**Selection.** Extend → CH2, retract → CH1. Stopped keeps the last channel, so the at-rest offset
is still visible. U2 is written only when the drive direction changes. That is one 3-byte write
plus a read-back, ≈ 0.6 ms at 100 kHz, and no traffic while the direction holds. The 25 ms
opto-input poll and the relay writes are unaffected.

**Settling.** The RC network sits before the mux, and the mux output only charges the ADC input,
which takes µs through the CD4051's on-resistance (spec'd at 5 V; higher at 3.3 V, not
critical). One sample after each switch is discarded (`BRAKE_IS_SETTLE_SAMPLES` = 1).

**Faults.** On a failed write or read-back mismatch: the sense is invalid, `I2C W ismux_fail
addr=0x1C err=<code>` is journaled, and a retry runs every `BRAKE_IS_RECOVER_MS` (1000 ms). The
retry calls `I2cBusRecovery::recover("ismux", err)` first. That routine acts only on bus
evidence, is rate-limited across callers, and is the only code that restarts `Wire1`.
Recovery journals `I2C I ismux_ok`. Every transaction stays bounded by `I2C_TIMEOUT_MS`
(20 ms).

**Placement.** The sense runs from `VehicleController::update()`, right before
`updateBrakeControl()`, on the drive direction of the previous iteration. Phase timing stays under
"vehicle".

### D4 — Sampling and published quantity
- Every `BRAKE_IS_SAMPLE_MS` (10 ms), `analogReadMilliVolts(PIN_ADC_IS_MUX)` is read 4 times and
  averaged. That is a few hundred µs, as for the 24 V rail. Attenuation is `ADC_11db`, attached
  the same way as GPIO9 (one throwaway `analogRead()` first).
- The primary quantity is **node mV**.
- An **amps estimate** is computed only for display, with nominal constants
  `BRAKE_IS_MV_PER_A` = 476 (10 kΩ, kILIS 8500), labelled "≈".
- A reading ≥ `BRAKE_IS_SAT_MV` (3000) is flagged saturated.
- Duty-normalised current for detection = mV × 255 / |drive|, because IS only conducts during
  the on-time (D5).

### D5 — Contact detection (owner decision 6; numbers are placeholders)
Contact is searched for **only** where touching the pads is intended: during a brake command
(TAKEUP) and in the boot probe (PROBE, D8). Every search runs at **full drive** (+255) until
contact (owner decisions 13 / 14).

The timed pre-take-up never searches and does not watch the current for contact (owner decision
15). It only measures and stores a baseline.

**A — Fresh baseline** (probe; brake command with the rod at the zero point (D21); any search with
no stored baseline):
1. **Blanking.** Ignore `BRAKE_IS_BLANK_MS` (150 ms) for motor inrush, the mux switch and the
   filter.
2. **Baseline.** Average the next `BRAKE_IS_BASE_MS` (100 ms, 10 samples) of duty-normalised
   current, and store it.
   - Baseline < `BRAKE_IS_MIN_BASE_MV` (60) → `bad_base`, a dead signal.
   - Baseline saturated → also `bad_base`.
3. **Contact.** Normalised current ≥ baseline × `BRAKE_CONTACT_RATIO` (1.4) **and** ≥ baseline +
   `BRAKE_CONTACT_MIN_RISE_MV` (100) for `BRAKE_CONTACT_CONFIRM` (3) consecutive samples (30 ms).
   The contact time is the first of the three samples.
4. **Search limit.** The end of the stroke by the time estimate (`travel_ms` at full drive from
   the zero point, owner decision 7). Reaching it is `no_rise`.

**Diode section (hypothesis, D21).** The first part of an extend out of the retract limit runs
through the bypass diode until the internal switch recloses. The motor sees ≈ 0.7 V less, so it
runs slightly slower, and the reclosing switch may leave a small step or spike in the current.
If the step falls after `BRAKE_IS_BLANK_MS`, it would land in the baseline window; then the
blanking is lengthened to cover it. The stage-1 recording (task 4.6) confirms or refutes this.

**B — Stored baseline** (any brake-command search that does not start at the zero point: from
STANDBY, or mid-stroke per D11, when a baseline is stored):
- The stored baseline is the normalised baseline from the latest PRETAKEUP or mode-A stroke since
  boot. It is invalidated together with the sense (`is_fault`).
- Only `BRAKE_IS_RESTART_BLANK_MS` (40 ms, placeholder) of start-up inrush is ignored. Steps 3
  and 4 then apply against the stored baseline.
- The gap from STANDBY is only the margin (≈ 250 ms at `C` ≈ 1000 ms, D9). A fresh baseline
  (150 ms blanking + 100 ms window) would use it all up, so the stored one is used.
- **Early contact.** A search from STANDBY that confirms contact on the first
  `BRAKE_CONTACT_CONFIRM` samples after the restart blanking means the rod was already at the
  pads, so the margin is too small or the brake has changed.
  - The PWM switch happens normally.
  - The measurement is not learned.
  - The learned point is invalidated (reason `early`, D7).
  - With the pre-take-up watch struck, this is the only firmware-side indication of a margin that
    is too small (R2).

Mode A needs 250 ms of free travel. The owner's "two thirds of the stroke" is ≈ 1000 ms of 1500,
so this fits.

**Stage-1 gate.** Task 4 replaces every number in this section with values read off the
recordings, including the restart blanking. If the recordings show no clean rise at pad contact,
stage 2 must not start as written (open question Q2).

**What the free-rod bench (2026-12-19, Context) says about each placeholder.** No number is
changed; pad contact was not available.
- `BRAKE_IS_BLANK_MS` 150: covers the inrush itself (≈ 40–80 ms), but the second bump on extend
  lands at ≈ 130–155 ms, at or just past the edge. Ten baseline samples with one bump sample of
  ≈ 1.5 × level would raise the baseline by ≈ 5 %. The data suggests ≈ 170–200 ms; fixed at §4.3
  / §4.9 with the vehicle recording.
- `BRAKE_IS_BASE_MS` 100 (≈ 8–10 samples at the real 10–23 ms): with ≈ 45 mV per-sample noise the
  baseline mean is good to ≈ ±15 mV. Free-travel baseline 310–410 mV at +255.
- `BRAKE_IS_MIN_BASE_MV` 60: free-travel readings never went below 228 mV at full drive, so 60
  leaves room; not contradicted.
- `BRAKE_CONTACT_RATIO` 1.4 / `BRAKE_CONTACT_MIN_RISE_MV` 100 / `BRAKE_CONTACT_CONFIRM` 3: at a
  baseline of ≈ 320 mV, 1.4 × is a rise of ≈ 130 mV ≈ 3 noise std per sample, and 3 samples in a
  row make a false trigger on noise unlikely. The second bump (≈ 1.4–1.9 ×, 1–2 samples) would
  pass ratio and delta for a sample or two, so it must stay inside the blanking. Whether a real
  pad contact rises that much is unknown (Q2).
- Duty normalisation: at 30/255 the reading is 0 mV, so `mV × 255 / |drive|` cannot be checked at
  low duty; normalisation across 100 / 50 % is still open (§4.3).
- `BRAKE_IS_RESTART_BLANK_MS` 40: a start from the end limit needs ≈ 40–80 ms for the inrush; a
  mid-stroke restart (no diode section) was not recorded. 40 ms may be short; §4.3a decides.
- Detection timing: with samples 10–23 ms apart, the 3-sample confirm takes 30–70 ms, not 30 ms.

**What the obstacle bench (2026-12-19, afternoon, Context) says.** No number is changed; a rigid
stop is not a brake. The mode-A rule exactly as written (150 ms blanking, baseline = mean of the
duty-normalised samples in 150–250 ms, ratio 1.4 **and** +100 mV, 3 consecutive samples, contact
= the first of the three) was replayed on every extend trace:

| Run | Stroke | First raised sample (ms) | D5 contact, first of 3 (ms) | D5 confirmed (ms) | Confirm after first raised |
|---|---|---|---|---|---|
| rigid, 100 % | 1 | 563 | 563 | 588 | 25 ms |
| rigid, 100 % | 2 | 580 | 580 | 600 | 20 ms |
| rigid, 100 % | 3 | 559 | 559 | 583 | 24 ms |
| rigid, 100 % | 4 | 572 | 572 | 603 | 31 ms |
| rigid, 100 % | 5 | 564 | 583 | 605 | 41 ms |
| firmly fixed, 100 % (saturating) | 1 | 597 | 607 | 637 | 40 ms |
| body creeping, 100 % | 1 | 809 | 809 | 829 | 20 ms |
| body creeping, 100 % | 2 | 872 | 892 | 919 | 47 ms |
| body creeping, 100 % | 3 | 894 | 894 | 921 | 27 ms |
| hand-held, 50 % | 1 | 1642 | 1642 | 1662 | 20 ms |
| hand-held, 50 % | 2 | 1541 | 1541 | 1564 | 23 ms |
| free rod, 50 % | — | (no obstacle) | **1714 (false)** | 1744 | — |

- At 100 % every contact was detected, 20–47 ms after the first raised sample; the D5 contact
  time is the first raised sample or one sample (≤ 20 ms ≈ 0.4 mm) after it. No false trigger in
  the free-travel part of any 100 % stroke. The D5 contact times of the 5 rigid strokes spread by
  24 ms (559–583).
- At 100 % the rise is far beyond the thresholds (× 5–9 within 50–150 ms on a stiff stop; the
  threshold was 456–526 mV normalised), so ratio 1.4 / +100 mV / 3 samples is not marginal there.
- At 50 % (not a planned search duty, D10) both contacts were detected, but the rule **also fired on
  the free rod** at 1714 ms: the free level drifted from ≈ 73 mV raw in the baseline window to
  ≈ 110–145 mV later in the stroke (× 1.5–2), past both 1.4 × and +100 mV normalised. At reduced
  duty a baseline taken at the start of the stroke does not hold; any future search below full
  drive would need a different baseline (sliding, or re-taken) and was not designed for (R24).
  The duty sweep (Context) adds: on the free rod the rule fired falsely at 40 % too (2728 ms), did
  not fire at 30 % only because the reading stayed within ≈ 0–55 mV raw, and had nothing to see at
  20 %; below ≈ 40 % there is no usable baseline at all (R21).
- `BRAKE_IS_BLANK_MS` 150: the extend bump at ≈ 134–164 ms appeared in every 100 % stroke and fell
  inside the baseline window in some; it raised the baseline by a few % and did not disturb the
  detection. The 170–200 ms suggestion of the free-rod notes stands.
- `BRAKE_IS_MIN_BASE_MV` 60: the lowest normalised baseline was 145 mV (50 %); at 100 % 325–376 mV.
- `BRAKE_IS_SAT_MV` 3000: reached ≈ 150 ms after contact on the rigid stop at 100 % (D13 note, R23);
  a mode-A search confirms long before that.
- Duty normalisation: does not equalise 100 / 50 % on this rig (Context); detection at full drive
  does not depend on it.

### D6 — State machine (stage 2)
Inputs, sampled every loop: the brake command `B` (% after `applyBrake()`, 0 below 5 %), the
throttle command `T` (MAVLink: `getThrottle()`, already 0 inside `RC_THROTTLE_DEADBAND`; WEB:
`webThrottleDemandPct_`), the zero-point state (D21), the sense sample, `millis()`. In5 is not an
input. In FAILSAFE neither input
is refreshed, so the machine keeps acting on the last values (D18). "Learned" means that a valid
learned contact time `C` exists (D7), and `S = C − margin(C)` is the standby time (D9).

| State | Drive | Leaves when |
|---|---|---|
| RELEASED | 0 | Falling edge of `T` with learned and zero kind `current` → PRETAKEUP; otherwise stays (owner decision 11, D21). `B` > 0 → TAKEUP (mode A). Boot probe gate (D8) → PROBE. |
| PROBE | +255, mode-A search | Contact → learn, RETREAT. No rise / bad base / abort → RETREAT (no learned point). `B` > 0 → TAKEUP, continuing the same search. |
| PRETAKEUP | +255 **by time** for `S` ms from the zero point; baseline measured and stored; no contact monitoring | `S` reached → STANDBY. `B` > 0 → TAKEUP (D11). `T` > 0 → RETREAT. |
| STANDBY | 0 | `B` > 0 → TAKEUP (mode B, full drive). `T` > 0 → RETREAT. Neutral for `BRAKE_STANDBY_TIMEOUT_MS` (5000, owner) → RETREAT. |
| TAKEUP | +255 until contact | Contact → APPLY (learn per D7). Search limit → fallback (D14). |
| APPLY | +PWM(B) (D13) | `B` = 0 → RELAX. |
| RELAX | 0 for `BRAKE_RELAX_MS` (200), then −255 for margin(C) (`BRAKE_RELEASE_BACKOFF_MS`, 100, without learned) | Done → STANDBY if learned, else RETREAT. `B` > 0 → APPLY. `T` > 0 → RETREAT. |
| RETREAT | −255 on CH1 until the retract current collapses (D21), or the time bound (D15) | Collapse → RELEASED, zero `current`. Bound, no current seen → RELEASED, zero `time` (or fallback `no_retract`, D21). Bound, current seen → RELEASED, zero `unknown`, `retract_timeout`, invalidate. `B` > 0 → TAKEUP (D11). |
| TIMEBASED | today's logic (D14) | — |

**Edges and timers.**
- Pre-take-up starts on the throttle **falling edge**, not on the level, and only from RELEASED
  (rod at a zero of kind `current`), so the timed move always starts from a confirmed zero.
- A falling edge during RETREAT is latched and served on reaching the zero point, if `T` is still
  0, the zero is of kind `current`, and nothing else happened.
- After the 5 s retreat the rod stays at the zero point until the next brake command or the next
  falling edge.
- The 5 s timer counts from the later of entering STANDBY and the end of the last brake (owner
  decision 5).
- On the WEB source, `setInputSource(WEB)` zeroes the web throttle. That counts as a falling edge
  only if the demand was > 0.

**RELAX** (owner decision 4) relies on the hydraulics pushing the rod back to roughly the contact
point while the motor is off. With R_EN / L_EN tied to 5 V and both inputs low, the BTS7960 turns
both low sides on, so the motor terminals are shorted: dynamic braking, not coast (inferred from
the datasheet). This slows the push-back but does not stop it. The timed retract of margin(C)
then places the rod at standby, relative to the contact just found (D9).

**Boot.** The state starts in RETREAT with zero kind `unknown` (the position is unknown; today's
estimate also starts at 100 % and retracts). A quad parked released is already at the internal
limit, so the boot retreat normally sees no current and ends by the bound with zero kind `time`
after 2 × `travel_ms` (3 s). If the probe gate (D8) passes once RELEASED is reached, PROBE
follows.

**Position estimate.** The time-based estimate (`brake_pct`, `BrakeLaw.h` rate) keeps running in
every state and is set to 0 whenever a retreat ends (D21). After a RELAX it is set to the nominal `S`. D11 and
D14 use it.

**Remaining delay.** With a learned point, a brake command from STANDBY reaches the pads after
about margin(C) at full drive, ≈ 0.25 s at `C` ≈ 1000 ms (≈ 0.375 s at `C` = 1500 ms), instead
of the whole free travel (≈ 1 s). This is an
estimate; bench task 10.3 measures it. Without a learned point the first application has the full
delay, as today (owner decision 11).

### D7 — Learned contact time
**Definition.** `C` = time at full drive (+255) from the start of the extend at a zero point
(D21) to pad contact, in ms. The coast past the internal limit switch at the preceding retreat,
and the slower diode section at the start of the extend, are inside `C`, so their variation is
part of the spread of `C` (R15).

**Storage: RAM only.**
- The probe re-learns it after every power-on.
- A stored NVS value could be stale after pad wear, bleeding or a mechanical adjustment. A stale,
  too-long value is exactly what makes the timed pre-take-up touch the pads.
- Cost: after a reboot without a successful probe, the first brake application has the full
  delay. It learns `C` only if it started from a `current` zero; after a parked boot (zero
  `time`) the second application learns it (D21).

**Learned from.** A stroke is a learning stroke when it **started at a zero of kind `current`**
(D21) and its whole path since then was an **uninterrupted full-drive extend**. That covers:
- the boot probe, with the special rule for a boot zero of kind `time` (D8);
- a TAKEUP from RELEASED;
- a TAKEUP continuing from PRETAKEUP, including the first brake from a STANDBY reached by a
  pre-take-up. In that case `C` = `S` + the gap time.

**Not learned from** (the contact is still used for the PWM switch):
- any stroke from a zero of kind `time` or `unknown`, except the boot probe (conservative: the
  rod may not have been at the internal limit, or the retract signal may be dead);
- a STANDBY reached by RELAX, which is a relative move with a retract-speed error;
- a TAKEUP started during RETREAT;
- early contacts (D5 B).

**Valid range.** `BRAKE_CONTACT_MIN_MS`–`travel_ms`. `BRAKE_CONTACT_MIN_MS` = 250 + 150 + 100 =
500 ms (margin floor + blanking + baseline), so that a pre-take-up can always measure the baseline. A
measurement outside the range is not stored.

**Update.** A new measurement within ±`BRAKE_CONTACT_JUMP_PCT` (25 %) of `C` replaces it.

**Invalidation** (journal `BRAKE W contact_invalid reason=<r>`; afterwards no pre-take-up until
the next learning stroke):

| Reason | Trigger |
|---|---|
| `jump` | a measurement outside ±25 %; it is also not adopted, and the next valid learning stroke sets `C` afresh |
| `fallback` | any fallback entry (D14) |
| `retract_timeout` | retract current seen but never collapsed, so the zero reference is lost (D21) |
| `early` | an early contact from STANDBY (D5 B) |

A reboot also clears `C`.

**Error accumulation is bounded.**
- `C` is only ever derived from full-drive paths that start at a current-confirmed zero.
- Every brake application re-finds the real contact by current, and the post-release standby is
  placed relative to that fresh contact. The retract-speed error therefore applies to one cycle
  only.
- Every retreat re-zeroes the time estimate at the zero point. The zero itself varies by the
  coast (R15); that variation is not accumulated, because every retreat ends at the internal
  switch again.
- The retract is load-assisted, so a post-release standby probably errs toward a bigger gap
  (inferred; bench task 10.4).

### D8 — Boot probe (owner decision 10b; gate = owner decision 12)
**When.** Once per boot, right after the boot RETREAT has reached RELEASED with a zero of kind
`current` or `time` (D21), not after a `retract_timeout`. All gate conditions must hold; otherwise it is skipped
(`BRAKE I probe_skip reason=<first failed condition>`) and there is no learned point.

**What exists on `master` to judge "stationary"** (checked in code):
- `esp_reset_reason()` is already used by `EventJournal` (`src/EventJournal.cpp:256`).
- `SpeedSensor::getPulseTotal()` counts pulses since boot.
- CAN RPM, tested against `ENGINE_HOURS_MIN_RPM` (300). `isEngineRunning()` (≥ 1500) is above
  idle and is not used.
- `RelayController::getIgnitionState()`: the quad's ignition / ECU line goes through these
  relays.

None of these proves standstill (R7).

**Gate (owner decision 12, option (a); all required):**
1. The reset reason is `ESP_RST_POWERON`.
2. The current sense is valid.
3. `getPulseTotal()` is 0 since boot.
4. The ignition relay state is OFF, and no valid CAN RPM ≥ 300.
5. `B` = 0 and `T` = 0.
6. Less than `BRAKE_PROBE_WINDOW_MS` (30 s) has passed since boot.

There is no gear condition and no web button.

**Probe.**
- +255 with the mode-A search, limited to the end of the stroke.
- Full drive, because `C` must be a full-drive time.
- The vehicle is stationary, so the touch at full speed is harmless.

**After.**
- On contact: RETREAT to the zero point. The vehicle is never left braked.
- **Adopting `C`** (conservative, D21):
  - boot retreat ended with zero `current` → the measured time becomes `C` at once;
  - boot retreat ended with zero `time` (the normal case: a quad parked released is already at
    the internal limit, so no retract current flows) → the measured time is held provisionally
    and becomes `C` only when the probe's own RETREAT ends with zero `current`. That retreat starts
    far from the limit, so a collapse proves the retract signal works, which means the boot
    retreat really did start at the internal limit and the probe started from the true zero;
  - probe retreat without a collapse → `probe_fail reason=no_zero`, nothing learned.
- Journal `BRAKE I probe ms=<C> base_mv=<n>` when `C` is adopted.
- **No rise / bad baseline:** journal `BRAKE W probe_fail reason=<no_rise|bad_base>` and RETREAT.
  The fallback is **not** latched; there is simply no learned point (owner decision 10). The
  first real brake application runs its own search and latches a fallback if that also fails
  (D14).
- **Abort** during the probe — `T` > 0, any speed pulse, a sense fault, or an input-source
  change: stop, RETREAT, `probe_fail reason=aborted`.
- A brake command during the probe turns it into a normal TAKEUP, and the contact found is
  learned.

### D9 — Standby point and margin (owner decision 1)
- `margin(C) = max(BRAKE_STANDBY_MARGIN_MS, BRAKE_STANDBY_MARGIN_PCT × C)` =
  max(**250 ms**, **25 %** of `C`).
- **Owner-requested larger starting margin (2026-12-18).** The owner worries about pads rubbing
  while the rod waits near them and prefers a safer gap over the shortest delay. He gave no
  number; 250 ms / 25 % were chosen by the implementer (was 120 ms / 12 %) and are bench-tunable
  from the stage-1 recordings.
- At the nominal 20 mm/s, 250 ms ≈ 5 mm. The 25 % term covers the rod-speed spread (±10 % with
  battery voltage, owner, plus a few % with load and temperature) with roughly double room. For
  `C` above 1000 ms the 25 % term governs (`C` = 1500 → 375 ms ≈ 7.5 mm).
- PRETAKEUP: STANDBY = the zero point + `S = C − margin(C)` ms at full drive.
- **The margin must cover the zero-point spread** (owner: overrun is covered by the margin). `C`
  is measured from a zero that varies with the coast past the internal switch (R15), so
  `BRAKE_STANDBY_MARGIN_MS` is set from the stage-1 repeat test (task 4.7): at least
  (max − min of `C` over ≥ 20 runs, cold / warm, low / high battery) + 60 ms. The 60 ms
  allowance covers the contact detection lag (3 samples) and one sample of timing jitter. If the
  needed margin exceeds ≈ 40 % of `C`, the pre-take-up saves little; that is reported to the owner
  before stage 2 (task 4.8).
- After a release: STANDBY = the contact just found − margin(C), by the RELAX timed retract.
- Both numbers are bench-tunable constants. The stage-1 repeat test (task 4.7) gives the real
  spread of `C`. Stage-2 bench task 10.3 checks for no peck and
  no drag.
- A larger margin means a longer delay; a smaller one risks a peck or rubbing at standby (R2).
  The owner chose the safer side: remaining delay ≈ 0.25 s at `C` ≈ 1000 ms instead of ≈ 0.12 s
  with the earlier 120 ms / 12 %, still well below today's ≈ 1 s.
- **Free-rod bench (2026-12-18 / 19, Context).**
  - **Supply voltage dominates.** Travel time changed by ≈ 17 % between ≈ 12 V and 13.7 V. On the
    quad the bus moves between ≈ 12.4 V (engine off) and ≈ 14.2 V (running), so a `C` learned at
    one voltage can be ≈ 15 % off at the other; the worst case is the first pre-take-up after an
    engine start with `C` learned engine-off (rod faster than learned → closer to the pads). The
    25 % term covers this; the earlier 12 % would not have. This is the main reason the larger
    margin matters (R19). The owner's ±10 % above is too small for this actuator.
  - **End-point spread is small at one voltage.** After warm-up the full-stroke time to the
    internal switch varied by 29 ms (std 8.4 ms) over 15 cycles, ≈ 0.65 mm; the first ≈ 5 cold
    cycles were ≈ 2.5 % slower. This is a free rod, end to end; the spread of `C` to the pads
    (§4.7) is not measured, so the 250 ms floor and the 25 % stay as they are.
  - Possible later improvement (not in this change): scale the timed pre-take-up `S` by the
    measured supply voltage, if the quad measures the motor supply (not checked).
- **Obstacle bench (2026-12-19, afternoon, Context).** Contact with a rigid stop, from the retract
  limit at 100 % and 13.7 V, repeated within 27 ms (≈ 0.6 mm; std ≈ 10 ms ≈ 0.2 mm) over 5 strokes,
  21–24 ms by the first raised sample or the D5 contact time. This is the spread of a `C`-like
  time at one voltage, the same order as the free-rod end-point spread (29 ms), and well inside
  the 250 ms floor; the "spread + 60 ms" rule would ask for ≈ 90 ms. Supply voltage (≈ 15 % between
  engine off and running, R19) remains the term that sizes the margin. Not changed: 5 strokes, a
  rigid stop instead of pads, one voltage.

### D10 — Slow approach: struck by the owner (2026-12-18)
The draft proposed dropping to 50 % duty just before the learned contact on long take-ups. The
owner struck it, together with any reduced-duty approach from STANDBY (owner decisions 13 / 14).
Every take-up runs at full drive until contact, so a take-up from the zero point reaches the pads at
full drive, the same as today (R13). No constants, law function, test or bench item remain for
it.

### D11 — PROPOSED (implementer): brake command between zero and contact
A brake command during PRETAKEUP or RETREAT finds the rod between the zero point and the pads. With
the slow approach gone, one rule covers it: extend at full drive at once, searching for contact.

| Situation | Search |
|---|---|
| a stored baseline exists | mode B (restart blanking, stored baseline) |
| no stored baseline | mode A from where the rod stands |

Mode A taken this close to the pads may take its baseline near them and then fail with `no_rise`
(R4). That only happens before the first pre-take-up or zero-point stroke since boot, for example a
brake during the boot retreat.

Learning follows D7: a continuation of a PRETAKEUP is a learning stroke; a take-up started during
RETREAT is not. Time-based gap closing and the band table of the earlier draft are removed.

### D12 — Stick deadband (owner decision 16); pre-take-up watch struck
- **Deadband (accepted by the owner).** In APPLY the drive is updated only when `B` moved by ≥
  `BRAKE_STICK_DEADBAND_PCT` (2 %) from the value in use, or `B` returned to 0.
- **Passive current watch during PRETAKEUP: struck by the owner** (decision 15). The pre-take-up
  is a pure timed move.
  - It still measures and stores the baseline for mode B. That is not part of the struck feature.
  - There is no contact detection, no stop and no invalidation from it.
  - The former invalidation reason `pretakeup_contact` is removed.
  - A margin that is too small shows up only as a peck or drag found on the bench, or as an
    early contact at the next brake application (D5 B, R2).

### D13 — PWM law and settings
- `PWM(B) = pwm_min + (B − 5) / 95 × (pwm_max − pwm_min)` in **% duty**, for B in 5–100 %.
  `drive = round(PWM × 255 / 100)`.
- Settings:

  | Key | Meaning | Range | Default |
  |---|---|---|---|
  | `pwm_min` | lightest brake | 5–100, ≤ `pwm_max` | 30 |
  | `pwm_max` | full brake | `pwm_min`–100 | 60 |

- Both are % of duty, so the web label says "% ШІМ" / "% duty". The 0–255 scale never appears in
  the UI. (Not to be confused with 1.6.10's `hold_pwm` 30, which is on the 0–255 scale, ≈ 12 %.)
- **`pwm_min` default 30 % (owner decision 22, 2026-12-19; was 20 %, a guess).** Reason: the
  duty sweep on the free rod (Context) — at 20 % the rod practically did not move (the following
  retract drew no current), at 30 % it moved at ≈ 3.6 mm/s (≈ 16 % of full speed). 30 % is
  driven as `round(30 × 255 / 100)` = 77 (the firmware's test stroke drove 77 for 30 %).
- With both defaults the stick maps 5–100 % to **30–60 %** duty, ≈ 0.32 % duty per stick %
  (`30 / 95`); B = 50 % gives ≈ 44 %.
- **Residual risk of `pwm_min` 30:** it may still be more than a light brake needs (a jolt at
  the first stick movement), or it may not hold the pads against the hydraulics at all; force at
  the pads at any duty is unmeasured (free rod only). Checked on the vehicle in §10.4 / §10.11;
  tune from the card.
- **Ranges and steps unchanged and coherent:** `pwm_min` 5–100, `pwm_max` `pwm_min`–100, both
  sliders 5–100 in steps of 5, and min ≤ max is checked in the firmware and on the page; the
  defaults 30 / 60 are multiples of 5 with min < max. The lower end of 5 % is kept although the
  sweep shows ≤ 20 % does not move the free rod: such values are allowed but useless, and the
  help text says so (tasks 6.2). Raising the lower bound is not part of decision 22.
- **`pwm_max` default 60 % (owner decision 21, 2026-12-19).** Fixed now, without waiting for
  vehicle measurements; the owner chose it over "measure on the vehicle first", "100 % but short"
  and "limit by current". Reason: the obstacle-bench note below (R23). It stays a persisted
  setting with the range `pwm_min`–100, unchanged: 100 remains reachable from the card if the
  vehicle check (§10.4 / §10.11) shows the brake is too weak. With the defaults the stick maps
  5–100 % to 30–60 % duty (`pwm_min` 30, decision 22, above).
- **Only the duty after contact is capped.** `pwm_max` enters only PWM(B), i.e. APPLY and the
  TIMEBASED hold. Every move to contact keeps full drive (+255): the search from the zero point,
  from standby and mid-stroke (D5, D10, D11), the timed pre-take-up (D9), the boot probe (D8) and
  the TIMEBASED moves to position (D14). The bench test stroke (D20) bypasses the brake control
  and is not limited by `pwm_max` either.
- **Accepted risk** (stated to the owner): braking may turn out weaker than today's, and this
  would only show on the vehicle (§10.4, §10.7, §10.11). For comparison, today (1.6.10) a full
  stick drives +255 until the time estimate reaches 100 % (so the pads see full drive for the rest
  of the travel time after contact) and then holds at 30/255 (12 %); stage 2 gives 60 % at most
  after contact, but for as long as the stick is held.
- `travel_ms` (1000–3000, default 1500) stays. It is used by the fallback estimate, the search
  limit, the probe limit, `C`'s upper bound and the retract limit (2 ×).
- `hold_pwm`: the key stays in NVS, unread, and is not migrated.
- An old cached page sending `set_brake_hold_pwm` gets "Brake hold setting removed - use brake
  PWM min / max".
- No free-travel setting, and no other new web settings. The margin, the probe gate and every
  detection number are compile-time constants.

**Obstacle bench (2026-12-19, afternoon, Context): what happens after contact.** On a rigid stop at
100 % duty the reading went 949 → 2033 → 2740 → 3123 mV in 50 ms bins and reached the saturation
level ≈ 150 ms after contact; the ADC was then pinned and the motor current was past the
actuator's rated ≈ 2.8 A at 800 N (≈ 3 V is ≈ 6.5 A at nominal gain, D2). Two consequences:
- **The duty must come down at contact.** The design does this only through the stick: TAKEUP
  ends at contact and APPLY drives PWM(B) at once. With `pwm_max` 100 (the earlier default) a full
  stick kept 100 % into the pads until the heat cap, 5 s later (D15). The brake's hydraulics are
  softer than the rigid stop, so the real curve should lie between the bench's "creeping" and
  "rigid" cases, but a full stick was a stall-level load for up to 5 s. **Resolved by owner
  decision 21 (2026-12-19): `pwm_max` default 60 %** (above); the heat-cap time is unchanged (R23).
- **Force cannot be dosed by current at full duty**: the sense saturates within ≈ 150 ms on a
  stiff stop. The design does not dose by current (PWM(B) is open loop) and does not plan to; the
  current is used only for contact and zero detection.

**Duty vs speed.** On the free rod the speed was ≈ 0 / 16 / 30 / 38 % of the full-duty speed at
20 / 30 / 40 / 50 % duty (duty sweep, Context; ±10 %). PWM(B) sets force at the pads, not a
speed, so the law itself does not rely on timing; but the earlier default `pwm_min` 20 did not
move the free rod at all, which is why decision 22 raised it to 30. The duty-normalised current
falls with the duty (≈ 0.5 × the full-duty level at 50 %, less below), so the APPLY current
cannot be compared across duties. §10.4 tunes `pwm_min` on the vehicle (R22).

### D14 — Fallback (owner decision 7)
**Triggers** (`brake_fb` reason; the boot probe never triggers one, D8):

| Reason | Trigger | Latched |
|---|---|---|
| `is_fault` | U2 write / read-back failed, sense invalid | No — clears when the sense is valid again; zero and contact detection resume from the next retreat |
| `bad_base` | baseline below minimum or saturated in a brake-command search | Until reboot |
| `no_rise` | brake-command search limit reached without contact | Until reboot |
| `no_retract` | a retreat expected to draw current (D21) saw none before the bound: dead retract signal | Until reboot |

**Sense validity.** "Sense invalid" means only the I2C side (U2 write / read-back). Zero current
is a normal reading on the retract channel, so it is never a validity failure. A dead analog
signal is caught by the use: `bad_base` on the extend channel, `no_retract` on the retract
channel.

- Every fallback entry invalidates `C` (D7), so there is no pre-take-up in the fallback.

**With a brake command, no rise.** The search has run at full drive to the end of the stroke, so
the brake is fully applied and the estimate reads 100 %. The time-based mode then takes the rod
to the commanded position.

**TIMEBASED mode** is today's algorithm with the stick still dosing (owner decision 7):
- B → target position by time at ±255;
- once at the target, the hold uses the stick PWM law (D13);
- a release retracts to the time bound (D15), silently, with zero kind `time`, as in stage 1; no
  zero detection, no In5;
- the heat cap as in normal mode.

It is **not** "always a full brake".

**Journal.** `BRAKE W fallback reason=<r> base_mv=<n> ms=<search ms>` once per entry, and
`BRAKE I fallback_end` when `is_fault` clears.

### D15 — Heat cap (stage 2) and retract limit (stage 1)
**Heat cap** (owner decision 8: 50 % after 5 s accepted on 2026-12-18 as starting values,
bench-tunable).
- While APPLY drives above `BRAKE_HEAT_CAP_PCT` (50 %) for `BRAKE_HEAT_AFTER_MS` (5000)
  continuously, the duty is capped at 50 %.
- The cap holds until B maps to ≤ 50 % or returns to 0, and the timer then restarts.
- Journal: `BRAKE I heat_cap pwm=<before> ms=<held>`.
- On a steep slope 50 % might not hold the vehicle; bench task 10.7 checks this (R6).
- **With `pwm_max` 60 (decision 21, D13) the cap now acts on a narrow band only.** With
  `pwm_min` 30 (decision 22) PWM(B) exceeds 50 % only for B above ≈ 68 % (`5 + 95 × 20 / 30`),
  and the cap then lowers 51–60 % to 50 %, at most 10 points. It still matters if the owner raises `pwm_max` from the card. Not redesigned;
  noted for §4.9 / §10.7: whether 50 % / 5 s is still wanted next to a 60 % ceiling, or should
  move (e.g. a lower cap) once the vehicle temperatures are known.

**Retract time bound** (owner decision 9, **stage 1**, firmware 1.6.10), redesigned for a quad
without a working In5. Every retraction toward target 0 ends at the latest
`BRAKE_RETRACT_LIMIT_FACTOR` × `travel_ms` (2 × = 3000 ms at default) after it started. The real
end of travel is the internal limit switch, so by then the motor has long been cut.

**Stage 1 — the bound is a normal, silent stop.** With In5 stuck not asserted it ends **every**
release, so it cannot be a warning:
- at the bound: `stop()`, estimate 0, nothing driven until the next non-zero brake target;
- console debug line every time; one `BRAKE I retract_bound ms=<n>` per boot, the first time, so
  the journal shows that In5 never asserted (one line per boot is cheap and documents the dead
  sensor; implementer's choice);
- **In5 stuck asserted:** the existing release path runs first (estimate within 1 % of 0 → 1000 ms
  overrun → stop), which is always before the bound. Behaviour is exactly today's; no journal
  line;
- **In5 working:** today's path, plus the bound as a cap if the sensor asserts very late;
- the existing In5 code path stays as it is: harmless if the sensor works, not relied on.

**Stage-1 implementation.**
- The pure check `brakeRetractTimedOut(startMs, nowMs, travelMs)` (wrap-safe) goes into
  `BrakeLaw.h` and is tested in `test_brake_law`.
- `VehicleController` records the start when a retraction toward target 0 begins (restarted at
  each new start), and calls `stop()` once at the bound. This removes the old path where the
  estimate reached 0 and the −255 stayed on for ever.
- The journal source `JSrc::BRAKE` is added in stage 1, after `RTC` and before `COUNT`, exactly as
  on `aztec`.

**Free-rod bench (2026-12-19).** Observed working: the boot retraction stopped at 3000 ms
(`BRAKE I retract_bound ms=3000`, one line per boot). The rod's full retract took ≈ 2.23 s at
13.7 V and ≈ 2.6–2.7 s at ≈ 12 V, so the default `travel_ms` 1500 (bound 3000 ms) still leaves
≈ 0.3 s of room at the lower voltage; a colder or lower-voltage actuator could come close (R14).

**Stage 2.** The same bound limits RETREAT and the TIMEBASED retraction; In5 is not read. What
reaching the bound means is decided by D21: silent zero `time`, fallback `no_retract`, or the
warning `BRAKE W retract_timeout` (current seen, never collapsed), which also invalidates `C`.

The bounded retraction also makes the existing vehicle-systems scenario "Brake limit sensor
unavailable" true; it is MODIFIED to name the bound instead of `BRAKE_FULL_TRAVEL_TIME`.

### D16 — Version numbers
- `master` has `FIRMWARE_VERSION "1.6.6"` (`include/Constants.h:1158`). `aztec` has "1.6.8".
- The uncommitted `add-tca9554-relay-board-detection` (worktree `quad-bike-control-tca9554-wt`)
  claims 1.6.9.
- So this change assumes **1.6.10** (stage 1) and **1.6.11** (stage 2), checked with
  `git grep '1\.6\.1[01]' master aztec` (no hits on 2026-12-18).
- Task 0.3 re-checks this before coding.

### D17 — Branches
`master` only. `aztec` replaced the service brake with the iBooster (1.6.0); there its X7 BTS7960
is the **parking brake**, on the same mux channels CH1 / CH2.

At the next `master` → `aztec` merge:
- the `VehicleController` brake code, the retract limit, the brake card, the brake telemetry, the
  recorder, the test stroke and the probe resolve to **aztec's** side;
- `BrakeCurrentSense` may merge but is not started on aztec;
- `JSrc::BRAKE` (added on master in stage 1) sits at the same position as aztec's;
- aztec's gpio-expander spec keeps "Reserved On-Board Mux Expander".

### D18 — Fail-safe unchanged, web slider shares the logic
- The web brake slider sets B through `applyBrake()` as before. The web throttle slider is the
  WEB `T`.
- Fail-safe is out of scope:
  - `applyFailsafe()` keeps its one-time `brake_.stop()`;
  - no brake command is issued;
  - the machine keeps acting on the frozen last B / T.
- Consequences:
  - fail-safe while braking → braking continues, with the heat cap;
  - fail-safe at neutral → STANDBY (if learned), then the 5 s retreat;
  - fail-safe while throttling → stays released.
- An input-source change during the boot probe aborts it (D8). The retract limit applies in
  fail-safe as everywhere.

### D19 — Telemetry size
`master`: 10240 B, worst case ≈ 9.01 KB after 1.6.5. All new keys are scalar, keys stored by
pointer, and tokens are static strings.

| Stage | Keys | Memory | JSON | Worst case |
|---|---|---|---|---|
| 1 | +4 | ≈ 64 B | ≈ 75 B | ≈ 9.07 KB |
| 2 | +6 −1 | ≈ 80 B | ≈ 112 B | ≈ 9.16 KB, ≈ 1.0 KB headroom |

The retract limit adds no telemetry key. The stroke trace is **never** in telemetry; it is served
by `GET /api/brake/trace`.

### D20 — Recorder and test stroke (stage 1)
**Buffer.** Static, not heap:

| Item | Value |
|---|---|
| Samples | 800 at 10 ms = 8 s |
| Sample | 6 B: `t` uint16 ms from start, `mv` uint16, `drive` int8 (−127…127 = drive / 2), `flags` uint8: bit0 channel 2, bit1 raw In5, bit2 saturated, bit3 settle-discarded |
| Size | 4.8 KB |

**States** (`brake_rec`): 0 idle, 1 armed, 2 recording, 3 ready.
- `brake_rec_arm` arms (any input source; it is passive). Recording starts on the first loop with
  a non-zero brake drive, or at once if the drive is already non-zero.
- Recording runs until the buffer is full or `brake_rec_stop`.
- Arming again discards the old trace.

**Download.** `GET /api/brake/trace` → `text/csv` attachment.
- Header lines start with `#`: firmware, uptime, `travel_ms`, `hold_pwm` (stage 1) / `pwm_min`,
  `pwm_max`, `C` (stage 2), `BRAKE_IS_MV_PER_A`.
- Columns: `t_ms,drive,ch,mv,in5,sat`.
- Answers 409 `{"error":"no trace"}` unless state 3.
- The download ends early if a new recording is armed during it.

**Test stroke** (stage 1, implementer's addition).
- `brake_test` with `duty` −100…100 % and `ms` 100–4000.
- WEB source only, and refused during a gear change.
- Arms and starts the recorder, and bypasses `updateBrakeControl()` while running.
- Aborted by `set_brake`, a source change, fail-safe, or duty 0.
- Afterwards the estimate is set to 100 %, so the next target 0 retracts fully, under the retract
  limit.
- It also gives the data for the restart blanking and for the spread of `C` with voltage.

### D21 — Zero point by retract current (owner decision 18; numbers are placeholders)
**Principle.** The rod's zero is where the actuator's **own internal limit switch** opens. The
firmware sees that as the retract current on CH1 (X7 L_IS) collapsing to about zero. In5 is not
used. No hardware work.

**Detection during RETREAT** (−255, CH1, samples every 10 ms):
1. **Blanking.** Ignore `BRAKE_RETRACT_BLANK_MS` (100 ms): mux switch, inrush, filter.
2. **Seen.** Retract current counts as **seen** after `BRAKE_RETRACT_SEEN_CONFIRM` (3)
   consecutive samples ≥ `BRAKE_RETRACT_SEEN_MV` (150 mV).
3. **Reference.** The mean of the latest `BRAKE_RETRACT_REF_SAMPLES` (10) samples that were ≥
   `BRAKE_RETRACT_SEEN_MV`. A sliding reference, because the load changes along the retract
   (hydraulic push-back helps at the start).
4. **Collapse.** Only after "seen": `BRAKE_RETRACT_COLLAPSE_CONFIRM` (3) consecutive samples below
   `BRAKE_RETRACT_COLLAPSE_PCT` (30 %) of the reference **and** below `BRAKE_RETRACT_SEEN_MV`.
   The zero is reached at the first of them, with kind `current`. The drive stops at once
   (`stop()` = both low sides on). There is no overrun: the internal switch has already cut the
   motor.
5. **Bound.** `BRAKE_RETRACT_LIMIT_FACTOR` × `travel_ms` from the retreat start (D15).

**The hard case: zero current from the start.** A dead IS signal and "already at the internal
limit when the retract starts" look the same: zero current from the first sample. A collapse
therefore counts **only** if retract current was seen earlier in the same retreat. Outcomes at
the bound:

| Seen? | Retreat started… | Result |
|---|---|---|
| no | at boot, or with the estimate < `BRAKE_RETRACT_EXPECT_MS` of full-drive travel from zero | zero kind `time`, silent (rod was very likely already at the limit; 2 × `travel_ms` of full retract would reach it anyway) |
| no | otherwise (the rod was clearly out of the limit) | zero kind `time`, fallback `no_retract` (dead retract signal), `C` invalidated |
| yes, no collapse | any | zero kind `unknown`, `BRAKE W retract_timeout`, `C` invalidated |

`BRAKE_RETRACT_EXPECT_MS` (300 ms placeholder) = blanking + seen confirm + room, so that a short
extend (throttle returning 50 ms into a pre-take-up) is never mistaken for a dead signal.

**What each zero kind allows (conservative).**

| Zero kind | Pre-take-up | Learn `C` | Brake command |
|---|---|---|---|
| `current` | yes (with `C`) | yes | yes |
| `time` | no | only the boot probe, provisionally (D8) | yes, fresh-baseline search, no learning |
| `unknown` | no | no | yes, fresh-baseline search, no learning |

The cost: after a probe-less boot the first brake does not learn (zero `time`); its own retreat
gives a `current` zero, and the next brake learns. With the probe this is avoided.

**Sense validity.** Zero on CH1 is a normal reading and never invalidates the sense (D14).

**What the free-rod bench (2026-12-19, Context) says about each placeholder.** No number is
changed; the retracts were free-rod strokes from the extend limit, not from mid-stroke or from a
loaded brake.
- **Collapse signature:** exactly 0 mV at the internal switch, in one sample (39 of 46 strokes)
  or with one intermediate 29–99 mV sample (7). The at-limit reading is 0 mV, so on this board the
  IS offset does not hide the collapse (R16 not seen). Replaying the rule (100 ms blanking, seen
  = 3 × ≥ 150 mV, reference = mean of the last 10 samples ≥ 150 mV, collapse = 3 × < 30 % of it
  and < 150 mV) over all 46 recorded strokes detected every collapse, at the zero or the
  intermediate sample, and never tripped in mid-stroke.
- `BRAKE_RETRACT_BLANK_MS` 100: the retract inrush decays in ≈ 40–80 ms, but the second bump at
  ≈ 86–109 ms falls on the edge. Harmless as far as the data shows: it is above
  `BRAKE_RETRACT_SEEN_MV` and only raises the reference by a few %.
- `BRAKE_RETRACT_SEEN_MV` 150: free retract never read below 291 mV (mean 421 mV), and the
  hydraulics will add load on the quad; not contradicted.
- `BRAKE_RETRACT_COLLAPSE_PCT` 30 / `_CONFIRM` 3: the fall goes to 0, far below 30 %, and the
  collapse is confirmed 30–70 ms after the switch opens (samples 10–23 ms apart). The drive is
  already cut by the switch, so the delay costs nothing.
- "Zero current from the start": a −255 stroke started at the retract limit read 0 mV from the
  first sample (3 strokes), as D21 assumes.
- `BRAKE_RETRACT_EXPECT_MS` 300, `BRAKE_RETRACT_REF_SAMPLES` 10: not exercised (no short extends,
  no load change along the stroke).

**Diode bypass (hypothesis, to confirm on the stage-1 recording).** The internal switches are
bypassed by diodes. At the retract limit the diode blocks retract current, so the collapse is
clean. Leaving the limit, the extend current runs through the diode until the switch recloses:
- slightly slower rod for the first few mm (≈ 0.7 V less), part of `C`, repeatable;
- the reclose may give a small current step. If it falls after `BRAKE_IS_BLANK_MS`, the extend
  blanking is lengthened so the baseline window starts after it (D5). Free-rod bench
  2026-12-19: a second bump is seen at ≈ 130–155 ms on extend and ≈ 86–109 ms on retract (every
  stroke started at an end limit), consistent with this, not proven; it reaches past the 150 ms
  extend blanking in some strokes (D5 placeholder notes);
- after a collapse, `stop()` shorts the motor terminals. The coasting motor's back-EMF then has
  the polarity that the diode passes, so some dynamic braking may shorten the coast compared
  with today's held −255. Inferred, not measured; the coast is measured on the bench either way
  (task 4.7).

**Telemetry and web.** `brake_zero` = `current` / `time` / `unknown` (D19). `brake_released`
(raw In5) stays in telemetry and in the recorder. The brake card keeps its In5 line: unchanged in
stage 1 (task 0.5 needs it), relabelled "In5 sensor (not used)" in stage 2, as a diagnostic for a
vehicle whose sensor may be repaired or replaced one day.

### D22 — PROPOSED (implementer, for the owner to accept or strike): slow finish of the retreat
The zero varies with the coast past the internal switch, and the coast grows with rod speed. A
cheap way to make it smaller and more repeatable:
- when the estimate says the rod is within `BRAKE_RETREAT_SLOW_MS` (200 ms of travel) of zero,
  drop the retreat to `BRAKE_RETREAT_SLOW_PCT` (40 %) duty;
- the collapse test then uses duty-normalised current and restarts its reference at the duty
  change.

Costs: a retreat that ends ≈ 0.3 s later, and dependence on the estimate (a rod ahead of the
estimate hits the switch at full speed, which is no worse than without the proposal). It is
**not** part of the spec. Stage-1 tasks 4.7 measure the spread at full and at 40 % retract duty
(test strokes), so the owner can decide with numbers. Free-rod bench 2026-12-19: the end-point
spread at full retract duty and one voltage was already only ≈ 0.65 mm (26–29 ms); the 40 % runs
were not done.

**Obstacle bench (2026-12-19, afternoon): the slow finish relies on timing at reduced duty.** The
"≈ 0.3 s later" above assumes the rod speed scales with duty (200 ms of full-speed travel taking
500 ms at 40 %). At 50 % duty the free rod ran at ≈ 38–39 % of full speed (extend, Context), so at
40 % it is likely much slower than 40 %, and the slow part could take ≈ 0.5–1 s or more, or not
move at all under hydraulic load. Before Q8 is put to the owner, the 40 % retract cycles of §4.7
must also time the slow section; the cost figure above is not trusted (R22).

**Duty sweep (2026-12-19, Context): what it means for the 40 % slow finish.** On the free rod,
extending, 40 % ran at ≈ 6.6 mm/s, ≈ 30 % of full speed (±10 %). The 200 ms window (≈ 4.5 mm at
full speed) would then take ≈ 0.6–0.75 s, so the retreat ends ≈ 0.4–0.55 s later, not ≈ 0.3 s;
this is free-rod extend data, the retract direction and the hydraulic push-back were not
measured. Two further flags: (1) at 40 % the free current is only ≈ 40–50 mV raw with single
samples down to ≈ 15 mV, so a "below 30 % of the reference" collapse test sits close to the noise
floor (a false zero is possible; the zero is still exactly 0 mV at the switch, which may be the
better test); (2) 40 % is just above the region where the current stops being visible and only
≈ 10 points above where the rod stops moving at all (between 20 and 30 %), so a lower slow duty
is not an option and a weaker supply could stall the rod short of the switch. If D22 is kept, its
duty should not go below 40 %, and §4.7 must time and record the slow section.

### D23 — USB brake bench console (stage 1; added 2026-12-18 at the owner's request)
**Why.** The owner wants the stage-1 bench work (stroke recordings, test strokes, repeat cycles,
tasks 4.2–4.7) driven by Claude, not by hand. The web page is reachable only over the board's own
WiFi access point, and the bench Mac has one WiFi interface that must stay on the internet. The
board is on USB, and the firmware already has a USB-CDC console for the steering
(`SteerDiag`, debug-logging "USB Steering Diagnostics Console"). The command set and the gating
below are the **implementer's proposal**; the owner asked for USB control, not for these details.

**Shape.**
- A sibling `BrakeDiag` (`include/BrakeDiag.h`, `src/BrakeDiag.cpp`) behind the steering console's
  line reader: lines whose first word is `brake` go to it, the rest stay with `SteerDiag`. One
  reader, so the two consoles never compete for `Serial`.
- Pure parts in `include/BrakeDiagLaw.h` (native suite `test_brake_diag`): the parser, the trace
  CSV text, the drive conversion, the output pacing predicates. The CSV header and rows are
  produced by the same functions for `GET /api/brake/trace` and `brake rec dump`; the header's long
  legend line was split into one `#` line per column group so that every line fits the 256-byte
  USB TX ring buffer as one whole write.
- Nothing blocks the loop: stream lines are dropped (counted) when the TX ring buffer lacks room,
  the dump writes at most 16 whole lines per loop and only when they fit with a 32-byte reserve,
  and gives up after 5 s without progress. The steering console's `K` keepalive pauses while
  brake lines flow.
- The test stroke and the target go through `VehicleController` (`startBrakeTestUsb()` shares
  `beginBrakeTest()` with the web `brake_test`; `setBrakeTargetUsb()` is `applyBrake()` after
  aborting a test, as the web `set_brake`).

**Gating.** The web test stroke needs the WEB source. A bare bench has neither MAVLink nor a web
client, so the source is FAILSAFE; requiring WEB would make USB useless. The USB console instead
refuses a test stroke or a target:
- while the source is MAVLINK (the autopilot owns the brake and re-applies its value every loop);
- during a gear change (as the web test);
- while the trusted speed is above 0.5 km/h (the steering console's standstill rule).
A running USB test stroke is aborted by everything that aborts the web one (source change,
fail-safe entry, web `set_brake`) and by speed appearing.

**Fail-safe.** `applyFailsafe()` stops the brake and ends a test stroke **once, on entry**
(guarded by `failsafeApplied_`), and once on exit; it does not run every loop. In a steady
FAILSAFE the brake control keeps acting on the target in force (D18). So a USB test stroke or
target started in FAILSAFE is not cancelled loop by loop; entering FAILSAFE from another source
aborts a running stroke, as for the web. A USB target is not released automatically when the
host goes away: like the frozen web target in fail-safe (D18), it stays until another brake
command; `brake stop` (sent by `tools/brake_diag.py` on every exit) releases it only if it is still
the one USB set.

**Reset reason and journal over USB** (added 2026-12-18 after the bench incident; implementer's
proposal). In a 20-cycle repeat test the board's USB died at the electrical level ≈ 30 ms around
the moment the actuator's internal extend limit switch opened, while the firmware kept running
(WiFi AP up). The journal (RAM buffer + RTC ring replayed after a non-power-on reset; flash writes
off by default) was readable only over HTTP, i.e. over the board's WiFi, which the bench Mac
cannot join. (Later finding, 2026-12-19: the link died at the USB protocol level with the Mac on
its mains charger and did not recur on battery; see Bench notes B1.) Two read-only commands make
the evidence readable in the same USB session that runs
the strokes:
- `brake boot` — one line: boot counter, the reset reason of this boot (the journal's own token),
  uptime, free / minimum free heap, whether and how many RTC-ring lines of the previous boot were
  replayed, flash-write setting. `EventJournal::bootInfo()` keeps what `begin()` found. A host
  that queries it after every cycle sees a self-reboot as a changed boot counter or an uptime that
  went backwards.
- `brake journal [<n>]` — the journal text through the same `EventJournal::Stream` as the HTTP
  handlers (whole journal or the last `<n>` ≤ 500 lines), each line prefixed `J,` so the host can
  tell it from interleaved firmware output, framed by begin / end lines. Paced exactly like the
  trace dump (≤ 16 whole lines and ≤ 4 reads of ≤ 256 B per loop, TX reserve, 5 s stall). The line
  splitter and the boot-line text are pure (`BrakeDiagLaw.h`, native tests). Opening the stream
  copies the RAM lines (≤ 4 KB heap, freed at the end); journal files exist only if flash writes
  were ever switched on and are then read the way the HTTP download reads them (file mutex taken
  for ≤ 20 ms per read).
Neither command changes the journal (no flash-write switch, no clear).

## Risks / Trade-offs
- **R1 — IS accuracy is poor at these currents.** The design relies only on a relative rise,
  **unverified on this vehicle until stage 1** (Q2). Obstacle bench 2026-12-19: on a rigid stop at
  100 % the relative rise was × 5–9 within 50–150 ms and the D5 rule caught every contact; on the
  brake with pads it is still unmeasured.
- **R2 — The timed standby drifts, and nothing watches it.**
  - The pre-take-up is open loop; rod speed varies with battery voltage (≈ ±10 %), load and
    temperature.
  - Margin too small → the rod touches the pads on throttle release (peck, light drag). With the
    current watch struck (owner decision 15), the firmware does not notice this during the
    pre-take-up. It shows up only on the bench (tasks 10.3 / 10.11), or as an early contact at
    the next brake application, which then invalidates `C`.
  - Margin too large → more remaining delay.
  - Re-learning on each eligible application keeps `C` close to the present voltage.
  - The remaining delay of ≈ 0.25 s (at `C` ≈ 1000 ms) instead of ≈ 1 s is an **estimate**; the
    owner accepted it in exchange for the larger gap.
- **R3 — Where standby lies relative to the master-cylinder compensating port is unknown.**
  - Standby is short of pad contact by the margin, but may still be past the port if the piston
    travel to the pads exceeds the margin. If so, trapped fluid can raise pressure slightly over
    time.
  - Bounded by the 5 s neutral timeout and the retreat on throttle return.
  - Task 4.3 looks for a piston-start step in the recording.
- **R4 — Search without a stored baseline close to the pads** (D11, last row) can fail with
  `no_rise`, a latched fallback. This is possible only before the first pre-take-up or zero-point
  stroke since boot.
- **R5 — Motor heating under continuous PWM.** The heat cap limits only strong holds.
- **R6 — Force depends on battery voltage.** Combined with the heat cap this matters on slopes.
- **R7 — The boot probe cannot prove standstill.** The owner chose the automatic gate (decision
  12). It makes a probe in motion very unlikely, but a vehicle rolling with a dead speed sensor
  right after a power-on would get a brief brake touch.
- **R8 — A full stroke at the probe when the signal is dead.** A full brake while stationary,
  then release; journaled.
- **R9 — I2C2 is shared** with U10 and the relay board. U2 traffic is one bounded write +
  read-back per direction change.
- **R10 — Mux input above supply** (clamp ≈ 3.8–4.0 V vs 3.8 V abs. max, current ≤ ≈ 1.7 mA).
  Hardware; noted.
- **R11 — First application after a reboot without a learned point** has the full ≈ 1 s delay;
  after a parked boot without the probe, the second one too (zero `time`, D21).
- **R12 — The 5 s timeout** means a stop of more than 5 s at neutral loses the pre-take-up.
- **R13 — Take-ups from the zero point reach the pads at full drive** (the slow approach was
  struck). A light brake started from the zero point begins with a full-speed contact, the same
  as today.
  From STANDBY the rod is ≈ 5 mm away at full drive (≈ 0.25 s).
- **R14 — The stage-1 retract bound changes stage-1 behaviour.**
  - With In5 stuck not asserted, the motor is now stopped 2 × `travel_ms` after each release
    instead of being commanded at −255 until the next brake. The internal limit switch cut it
    long before, so the rod position does not change.
  - With In5 stuck asserted, nothing changes.
  - A full retraction takes about the real full-travel time, so 2 × `travel_ms` is safe only if
    `travel_ms` is not set far below the real travel time. Bench task 4.1a checks that a full
    retraction always reaches the internal limit.
- **R15 — The zero point varies (owner fact B).** The coast past the internal switch differs from
  stroke to stroke, and `C` is measured from the start of the extend after it. The whole coast
  variation therefore goes into the spread of `C`, and the margin must cover it (owner: overrun is
  covered by the margin; D9). If the spread is large, the margin grows and the pre-take-up gains
  less (task 4.8 reports this to the owner). D22 proposes a cheap reduction.
- **R16 — The IS offset may hide the collapse.** At zero load the BTS7960 IS offset is typically
  ≈ 1 µA (≈ 4 mV at the node) but up to 200 µA (≈ 0.81 V), above the typical no-load signal. With
  a high-offset part the retract current would never "collapse" below `BRAKE_RETRACT_SEEN_MV`,
  and every retreat would end in `retract_timeout`. The stage-1 recording of a retract into the
  internal limit (task 4.6) measures the at-limit reading on this board; if it does not drop
  clearly, Q2 applies.
- **R17 — Dead signal vs. already at the limit** cannot be told apart from one retreat (D21). The
  design never learns from such a zero, except the boot probe, which is confirmed by its own
  retreat. A dead retract signal is only detected on a retreat that started well out of the
  limit (`no_retract`).
- **R18 — The boot retreat of a parked quad lasts 2 × `travel_ms`** (≈ 3 s, no current seen,
  motor commanded into an open switch). This delays the probe by ≈ 3 s inside its 30 s window.
- **R19 — Rod speed follows the supply voltage** (free-rod bench 2026-12-18 / 19). Travel time
  changed by ≈ 17 % between ≈ 12 V and 13.7 V. The quad's bus moves between ≈ 12.4 V (engine off)
  and ≈ 14.2 V (running), so a `C` learned at one can be ≈ 15 % off at the other; worst case the
  first pre-take-up after an engine start. The 25 % margin covers it, 12 % would not have (D9).
  Re-learning on each eligible brake keeps `C` near the present voltage. A later improvement
  could scale `S` by the measured supply voltage, if the quad measures it (not checked).
- **R20 — Sampling granularity.** The recorder and the sense run from the main loop, 10–23 ms
  apart (median 10, mean 11.9 ms). Every "N samples" rule takes N × 10–23 ms, and the contact
  time `C` has a resolution of one sample (≈ 0.2–0.5 mm of rod at ≈ 22 mm/s).
- **R21 — Low-duty current is invisible.** At 30/255 the reading is 0 mV throughout a hold, so
  the duty normalisation (D4 / D5) is unverified below full drive; only full-drive searches are
  planned, so detection is not affected, but the APPLY current cannot be watched at light brake.
  Obstacle bench 2026-12-19: at 50 % the current is visible (≈ 70–130 mV raw on a free rod), but
  `mV × 255 / |drive|` gave ≈ 0.5 × the full-duty level, so the normalisation does not hold
  between 100 and 50 % on this rig. Duty sweep (Context): ≈ 13 mV flat at 20 % (no movement),
  ≈ 8–21 mV with many 0 mV samples at 30 %, ≈ 40–50 mV at 40 %: the current is **reliably
  visible only from ≈ 40 %**. With `pwm_min` 30 (decision 22) a light brake in APPLY runs in the
  region where the current says next to nothing; nothing in the design depends on it.
- **R22 — Rod speed is not proportional to duty** (obstacle bench 2026-12-19). At 50 % duty the free
  rod ran at ≈ 38–39 % of the full-duty speed. Any timed move at reduced duty cannot be scaled
  linearly from the full-duty time. In this design every timed move (pre-take-up `S`, RELAX
  margin(C), TIMEBASED moves, the search and retract limits) runs at full drive, so it is not
  affected; what relies on reduced-duty timing is the proposed slow finish of D22 (its ≈ 0.3 s cost
  and its `BRAKE_RETREAT_SLOW_MS` window). PWM(B) in APPLY sets force, not travel, but low
  `pwm_min` values may barely move the rod (D13 note). Duty sweep (Context, free rod, ±10 %):
  ≈ 0 / 16 / 30 / 38 % of full speed at 20 / 30 / 40 / 50 % duty; the rod starts moving between
  20 and 30 %, hence `pwm_min` 30 (decision 22); D22's slow section at 40 % would take ≈ 0.6–0.75 s
  instead of the assumed 0.5 s (D22 note).
- **R23 — Full duty into a stiff stop** (obstacle bench 2026-12-19). On a rigid stop at 100 % the
  current sense saturated ≈ 150 ms after contact, at a load past the actuator's rating. APPLY at
  full stick with `pwm_max` 100 would hold 100 % until the 5 s heat cap (D13 note, D15). The
  hydraulic brake is softer than the rigid stop, so the vehicle load is unknown until §4.2 / §10.7.
  **Addressed by owner decision 21 (2026-12-19):** `pwm_max` defaults to 60 %, so the duty after
  contact never exceeds 60 % unless the operator raises it; the approach to contact stays at full
  drive. **Residual risk:** braking may be weaker than today's (1.6.10), which only the vehicle
  can show; checked in §10.4 / §10.11 (stopping distance) and §10.7 (slope hold). Whether 60 %
  into the pads stays within the actuator's rating is also unmeasured (§4.2 / §10.7).
- **R24 — Baseline drift at reduced duty** (obstacle bench 2026-12-19). At 50 % the free level
  drifted × 1.5–2 within one stroke, and the D5 rule replayed on the free-rod 50 % trace fired with
  no obstacle at 1714 ms. All planned searches run at +255, where no false trigger was seen; a
  search at reduced duty would need a different baseline scheme (not designed). Duty sweep
  (Context): the D5 rule also fired with no obstacle at 40 % (2728 ms); at 30 % the host's
  2 × stall rule aborted a free stroke at 2793 ms because a ≈ 23 mV baseline is doubled by noise
  and drift alone. Contact cannot be searched by current at reduced duty; every search stays at
  full drive (D5, D10).

## Bench notes (stage 1, 2026-12-18 / 19)
- **B1 — USB link loss with the Mac on its mains charger.** Twice the board's USB serial / JTAG
  link died at the protocol level during an extend stroke while the Mac was on its charger. The
  firmware kept running: journal `SNAP` lines continued for minutes, the stroke completed and the
  rod retracted. With the Mac on battery, 20 cycles + a pre-retract (41 strokes) ran without any
  USB loss. Interpretation, not proven by an A/B test: a ground loop through the charger's mains
  earth (the board is USB-powered, the IBT-2 has its own bench supply). **Bench rule:** run USB
  bench sessions with the Mac on battery; after a re-plug, leave the cable out for a few seconds.
- **B2 — Web-server panic on WiFi client connect (out of scope, not fixed here).** The firmware
  panicked twice (boots 28 and 32, `reset=PANIC`) when a WiFi client connected. Core dumps decoded
  against byte-identical ELFs show a NULL `this` in `AsyncServer::_accept` (AsyncTCP 3.3.2,
  `AsyncTCP.cpp:1619`, via `_s_accept` `:1656`, lwIP tcpip thread, `LoadProhibited`, excvaddr
  `0x30`). A pre-existing web-server library issue, unrelated to the brake; it needs its own
  change.
- **B3 — Obstacle strokes need a short test-stroke time** (2026-12-19, afternoon). The obstacle runs
  were ended by the host script's current rule (`brake abort` once the reading stayed above 2 ×
  its free-travel baseline, or ≥ 2500 mV, for longer than 300 ms — 50 ms in the last run — or on 3
  samples at saturation). In stage 1 the firmware has no
  contact or stall stop of its own: with a dead host (USB loss, B1, or a crashed script) only the
  test stroke's own time bound ends the push. **Bench rule:** for any stroke that can meet an
  obstacle or the pads, set `ms` to the expected contact time + ≈ 0.5 s, never the 2.9–4 s used for
  free-rod timing (on the rigid stop 100 % saturated the sense ≈ 150 ms after contact).

## Spec drift noticed (out of scope, not changed)
`vehicle-systems` "Brake Control System" describes a `BrakeSystem` class (`setPosition()`,
`release()`, `emergencyStop()`), a **30 % parking brake at power-on**, and a **100 % emergency
brake**. None of these exist in the code: the brake estimate starts at 100 % and the actuator
retracts at boot, and fail-safe does not brake.

Other places in the same spec say "parking brake is applied (30 %)", "brakes on" on reset, a
brake ≥ 20 % before ignition changes, and a throttle cut above 50 % brake. None of that is
implemented either.

The MODIFIED "Brake Control System" keeps those scenarios **verbatim**. The validator also
requires every existing scenario name to be kept, so "Held position uses the configured hold
drive" and "Endstop logic unchanged" keep their names with new content.

## Open Questions
- **Q2** (decided if it happens): if the stage-1 recording shows no usable rise at pad contact, or
  no clean collapse of the retract current at the internal limit (R16), stop after stage 1
  (current display and retract bound stay) or look for a different cue in a new proposal?
  Bench status 2026-12-19: a clean collapse on the free rod, and a clean rise on a rigid obstacle;
  the rise at the real pads is still open.
- **Q8** (after the stage-1 numbers): accept or strike D22, the slow finish of the retreat for a
  smaller, more repeatable coast?

Answered by the owner on 2026-12-18 and recorded as decisions:
- Q1 IS resistor: "103" expected, visual check only.
- Q3 fallback meaning: the stick still doses.
- Q4 implementer proposals: deadband kept, slow approach and pre-take-up watch struck, full drive
  from standby.
- Q5 heat cap: 50 % / 5 s accepted.
- Q6 retract limit: moved to stage 1.
- Q7 probe gate: option (a).
- In5 / zero point (2026-12-18): In5 is broken; the zero is found by the retract current; the
  overrun is covered by the margin.

Answered by the owner on 2026-12-19:
- `pwm_max` default (raised by the obstacle bench, R23): 60 % at once, without measuring on the
  vehicle first (options declined: measure first, 100 % but short, limit by current). Decision 21,
  D13; the weaker-braking risk is accepted and checked in §10.4 / §10.7 / §10.11.
- `pwm_min` default (raised by the duty sweep, Context): 30 % instead of 20 %, because at 20 % the
  free rod practically does not move. Decision 22, D13; the stick maps to 30–60 % by default; the
  risk that 30 % is too strong for a light brake or does not hold the pads is checked in §10.4.
