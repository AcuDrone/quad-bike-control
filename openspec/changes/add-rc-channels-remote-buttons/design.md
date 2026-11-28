# Design: add-rc-channels-remote-buttons

## Context
- **Source of truth.** The owner's brief of 2026-11-29 (channel plan and firmware behaviour 1–8,
  settled) plus the design choices below, which the brief did not specify. The owner approved the
  proposal on 2026-11-29 and decided Q1–Q4 in favour of the first option each (see "Owner
  decisions" at the end).
- **Code today (verified on `master`, firmware 1.6.3).**
  - Inbound stream: `MavlinkInterface::update()` decodes `SERVO_OUTPUT_RAW` (all 16 servos) into
    `channels_[]` through `clampUs()` = clamp to `RC_US_MIN` 1100 .. `RC_US_MAX` 1900
    (`src/MavlinkInterface.cpp:200-211`, `:364-371`, `:1333-1337`). The sender is not checked.
    `isSignalValid()` = a frame within `MAVLINK_CMD_TIMEOUT_MS` 500 ms (`:1300-1305`); it is the
    MAVLink side of the input-source selection.
  - Stream request: `requestServoOutputStream()` (`src/MavlinkInterface.cpp:373-405`) sends
    `REQUEST_DATA_STREAM` for `MAV_DATA_STREAM_RC_CHANNELS` at `MAVLINK_SERVO_OUTPUT_RATE_HZ` 25 and
    `SET_MESSAGE_INTERVAL` for `SERVO_OUTPUT_RAW`; repeated every `MAVLINK_STREAM_REREQUEST_MS`
    3 s while the measured servo rate is below `MAVLINK_STREAM_MIN_RATE_HZ` 10 (`:253-257`).
    ArduPilot's `STREAM_RC_CHANNELS` group already contains `RC_CHANNELS` (and `RC_CHANNELS_RAW`),
    so the legacy request asks for it today; the ESP32 just ignores it (`default: break`).
  - Inbound `COMMAND_ACK` is decoded and only logged for `MAV_CMD_SET_MESSAGE_INTERVAL`
    (`src/MavlinkInterface.cpp:225-239`). There is no outbound command with ACK tracking.
  - `handleHeartbeat()` already stores `base_mode` / `custom_mode` of the learned autopilot only
    (`src/MavlinkInterface.cpp:330-355`); `getAutopilotBaseMode()` exists
    (`include/MavlinkInterface.h:263-264`) and has no consumer. `hasAutopilotMode()` = received and
    link up.
  - Identity: `MAVLINK_SYSTEM_ID` 1, `MAVLINK_COMPONENT_ID` 25 (`include/Constants.h:411-412`) —
    confirmed.
  - RC functions: `ServoChannelConfig` TRANSMISSION 3, IGNITION 4, FRONT_LIGHT 6
    (`include/Constants.h:324-330`). `processMavlinkCommands()` (`src/VehicleController.cpp:881-968`)
    runs only while the source is MAVLINK and `isSignalValid()`; it decodes `getChannel(3/4/6)` with
    `vcmdRcGear()` / `vcmdRcIgnition()` / `vcmdRcSwitch()` and the `RcEdge` trackers
    (`include/VehicleCommandLaw.h:181-252`): apply on a change or on the first value after
    `reset()`; an RC gear stays pending until the engine runs and `setGear()` accepts.
    `MavlinkInterface::getGear()/getIgnitionState()/getFrontLight()` (`src/MavlinkInterface.cpp:1257-1294`)
    are no longer called by the vehicle layer (dead since 1.5.30).
  - Re-apply after fail-safe / web: `update()` calls `rc_.resync()` in every loop whose source is
    not MAVLINK (`src/VehicleController.cpp:434-441`), so the first valid frame back re-applies
    gear / ignition / light, and ignition ON calls `requestCrank()` (`:955-960`). `applyFailsafe()`
    itself no longer touches the RC trackers (`:823-824`).
  - Bands today (identical on `master` and `aztec`; `aztec:include/Constants.h:517-534`):
    gear L 880–1306, N 1307–1733, R 1734–2160 (`include/Constants.h:425-430`); ignition OFF 880–1200,
    ACC 1201–1520, ON 1521–2160 (`:434-439`); light ON > 1520 (`:442`); absent outside 880–2160
    (`RC_CHANNEL_VALID_MIN_US` / `_MAX_US`, `:393-394`). The law literals mirror them
    (`include/VehicleCommandLaw.h:183-208`) and `src/MavlinkInterface.cpp:51-60` `static_assert`s the
    pairing. RC never selects H on either vehicle; the quad's caps already include H for the GCS
    (`src/VehicleController.cpp:988`).
  - GCS interlocks reused here: `vcmdGearDecide()` / `vcmdIgnitionDecide()`
    (`include/VehicleCommandLaw.h:125-156`); the transmission speed interlock
    `TransmissionController::canChangeGear()` ("Gear change blocked: vehicle moving") always allows N.
- **Stale docs.** `MAVLINK_SETUP.md` "Servo function mapping" says `servo3_raw` R < 1200, N 1201–1520,
  L > 1520 — direction and thresholds opposite to the code. The web label "Ch4 (Brake)"
  (`data/index.html:911`, `:1955`, `:2527`) is wrong today too (CH4 is the ignition).

## Goals / Non-Goals
- Goals: a source hand-over or a link loss never moves gear / ignition / light / arm; DS-650
  buttons toggle; TX12 switches act on a change only; steering and throttle unaffected by the new
  stream; everything that depends on unmeasured behaviour is a named constant and a bench task.
- Non-Goals: QGC, the PPM encoder, EdgeTX, writing autopilot parameters, ESP32 arm action on link
  loss, new persisted settings.

## Decisions

### D1. Two streams, two freshness timers
`SERVO_OUTPUT_RAW` stays the command stream (`isSignalValid()`, fail-safe, input source, frame
counter, clamp). `RC_CHANNELS` gets its own raw store `rcChannels_[18]`, `rcChancount_`,
`rcLastRxMs_`, sample counter `rcSampleCount_`, rate window and `isRcChannelsFresh()` (a sample within
`RC_CHANNELS_TIMEOUT_MS` 500 ms). It is accepted only from the learned autopilot (sysid / compid);
before the autopilot is learned it is dropped. `RC_CHANNELS` freshness never affects the input
source: stale RC_CHANNELS only makes the buttons and switches inert.
- Request: `requestServoOutputStream()` becomes `requestCommandStreams()` and adds one
  `SET_MESSAGE_INTERVAL` for `MAVLINK_MSG_ID_RC_CHANNELS` at `MAVLINK_RC_CHANNELS_RATE_HZ` (25).
  Re-request condition: autopilot learned, link up, and (servo rate < `MAVLINK_STREAM_MIN_RATE_HZ`
  OR RC_CHANNELS rate < `RC_CHANNELS_MIN_RATE_HZ` 10), at most every 3 s. If the port never delivers
  RC_CHANNELS this repeats every 3 s (two short frames) — accepted, and visible in the log.
- Values with no RC input (`UINT16_MAX` per the MAVLink spec, or 0) fall outside the validity
  window and are absent.

### D2. Validity window — reuse 880–2160 µs
The brief suggested 800–2200 µs. The firmware already has `RC_CHANNEL_VALID_MIN_US` 880 /
`_MAX_US` 2160, the outer edges of the gear and ignition bands, `static_assert`ed against them.
Reusing them keeps one window and makes "inside the window" ≡ "inside a band". 1000 / 2000 µs (both
remotes) are far inside. Changing to 800–2200 would need the outer bands widened too; not done.

### D3. Active remote and baseline
`rcRemoteKind(chancount)`: 0 → NONE, 1..`RC_REMOTE_LEVEL_MIN_CHANCOUNT − 1` → PULSE,
≥ `RC_REMOTE_LEVEL_MIN_CHANCOUNT` (9) → LEVEL. Only the active remote's decoder runs; NONE runs
nothing. A **baseline** is taken — the next sample's values are stored, no action — when:
1. the classified remote changes (incl. NONE → PULSE / LEVEL);
2. the first sample after `RC_CHANNELS` was stale (covers boot);
3. the input source was not MAVLINK (fail-safe or web) in any loop since the last sample, i.e. the
   existing `rc_.resync()` call site at `src/VehicleController.cpp:441` becomes
   `remotes_.rebaseline()`;
4. `processMavlinkCommands()` returned early on `!isSignalValid()` (same as 3 in practice).
A re-baseline also clears the pending level gear and the debounce counters. Decoders consume one
**fresh sample** per `RC_CHANNELS` message (counter compare, like `lastMavCmdCount_`), not one per
loop, so the confirmation counts are in samples ≈ 40 ms at 25 Hz.

### D4. Pulse decoder (per button)
State: `baselined`, `stable` (confirmed level: RELEASED / PRESSED / UNKNOWN), `candidate`, `count`.
Per sample: absent → candidate reset, `stable` unchanged, no event. A level differing from `stable`
must repeat `RC_BUTTON_CONFIRM_SAMPLES` times to become `stable`. Event ⇔ `stable` goes
RELEASED → PRESSED. Baseline sets `stable` to the sample's level (absent → UNKNOWN), so a button
frozen at 2000 µs at baseline needs a confirmed release first. UNKNOWN → PRESSED is not an event.
Pressed = `> RC_BUTTON_THRESHOLD_US` (1520, the same split as the light switch).

### D5. Toggle rules (pulse remote)
- Gear: from the transmission's destination gear (`getDestinationGear()`, as the GCS
  already-at-target check): L → R; R → L; N → L; H → R; UNKNOWN → L (choice: UNKNOWN is treated like
  N, the safer "forward low" request; with the transmission not initialised the interlock refuses
  anyway — owner decision Q3). Decision through `vcmdGearDecide()` with `underMavlink = true` (the decoder only runs
  under MAVLink control): refused (engine off / not initialised / speed) → **dropped**, logged
  `[RC] gear press dropped (reason N)`; accepted → `setGear()`, clears any pending level gear.
- Ignition: "ON" = relay state IGNITION or CRANKING, or ACC with a crank armed
  (`isCrankPending()`). ON → `ignitionOffAndPersist()` (also aborts a dwell / crank). Otherwise →
  `vcmdIgnitionDecide(VCMD_IGN_ON, true, relaysOk, engineRunning)`: CRANK → `requestCrank()`,
  IGNITION_NO_CRANK → `setIgnitionState(IGNITION)`; relays unavailable → dropped.
- Light: `setFrontLight(!getFrontLight())`; relays unavailable → dropped.
- Arm: D6.

### D6. Arm / disarm (pulse CH5) and the outbound command tracker
- Armed state = `base_mode & MAV_MODE_FLAG_SAFETY_ARMED` (128) of the learned autopilot, valid only
  while `hasAutopilotMode()`. Unknown → press dropped (logged).
- Press → request ARM if disarmed, DISARM if armed: `COMMAND_LONG` 400 to the learned autopilot
  (`targetSystem_` / `targetComponent_`), `param1` 1 / 0, `param2` 0 (the force magic 21196 is never
  sent), `confirmation` 0 on the first send and incremented on each retry.
- Tracker (`include/AutopilotCommandLaw.h`, pure, time passed in): one slot. States IDLE / WAITING.
  `start(cmd, nowMs)` refused while WAITING (the press is dropped, logged "busy"). ACK match: sender =
  learned autopilot, `ack.command` = the pending command, and `target_system` / `target_component`
  either 0 (MAVLink 1 / unset) or 1 / 25. Results: ACCEPTED → done OK; DENIED, TEMPORARILY_REJECTED,
  FAILED, UNSUPPORTED, CANCELLED → done, **no retry**; IN_PROGRESS → keep waiting, the per-attempt
  timer restarts, bounded by `MAVLINK_AP_CMD_IN_PROGRESS_MAX_MS` (3000) in total; no ACK within
  `MAVLINK_AP_CMD_ACK_TIMEOUT_MS` (500) → resend, up to `MAVLINK_AP_CMD_MAX_ATTEMPTS` (3) sends, then
  done TIMEOUT. A link-down (`!isLinkUp()`) while WAITING ends it as TIMEOUT. Every end is one
  `[MAV] ARM_DISARM <req> -> <result> tries=<n>` line and one journal line.
- The ESP32 never arms or disarms on its own (no link-loss action, no speed check: the autopilot's
  arming checks decide). QGC and TX12 CH11 keep arming the autopilot directly.

### D7. Return from the web portal — baseline too (deviation from D-H)
The brief lists fail-safe exit; it does not mention the web portal. Today (owner decision D-H of
add-gcs-vehicle-commands) releasing web control re-applies the RC switches, including the
auto-crank. With level switches that is exactly the "level re-applied after a hand-over" problem
this change removes, and the pulse remote has nothing to re-apply. Decision: every return to MAVLink
control takes a baseline (D3 item 3) — no re-apply, no auto-crank. **Confirmed by the owner (Q1).**

### D8. Level decoder (per function)
`RcLevel` per function: `baselined`, `stored` (decoded position or none), `candidate`, `count`.
Absent → candidate reset, no change. A decoded position differing from `stored` must repeat
`RC_SWITCH_CONFIRM_SAMPLES` (2) samples (filters the middle position a 3-position switch passes on
its way L ↔ R; today there is no such filter — kept by owner decision Q4). Baseline: `stored` = the sample's position (or none
when absent); the first valid position after "none" is also taken as baseline, not as a change, so a
channel appearing late never acts. Change → action:
- gear: becomes the pending level gear (today's retry: applied when the engine runs and
  `setGear()` accepts; replaced by a later change; cancelled by an accepted GCS gear, by an accepted
  pulse gear and by a re-baseline — owner decision Q2; a refused pulse press stays dropped);
- ignition: OFF → `ignitionOffAndPersist()`, ACC → `setIgnitionState(ACC)`, ON → `requestCrank()`
  (suppressed while the engine runs), as today;
- light: `setFrontLight(on)`.
CH11 is not read.

### D9. Where the code goes
- `include/RcRemoteLaw.h` (header-only, no Arduino): `RcRemoteKind`, `rcRemoteKind()`,
  `rcInWindow()`, the band decoders (moved from `VehicleCommandLaw.h`), `RcButton`, `RcLevel`,
  `rcGearToggleTarget()`, `rcIgnitionIsOn()`, and `RcRemoteState` (kind, baseline-pending flag,
  4 buttons, 3 levels, pending level gear) with `step(sample) → RcRemoteEvents` and `rebaseline()`.
  `VehicleCommandLaw.h` keeps the GCS decode / interlocks; its `RcEdge` / `VcmdRcState` /
  `vcmdRc*` are removed and their tests move.
- `include/AutopilotCommandLaw.h`: the tracker of D6.
- `MavlinkInterface`: RC_CHANNELS store + accessors (`getRcChannel(n)` raw, `getRcChancount()`,
  `getRcSampleCount()`, `isRcChannelsFresh()`, `getRcRate()`, `getRcAgeMs()`), `isAutopilotArmed(bool& known)`,
  `requestArmDisarm(bool arm)` → bool (false when busy / no autopilot), `pollArmResult()` for the
  vehicle layer's journal line. Remove `getGear()`, `getIgnitionState()`, `getFrontLight()` and
  `ServoChannelConfig::TRANSMISSION / IGNITION / FRONT_LIGHT`; add `RcChannelConfig` (PULSE_GEAR 3,
  PULSE_IGNITION 4, PULSE_ARM 5, PULSE_LIGHT 6, LEVEL_GEAR 9, LEVEL_IGNITION 10, LEVEL_LIGHT 12).
  The 1 Hz `[MAV] ch` log line prints servo 1–2 plus `rc n=<chancount> fresh=<Y|N> 3:… 4:… 5:… 6:…
  9:… 10:… 12:…` raw.
- `VehicleController::processMavlinkCommands()`: steering / throttle / brake unchanged; the gear /
  ignition / light block is replaced by `processRemoteInputs()` (fresh-sample gate, D3–D8).

### D10. Merge with the GCS ("last change wins")
Unchanged rule. Pulse presses are relative to the current vehicle state, so they merge naturally.
Level changes override whatever the GCS set; an unchanged level never does. GCS ACK semantics,
reasons and the "not under MAVLink control" checks are untouched.

## Risks / Trade-offs
- **ELRS receiver fail-safe values.** If the TX12 receiver (or ArduPilot) reports *preset* values on
  loss with `chancount` still 16, a CH10 drop from ON to OFF is a real level change and switches the
  ignition off — the recorded incident in a new form. Mitigation: bench task 8.3 (what `chancount`
  and values do on loss); ELRS fail-safe must be "no pulses / hold", documented in MAVLINK_SETUP.md.
  If the bench shows preset values, a follow-up change is needed (e.g. ignore level changes while
  ArduPilot reports RC fail-safe).
- **chancount threshold unverified** (6 vs 16 assumed) → one constant, bench task 8.1.
- **Autopilot may refuse arm from 1/25** (shared sysid, `SYSID_ENFORCE` / `MAV_GCS_SYSID`) → the
  tracker logs DENIED / TIMEOUT; bench task 8.4.
- **Boot / fail-safe no longer crank.** RC-only operators who relied on "switch in ON at boot →
  cranks" must move the switch (TX12) or press (DS-650). Intended.
- **Servo 3 / 4 / 6 stop working** for setups still wired that way (BREAKING, documented).
- **Pending level gear across a long hold** (today's behaviour kept, owner decision Q2): a switch
  moved to R at speed engages R once the speed interlock allows. Dropping it like the pulse press
  was the rejected alternative.

## Migration Plan
1. Owner sets the autopilot parameters (`RC_OPTIONS` bit 10, `RC5_OPTION=0`, `RC11_OPTION=153`,
   `MAVn_RC_CHAN=25`), EdgeTX CH9/10/11/12, the PPM encoder mapping.
2. Flash 1.6.4 + LittleFS. Rollback: reflash 1.6.3 and restore servo 3/4/6 outputs.

## Owner decisions (2026-11-29, formerly open questions Q1–Q4)
All four resolved in favour of the first option, i.e. what the proposal already assumed:
- **Q1** (D7): a return from the web portal also takes a baseline — no re-apply of the switches and
  no auto-crank (replaces D-H's re-apply).
- **Q2** (D8): a TX12 gear change refused by the engine-off / speed interlock stays pending and is
  applied later (today's retry); a refused DS-650 gear press is dropped.
- **Q3** (D5): a CH3 press from an UNKNOWN destination gear selects L.
- **Q4** (D8): the 2-sample confirmation (`RC_SWITCH_CONFIRM_SAMPLES`) on the TX12 levels is kept.

## Open Questions
- None. The remaining unknowns (chancount values, ELRS loss behaviour, arm acceptance from 1/25,
  debounce count) are bench tasks 8.1–8.9.
