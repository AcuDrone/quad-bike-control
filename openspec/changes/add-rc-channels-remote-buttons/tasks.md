## 0. Preconditions
- [x] 0.1 Owner answers Q1–Q4 in design.md (web-return baseline, pending TX12 gear, UNKNOWN → L, level confirmation) and approves the proposal.
- [x] 0.2 Work on `master` (tasks 1–7). `aztec` gets the change afterwards (task 9).

## 1. Constants and pure law (`master`)
- [x] 1.1 `include/Constants.h`:
  - `ServoChannelConfig` keeps STEERING 1 and THROTTLE 2 only; new `RcChannelConfig` PULSE_GEAR 3, PULSE_IGNITION 4, PULSE_ARM 5, PULSE_LIGHT 6, LEVEL_GEAR 9, LEVEL_IGNITION 10, LEVEL_LIGHT 12 (comment: CH11 = autopilot `RC11_OPTION=153`, not read);
  - `MAVLINK_RC_CHANNELS_RATE_HZ` 25, `RC_CHANNELS_TIMEOUT_MS` 500, `RC_CHANNELS_MIN_RATE_HZ` 10.0f;
  - `RC_REMOTE_LEVEL_MIN_CHANCOUNT` 9 (0 none, 1..8 pulse, ≥ 9 level — bench task 8.1);
  - `RC_BUTTON_THRESHOLD_US` 1520, `RC_BUTTON_CONFIRM_SAMPLES` 2, `RC_SWITCH_CONFIRM_SAMPLES` 2 (bench task 8.6);
  - `MAVLINK_AP_CMD_ACK_TIMEOUT_MS` 500, `MAVLINK_AP_CMD_MAX_ATTEMPTS` 3, `MAVLINK_AP_CMD_IN_PROGRESS_MAX_MS` 3000;
  - keep `RC_CHANNEL_VALID_MIN_US` / `_MAX_US` (880 / 2160) and the gear / ignition / light bands unchanged; update their comments (now `RC_CHANNELS`, raw, not `SERVO_OUTPUT_RAW`).
- [x] 1.2 `include/RcRemoteLaw.h` (header-only, no Arduino; literals mirror Constants.h, `static_assert`ed in `src/MavlinkInterface.cpp` like today): `RcRemoteKind`, `rcRemoteKind(chancount)`, `rcInWindow()`, band decoders moved from `VehicleCommandLaw.h`, `RcButton` (design D4), `RcLevel` (D8), `rcGearToggleTarget()` (D5), `rcIgnitionIsOn(relayState, crankPending)`, `RcRemoteState` with `step(sample) → events` and `rebaseline()` (D3), pending level gear with `onGearAccepted()`.
- [x] 1.3 `include/AutopilotCommandLaw.h` (header-only): the one-slot tracker of design D6 — `start()`, `onAck(sender ok, command, target sys/comp, result, now)`, `tick(now, linkUp)` → resend / done, result enum + token, `confirmation` counter.
- [x] 1.4 `include/VehicleCommandLaw.h`: remove `RcEdge`, `VcmdRcState`, `vcmdRc*`, `VCMD_RC_*` (moved); header comment updated.

## 2. Transport (`master`)
- [x] 2.1 `MavlinkInterface`: decode `MAVLINK_MSG_ID_RC_CHANNELS`, accept only from the learned autopilot; raw store `chan1..18`, `chancount`, rx time, sample counter, 1 s rate window; accessors per design D9.
- [x] 2.2 `requestServoOutputStream()` → `requestCommandStreams()`: add `SET_MESSAGE_INTERVAL` for id 65 at 25 Hz; re-request while servo rate < `MAVLINK_STREAM_MIN_RATE_HZ` OR RC_CHANNELS rate < `RC_CHANNELS_MIN_RATE_HZ`; log line names both.
- [x] 2.3 `isAutopilotArmed(bool& known)` from `baseMode_` & `MAV_MODE_FLAG_SAFETY_ARMED` and `hasAutopilotMode()`.
- [x] 2.4 `requestArmDisarm(bool arm)` (false when busy or no autopilot learned), sending `COMMAND_LONG` 400 to the learned autopilot via the tracker; `COMMAND_ACK` handler feeds the tracker (keeps the `SET_MESSAGE_INTERVAL` log); `update()` ticks it; `consumeArmResult()` for the vehicle layer; one `[MAV] ARM_DISARM …` line per end.
- [x] 2.5 Remove `getGear()`, `getIgnitionState()`, `getFrontLight()` (unused since 1.5.30) and the matching `static_assert` pairing that referenced `ServoChannelConfig`; 1 Hz `[MAV] ch` log prints servo 1–2 and `rc n= fresh= 3: 4: 5: 6: 9: 10: 12:` raw.
- [x] 2.6 Update the header comments in `include/MavlinkInterface.h` (stream list, "only inbound STREAM" comment at `src/MavlinkInterface.cpp:250`).

## 3. Vehicle layer (`master`)
- [x] 3.1 `processMavlinkCommands()`: steering / throttle / brake unchanged; replace the gear / ignition / light block (`src/VehicleController.cpp:921-967`) with `processRemoteInputs()` — fresh-sample gate on `getRcSampleCount()`, `isRcChannelsFresh()`, remote kind, `RcRemoteState::step()`, actions per design D5 / D8.
- [x] 3.2 Baseline: `rc_.resync()` at `src/VehicleController.cpp:441` → `remotes_.rebaseline()` (fail-safe and web); also on the early return for `!isSignalValid()`; stale → fresh and kind change handled inside the law.
- [x] 3.3 Pulse actions: gear via `vcmdGearDecide()` + `setGear()` (dropped on refusal, `[RC] gear press dropped (reason N)`); ignition toggle via `rcIgnitionIsOn()` / `ignitionOffAndPersist()` / `vcmdIgnitionDecide()`; light toggle; arm via `isAutopilotArmed()` + `requestArmDisarm()` (dropped when unknown / busy, logged).
- [x] 3.4 Level actions: pending level gear retry (today's code path), ignition OFF / ACC / ON, light; `executeVehicleCommand()` GEAR keeps cancelling the pending gear (`rc_.onGcsGearAccepted()` → the new state).
- [x] 3.5 Journal: `SRC I rc_remote …` on kind change; `SRC I|W ap_arm …` from `consumeArmResult()`.

## 4. Web (`master`)
- [x] 4.1 `TelemetryManager` / `WebPortal`: `rc_remote`, `rc_chancount`, `rc_fresh`, `rc_rate`, `rc_age`, `ap_armed`.
- [x] 4.2 `data/index.html`: status line in "MAVLink Command Channels"; labels Ch3–Ch8 plain (`lbl_ch3`, `lbl_ch4` "Brake" is wrong today, `lbl_ch6`), uk + en. No setting, nothing in Calibration or Tests.

## 5. Tests (`master`)
- [x] 5.1 `test/test_rc_remote_law/test_main.cpp` + indented `test_filter` line in `platformio.ini`:
  - classification: chancount 0 / 1 / 6 / 8 / 9 / 16 / 18;
  - window: 0, 879, 880, 2160, 2161, 65535;
  - button: 1000→2000×2 = one event; 1000,2000,1000 = none; hold 2000 ×100 = one event; falling edge = none; absent in between neither confirms nor resets; baseline at 2000 → no event until a confirmed release and a new press;
  - baseline causes: kind change both ways, stale → fresh, `rebaseline()` (fail-safe / web), first sample after boot; pending level gear cleared by each;
  - gear toggle table: L→R, R→L, N→L, H→R, UNKNOWN→L; ignition "is on" for IGNITION, CRANKING, ACC+crank pending; not for OFF, ACC;
  - level: change-only (constant ×100 → one action at most, none after baseline); middle-position glitch filtered; absent → no change, return to same band → no change; first valid after absent-at-baseline → stored, no action; gear pending retry, replaced by a later change, cancelled by `onGearAccepted()`;
  - level remote ignores CH3–CH6; pulse remote ignores CH9–CH12.
- [x] 5.2 `test/test_ap_command_law/test_main.cpp` (+ `test_filter`): accepted first try; DENIED / TEMPORARILY_REJECTED / FAILED / UNSUPPORTED / CANCELLED no retry; two timeouts then accepted (tries 3, confirmation 0,1,2); three timeouts → TIMEOUT at 1500 ms; IN_PROGRESS extends up to 3000 ms; wrong sender / wrong command / wrong target ignored, target 0/0 accepted; busy refusal; link down → TIMEOUT; `millis()` wrap.
- [x] 5.3 `test/test_vehicle_cmd_law`: move / delete the `RcEdge` / `VcmdRcState` cases; GCS decode and interlock cases unchanged.
- [x] 5.4 `pio test -e native` green; `pio run -e esp32-s3-devkitc-1` succeeds; `pio run -t buildfs` succeeds.

## 6. Docs (`master`)
- [x] 6.1 `MAVLINK_SETUP.md`:
  - "Servo function mapping": only servo 1 / 2 drive anything; fix the stale gear row (today "R <1200, N 1201–1520, L >1520"; the code: L 880–1306, N 1307–1733, R 1734–2160, L at low PWM) by moving the bands into the new remote section;
  - new section "Remote buttons and switches (`RC_CHANNELS`)": channel plan table (QGC / DS-650 / TX12), validity window, chancount classification and constant, baseline rules, pulse toggles incl. N / H / UNKNOWN, level bands, CH11 not read, arm via the ESP32 and its ACK handling, no ESP32 action on remote loss;
  - "RC and GCS: last change wins" rewritten (no re-sync / re-crank after fail-safe or web);
  - "ArduPilot parameters": `RC_OPTIONS` bit 10 (multiple receiver support; without it the autopilot stays on the first RC protocol until reboot), `RC5_OPTION=0`, `RC11_OPTION=153`, `MAVn_RC_CHAN=25` on the ESP32 port (or `SRn_RC_CHAN` on older firmware), and a note on `SYSID_ENFORCE` / `MAV_GCS_SYSID` for the arm command from 1/25; ELRS fail-safe mode must not output preset values (design risk);
  - "Requests toward the autopilot": the `RC_CHANNELS` interval request; `COMMAND_ACK` section: the outbound `MAV_CMD_COMPONENT_ARM_DISARM` and its tracking;
  - "Fail-safe": no re-apply of switches on recovery.
- [x] 6.2 `../../API/README.md` (`UGV/API/README.md`): new rows — `RC_CHANNELS` remote inputs (1.6.4, both vehicles, MP/QGC: n/a), `MAV_CMD_COMPONENT_ARM_DISARM` from 1/25 (1.6.4), servo 3 / 4 / 6 no longer used (1.6.4); update the "Стан на" line.
- [x] 6.3 `FIRMWARE_VERSION` → "1.6.4"; `include/Changelog.h` 1.6.4 entry, uk + en, operator wording: buttons and switches now from the remote channels (DS-650 CH3–CH6 toggles incl. arm, TX12 CH9/10/12 switches), a remote hand-over / link loss / fail-safe no longer moves gear or ignition, no re-crank after a fail-safe, servo 3 / 4 / 6 no longer used, autopilot parameters to set, web status line (LittleFS upload).
- [x] 6.4 `openspec validate add-rc-channels-remote-buttons --strict` passes.

## 7. Release (`master`)
- [ ] 7.1 Flash firmware + LittleFS (`pio run -t uploadfs`, gzip page).

## 8. Bench (`master` 1.6.4) — known unknowns
- [ ] 8.1 Serial `[MAV] ch` / web status: `chancount` and CH1–CH12 values with the DS-650, with the TX12, with none, and after each one's signal loss (does chancount read 6 vs 16; does it reset to 0 on loss; what values the TX12 channels show after an ELRS loss). Adjust `RC_REMOTE_LEVEL_MIN_CHANCOUNT` if needed.
- [ ] 8.2 `RC_CHANNELS` rate on the ESP32 port ≈ 25 Hz (`rc_rate`); with `MAVn_RC_CHAN` unset and set.
- [ ] 8.3 ELRS loss with the TX12 active and CH10 in ON: the ignition stays ON (no level change reported). If the values drop with chancount 16 → record and stop (design risk; follow-up change).
- [ ] 8.4 Arm / disarm from the DS-650 CH5: autopilot accepts from 1/25 (ACK ACCEPTED, `HEARTBEAT` armed flag follows); a pre-arm failure → DENIED journaled, no retry.
- [ ] 8.5 Current `RC_OPTIONS` on the vehicle recorded; set bit 10; hand-overs TX12 → DS-650 and DS-650 → TX12 without reboot: no gear / ignition / light / arm change on either.
- [ ] 8.6 DS-650 debounce: single presses always toggle once, no double toggles; tune `RC_BUTTON_CONFIRM_SAMPLES` (2–3).
- [ ] 8.7 Gear press at speed dropped; from N → L; GCS H then press → R; ignition press OFF → dwell → crank; press during the dwell → OFF; light toggle.
- [ ] 8.8 Fail-safe (pull the autopilot link) with the TX12 CH10 in ON → after recovery no crank; web control released with CH12 ON → headlight stays as the web left it.
- [ ] 8.9 Steering / throttle unaffected when `RC_CHANNELS` is stopped (e.g. `SET_MESSAGE_INTERVAL` 65 to −1 from the GCS): buttons inert, driving normal.

## 9. Follow-up: carry to `aztec`
- [x] 9.1 After the owner's bench OK on `master`: merge `master` into `aztec` (never the reverse); resolve `Constants.h` (version, aztec-only constants), `Changelog.h`, `processMavlinkCommands()` (keep `applyOperatorThrottle()` and the aztec parking-brake hooks), `platformio.ini` `test_filter` (keep `test_park_brake_law`).
- [x] 9.2 Buggy gear H: confirm the pulse toggle H → R and the level remote never selecting H against the aztec transmission (3-bit gear code); re-base this change's spec deltas onto the aztec specs (as done for add-headlight-washer-relay, 4d83c0d). — 2026-11-29: merged at the owner's request before the master bench; H → R and "level never H" use the shared RcRemoteLaw.h (native tests) with aztec's `transToVcmdGear()` mapping GEAR_HIGH; no re-base needed (the five MODIFIED requirements are identical in the aztec specs; archive trial in a scratch copy OK, 13/13 specs valid).
- [ ] 9.3 `pio test -e native`, `pio run -e esp32-s3-devkitc-1`, `openspec validate --strict` on `aztec`; repeat bench 8.1–8.9 on the buggy.
