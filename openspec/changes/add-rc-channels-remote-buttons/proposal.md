# Change: Remote buttons and switches from RC_CHANNELS — DS-650 pulse buttons, TX12 switch levels, arm/disarm from the ESP32

## Why
Three control sources drive the vehicles: QGroundControl (joystick), a one-hand HotRC DS-650
remote (through a custom PPM encoder) and a RadioMaster TX12 over ELRS/CRSF. Today the ESP32 takes
steering, throttle **and** gear / ignition / headlight from the autopilot's `SERVO_OUTPUT_RAW`
(servo 1, 2, 3, 4, 6) and treats gear / ignition / light as switch **levels**
(`src/VehicleController.cpp:930-967`). When control passes from one source to another the level
jumps (e.g. 2000 → 1000 µs) and is taken as a switch move: gear R → L, ignition ON → OFF, or the
reverse arms the starter. Recorded incident: an ELRS loss dropped CH4/CH5 from 1900 to ~1000 µs and
the ESP32 switched the ignition off. Arm has the same problem on the autopilot side.

Two code facts make it worse:
- `MavlinkInterface::handleServoOutputRaw()` stores every servo value through `clampUs()`
  (`src/MavlinkInterface.cpp:364-371`, `:1333-1337`), which clamps to `RC_US_MIN`..`RC_US_MAX`
  (1100..1900, `include/Constants.h:415-416`). A channel that is absent (0) therefore reads 1100 µs
  = gear **L** / ignition **OFF**, and the 880–2160 µs "absent" window of the last-change-wins
  trackers (`include/VehicleCommandLaw.h:183-186`) can never see an out-of-band value.
- Every loop in which MAVLink is not in control calls `rc_.resync()`
  (`src/VehicleController.cpp:441`), so the first valid frame after a fail-safe or a web session
  re-applies every switch — including `requestCrank()` with the ignition channel in ON
  (`src/VehicleController.cpp:949-960`; `RcEdge::step()` returns true when nothing is stored,
  `include/VehicleCommandLaw.h:214-222`).

## Agreed channel plan (owner decisions, settled)
| Source | Steering / throttle | Gear | Ignition | Arm | Headlight |
|---|---|---|---|---|---|
| QGC | CH1 / CH2 override | `MAV_CMD_USER_2` fn 1 | fn 2 | to the autopilot (QGC) | fn 3 |
| DS-650 (PPM, 6 ch) | CH1 / CH2 | CH3 button | CH4 button | CH5 button (via the ESP32) | CH6 button |
| TX12 (CRSF, 16 ch) | CH1 / CH2 | CH9 level | CH10 level | CH11 — autopilot `RC11_OPTION=153` | CH12 level |

A DS-650 button reads 2000 µs while pressed and 1000 µs at rest. The TX12 holds CH3–CH6 at a
constant 1000 µs. N, H and ACC are not reachable from the DS-650 — by design.

## What Changes
- **Steering and throttle/brake unchanged**: still `SERVO_OUTPUT_RAW` servo 1 / 2, with today's
  clamp, deadbands, fail-safe timeout and frame counter. Servo 3, 4 and 6 stop driving anything
  (shown raw on the web page like 5, 7, 8). **BREAKING** for any setup that still feeds gear /
  ignition / light through `SERVOn_FUNCTION` outputs 3 / 4 / 6.
- **New inbound stream `RC_CHANNELS` (#65)** from the learned autopilot only, requested at
  `MAVLINK_RC_CHANNELS_RATE_HZ` = 25 Hz by the existing request mechanism (the legacy
  `REQUEST_DATA_STREAM` `MAV_DATA_STREAM_RC_CHANNELS` group already contains it; a second
  `SET_MESSAGE_INTERVAL` for id 65 is added), re-requested while its own measured rate is below
  `RC_CHANNELS_MIN_RATE_HZ`. Tracked separately: own timestamp, counter, rate and staleness
  (`RC_CHANNELS_TIMEOUT_MS` = 500 ms). Stale `RC_CHANNELS` → buttons and switches inert; steering and
  throttle keep working from `SERVO_OUTPUT_RAW`. Channel values are stored **raw** (no clamp); a
  value outside `RC_CHANNEL_VALID_MIN_US`..`RC_CHANNEL_VALID_MAX_US` (880–2160 µs, the existing
  constants; 0 and 65535 included) is **absent**, never a position.
- **Active remote from `RC_CHANNELS.chancount`**, one named constant
  `RC_REMOTE_LEVEL_MIN_CHANCOUNT` = 9: `0` → none, `1..8` → **pulse remote** (DS-650), `≥ 9` →
  **level remote** (TX12). On every change of the active remote, on the first sample after
  `RC_CHANNELS` returns from stale (including the first one after boot), and on every return to
  MAVLink control (fail-safe exit **and** web-portal return — see design D7), the current values
  become a new **baseline** and cause no action.
- **Pulse decoder (DS-650, CH3 / CH4 / CH5 / CH6).** Event = rising edge released → pressed
  (`> RC_BUTTON_THRESHOLD_US` 1520), confirmed for `RC_BUTTON_CONFIRM_SAMPLES` (2) consecutive fresh
  samples, after a confirmed release. Falling edge, hold and duration do nothing.
  - CH3 gear toggle: L → R, R → L, N → L, H → R (UNKNOWN → L). Through the existing GCS gear
    interlock (engine running, transmission initialised, speed interlock); a refused press is
    **dropped, never remembered**.
  - CH4 ignition toggle: OFF / ACC → ON with today's auto-crank (no crank when the engine runs);
    ON (IGNITION, CRANKING, or ACC with a crank armed) → OFF.
  - CH5 arm toggle: reads the armed flag from the learned autopilot's `HEARTBEAT.base_mode`
    (`MAV_MODE_FLAG_SAFETY_ARMED`) and sends `MAV_CMD_COMPONENT_ARM_DISARM` (param1 1 / 0, never the
    force magic) to the autopilot from 1/25 — new **outbound command tracker** with `COMMAND_ACK`
    matching, bounded retries on no ACK (`MAVLINK_AP_CMD_MAX_ATTEMPTS` 3 × `MAVLINK_AP_CMD_ACK_TIMEOUT_MS`
    500 ms), no retry on an explicit rejection, result logged and journaled.
  - CH6 headlight toggle.
- **Level decoder (TX12, CH9 / CH10 / CH12).** Today's bands, unchanged and identical on both
  vehicles: gear L 880–1306 / N 1307–1733 / R 1734–2160, ignition OFF 880–1200 / ACC 1201–1520 /
  ON 1521–2160, light ON > 1520. Action only when the decoded position, confirmed for
  `RC_SWITCH_CONFIRM_SAMPLES` (2) samples, differs from the stored one; a stable level never
  re-applies. Gear keeps today's pending retry (engine stopped / speed interlock) until applied,
  replaced by a later switch change, cancelled by an accepted GCS gear or a re-baseline. CH11 is not
  read. RC still cannot select H.
- **No re-apply after a fail-safe** (or any other return to MAVLink control): `rc_.resync()`
  becomes a re-baseline; the ignition switch left in ON no longer cranks the starter after a link
  loss. At boot the first sample is a baseline too.
- **All remotes lost:** the ESP32 does nothing about arm; that stays with the autopilot fail-safe.
- **Last change wins** with the GCS `MAV_CMD_USER_2` commands (unchanged rule, unchanged GCS
  interlocks, unchanged ACKs).
- **Pure law** `include/RcRemoteLaw.h` (decoders, remote classification, toggle rules) and
  `include/AutopilotCommandLaw.h` (outbound command tracker), header-only, native tests
  `test/test_rc_remote_law`, `test/test_ap_command_law`. The RC parts of `include/VehicleCommandLaw.h`
  (`RcEdge`, `VcmdRcState`, `vcmdRc*`) move into the new header.
- **Web (cheap status only, no settings):** telemetry `rc_remote` (0 none / 1 pulse / 2 level),
  `rc_chancount`, `rc_fresh`, `rc_rate`, `rc_age`, `ap_armed`; one status line in the existing
  "MAVLink Command Channels" card; channel rows Ch3 / Ch4 / Ch6 lose their function labels (Ch4's
  "Brake" label is already wrong today). Needs a LittleFS upload.
- **Journal:** `SRC I rc_remote from=<none|pulse|level> to=<…>` and
  `SRC I|W ap_arm req=<arm|disarm> result=<…> tries=<n>`.
- **Docs:** `MAVLINK_SETUP.md` (new channel plan, `RC_CHANNELS` request, required autopilot
  parameters, fixed gear table — today it says R < 1200 / L > 1520, the code has L low / R high with
  880/1306/1733/2160 bands) and the compatibility page `UGV/API/README.md`.
- **Autopilot parameters (documentation only):** `RC_OPTIONS` bit 10 (multiple receiver support —
  without it ArduPilot stays locked to the first RC protocol until reboot), `RC5_OPTION=0`
  (DS-650 CH5 arm goes through the ESP32), `RC11_OPTION=153` (TX12 arm/disarm switch),
  `MAVn_RC_CHAN=25` on the ESP32 port.
- **Version:** firmware **1.6.4** (`include/Constants.h` `FIRMWARE_VERSION`), `include/Changelog.h`
  entry uk + en ("багі").

Must not change: steering / throttle / brake path, fail-safe entry (`applyFailsafe()` all-off,
lock held), the `SERVO_OUTPUT_RAW`-based `isSignalValid()` and input-source selection, the GCS
`MAV_CMD_USER_2` protocol, interlocks and ACKs, the trip reset, strict inbound addressing, the lock
(not an RC function), the washer (not an RC function).

Out of scope: QGC fork changes, the PPM encoder firmware, the EdgeTX model, setting autopilot
parameters from the ESP32 (it stays read-only), an ESP32 arm action on link loss.

## Impact
- Affected specs:
  - `mavlink-interface`: MODIFIED "Servo Channel to Vehicle Command Mapping", "MavlinkInterface
    Class API"; ADDED "RC Channels Stream Reception", "Active Remote Detection", "Autopilot Armed
    State", "Outbound Autopilot Command with Acknowledgement Tracking".
  - `vehicle-systems`: MODIFIED "Last-Change-Wins Arbitration of RC Channels and GCS Commands",
    "Lock Not Driven by an RC Channel"; ADDED "Remote Input Baseline", "Pulse Remote Buttons",
    "Level Remote Switches", "Remote Arm/Disarm Button".
  - `web-telemetry`: MODIFIED "Unassigned Servo Channel Labels"; ADDED "Remote Control Status
    Telemetry".
  - `event-journal`: ADDED "Remote Control Journal Events".
- Affected code (`master`): `include/Constants.h`, `include/RcRemoteLaw.h` (new),
  `include/AutopilotCommandLaw.h` (new), `include/VehicleCommandLaw.h`, `include/MavlinkInterface.h`,
  `src/MavlinkInterface.cpp`, `include/VehicleController.h`, `src/VehicleController.cpp`,
  `include/TelemetryManager.h` / `src/TelemetryManager.cpp`, `src/WebPortal.cpp`, `data/index.html`,
  `include/Changelog.h`, `platformio.ini`, `test/test_rc_remote_law/` (new),
  `test/test_ap_command_law/` (new), `test/test_vehicle_cmd_law/`, `MAVLINK_SETUP.md`,
  `../../API/README.md`.
- Behaviour after flashing: a vehicle whose autopilot still maps gear / ignition / light to servo
  outputs 3 / 4 / 6 loses those RC functions until the remotes are set up as above; the GCS commands
  keep working. A switch left in ON no longer cranks after boot, a fail-safe or a web session.
- Hardware: none. Autopilot: parameters listed above (owner sets them).
- Branches: `master` first; carried to `aztec` afterwards as a follow-up (the buggy has gear H in
  its spec deltas and its own `VehicleController` differences) — tasks section 9.
