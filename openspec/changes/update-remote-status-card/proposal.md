# Change: Remote status card — steering / throttle bars and the active remote's controls by function

## Why
Since 1.6.4 (`add-rc-channels-remote-buttons`) only servo channels 1 (steering) and 2
(throttle/brake) of `SERVO_OUTPUT_RAW` drive anything, and the remote buttons / switches come from
`RC_CHANNELS`. The "MAVLink Command Channels" card still shows eight numeric tiles Ch1–Ch8: six of
them are meaningless now, the two that matter are plain numbers, and the remote channels the
vehicle actually acts on (CH3–CH6 on the DS-650, CH9 / CH10 / CH12 on the TX12) are not shown at
all. The owner finds the card hard to read on the bench and chose this layout (approved mock-up,
2026-11-29):

```
Пульт: DS-650 · 25 Hz · армовано: Ні

Кермо   ◄────────████│────────────►  1380
Газ     гальмо ─────│██████──── газ  1640

 DS-650 (кнопки)
 [Передача ○] [Запал. ●] [Arm ○] [Фара ○]      ● = pressed right now

 TX12 (тумблери) — shown instead, when the TX12 is the active remote:
 Передача   [ L ]  N    R
 Запалюв.   OFF  ACC [ ON ]
 Arm        вимк [ ввімк ]
 Фара      [ вимк ] ввімк
```

## What Changes
- **Telemetry:** one new field `rc_ch` — an 8-element array of the raw `RC_CHANNELS` µs of CH3, CH4,
  CH5, CH6 (DS-650 buttons), CH9, CH10, CH11, CH12 (TX12 switches), in this order; `0` = absent
  (outside `RC_CHANNEL_VALID_MIN_US`..`_MAX_US`, never received included). Order and length are
  `RC_TELEMETRY_CHANNEL_COUNT` in `include/Constants.h`; CH11 gets the display-only constant
  `RcChannelConfig::LEVEL_ARM_SHOWN` (the firmware still never acts on it). No other field changes;
  `mav_channels` stays as it is (the page now reads only its first two elements).
- **Decoding on the page**, with thresholds that mirror `include/Constants.h` (named in a comment
  next to the page's `RCX` constants): button pressed > `RC_BUTTON_THRESHOLD_US` 1520; gear L ≤ 1306,
  N ≤ 1733, R above; ignition OFF ≤ 1200, ACC ≤ 1520, ON above; light on > 1520. CH11 uses
  ArduPilot's aux-switch convention (> 1800 on, < 1200 off, between = middle), stated in the card's
  hint line. The page shows the instantaneous position of the raw value (the firmware's 2-sample
  confirmation is not repeated); a 5 Hz page may miss a tap shorter than ~200 ms, said in a hint.
- **Card "MAVLink Command Channels"** (`data/index.html`):
  - keeps the link-status row and the remote summary row; the summary becomes
    "<remote> · <rate> Hz · armed: <yes/no/?>" in bold, with `n=<chancount> · <age> ms` as a small
    muted secondary text (kept for the bench); "yes" is highlighted; greyed while `rc_fresh` is false;
  - steering and throttle as centre-origin horizontal bars from servo 1 / 2 (`mav_channels[0..1]`):
    1100..1500..1900 µs (`RC_US_MIN` / `_CENTER` / `_MAX`), a centre tick, the fill grows from the
    centre, the raw µs on the right. Ends: steering "◄ left" / "right ►" (below 1500 = negative
    `getSteering()` = left, `SteeringController` convention + = right); throttle "◄ brake" /
    "throttle ►" (below 1500 = `getBrake()`, above = `getThrottle()`); brake fill red, throttle fill
    green, steering blue. Bars dimmed while `mav_active` is false;
  - the active remote's controls by function: pulse remote → four lamps Gear / Ignition / Arm /
    Headlight lit while the raw value is above 1520; level remote → four rows with the current
    position highlighted (gear L / N / R, ignition OFF / ACC / ON, arm off / on with a dashed outline
    when CH11 is in the middle, light off / on). Each control shows its channel and raw µs as a small
    muted caption ("CH3 2000", "CH9 —" when absent). Only the active remote's group is shown;
    with `rc_fresh` false or no remote a muted "No remote" placeholder ("RC_CHANNELS is not
    arriving" / "with no channels"). The three layers share one grid cell, so switching remotes
    never shifts the layout;
  - the eight Ch1–Ch8 tiles and their `lbl_ch1`…`lbl_ch8` strings are removed;
  - English and Ukrainian strings; existing CSS variables; narrow-card layout by a container query
    (lamps 2 × 2 under 400 px card width). No setting, nothing in Calibration or Tests.
- **JSON document:** `rc_ch` costs 9 slots (≈ 144 B of document memory, ≤ 51 B of JSON). On
  `master` the worst-case estimate becomes ≈ 9.01 KB, only ≈ 0.21 KB under 9216, so the static
  telemetry document grows to 10240 (the size `aztec` already uses; +1 KB static RAM). On `aztec`
  (10240, ≈ 0.69 KB headroom after 1.6.4) the estimate becomes ≈ 9.69 KB, ≈ 0.55 KB headroom.
- **Version** 1.6.5 (`include/Constants.h`), `include/Changelog.h` entry uk + en ("багі");
  `WEB_PORTAL_SETUP.md` and `MAVLINK_SETUP.md` describe the new card and the `rc_ch` field.
  LittleFS upload needed.

Must not change: any vehicle behaviour, the decoders and their constants, the existing telemetry
fields, the other cards.

## Relationship to the pending change (archive order)
`add-rc-channels-remote-buttons` (1.6.4) is committed but not archived. This change MODIFIES two
`web-telemetry` requirements as that change leaves them:

| Requirement modified here | Introduced / last modified by (pending) |
|---|---|
| Remote Control Status Telemetry | ADDED by `add-rc-channels-remote-buttons` |
| Unassigned Servo Channel Labels | MODIFIED by `add-rc-channels-remote-buttons` |

Both MODIFIED blocks quote the pending text in full and keep every scenario name of it (the
scenario "Servo channels 3–8 without a function" exists only in the pending delta). **Archive
`add-rc-channels-remote-buttons` first**; `openspec validate --strict` checks the deltas only
against `openspec/specs/`, so re-run it after that archive.

## Impact
- Affected specs: `web-telemetry` — MODIFIED "Remote Control Status Telemetry", MODIFIED
  "Unassigned Servo Channel Labels".
- Affected code (`master`): `include/Constants.h`, `include/WebPortal.h`, `src/TelemetryManager.cpp`,
  `src/WebPortal.cpp`, `data/index.html`, `include/Changelog.h`, `WEB_PORTAL_SETUP.md`,
  `MAVLINK_SETUP.md`.
- Hardware / autopilot: none. Operators: upload the LittleFS image.
- Branches: `master` first; `aztec` with the next `master` merge (no aztec-specific code in this
  change; the aztec document is already 10240).
