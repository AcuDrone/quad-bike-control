# Web Portal Setup Guide

## Overview
The web portal provides a WiFi-based interface for monitoring telemetry, manual control, and OTA firmware updates for the QuadBike control system.

## Features
✅ Real-time telemetry display (5 Hz updates)
✅ Manual control when S-bus inactive (gear selection, steering, throttle)
✅ OTA firmware updates
✅ Input source priority: S-bus > Web > Fail-safe
✅ Mobile-responsive web interface

## Quick Start

### 1. Build and Upload Firmware

```bash
# Build the project (this will download all libraries)
pio run

# Upload firmware to the ESP32-S3
pio run -t upload

# Monitor serial output
pio run -t monitor
```

### 2. Upload Filesystem (Web Interface)

The web interface HTML file must be uploaded to the ESP32's LittleFS filesystem:

```bash
# Upload filesystem image containing data/index.html
pio run -t uploadfs
```

**Important:** You must upload the filesystem after any changes to `data/index.html`.

The image is packed gzip-compressed: when a filesystem image is built (`buildfs`, `uploadfs`,
`uploadfsota`), the pre-script `tools/fs_gzip.py` stages `data/` into
`.pio/build/esp32-s3-devkitc-1/fsdata/` and writes `index.html` as `index.html.gz` (≈ 5× smaller;
the build prints `fs_gzip: index.html <orig> B -> <gz> B`). The board sends it with
`Content-Encoding: gzip`. Edit only `data/index.html`; never commit a `.gz` — nothing generated
lives in `data/`.

For the web LittleFS update (System → firmware update, file type LittleFS), build the image with
`pio run -t buildfs` and upload `.pio/build/esp32-s3-devkitc-1/littlefs.bin`.

> ⚠ **`uploadfs` erases the event journal.** The journal files (`/events.log`, `/events.1`) live in
> the same LittleFS partition, so `pio run -t uploadfs` — and a web LittleFS update
> (`/update?type=littlefs`) — wipe them. **Download the journal first** (System → Event journal →
> Download, or `GET /api/events/download`). A normal firmware (application) update keeps it.

### 3. Connect to WiFi

After the ESP32 boots:

1. **WiFi Network:**
   - SSID: `QuadBike-Control`
   - Password: None (open network)
   - IP Address: `192.168.10.1`

2. **Connect your device:**
   - On your laptop/phone, connect to the `QuadBike-Control` WiFi network
   - Open a web browser and navigate to: `http://192.168.10.1`

### 4. Use the Web Portal

The portal is a **service console** for the engineer (setup, calibration, diagnostics). The
operator drives through the autopilot and does not need it.

**Layout.** A sidebar on the left holds the brand "Сервісна консоль" / "Service console", four
section buttons and, at the bottom, two status items: the WebSocket state (Connected /
Disconnected) and the firmware version with the board name (e.g. `1.5.2 · Control_v0`; click it to open
"What's new"). Exactly one section is shown at a time; the page remembers the last one in the
browser (`localStorage` key `ui_section`) and opens on **Diagnostics** the first time, or when the
browser blocks storage (private window). All cards keep updating in the background, so switching
sections never shows stale values. The language toggle (`УК` / `EN`) sits in the header next to
the section title.

**Help (ⓘ).** Long instructions are not printed in the cards any more. Cards that have them show a
small ⓘ button in the title; it opens a help window with that card's instructions. Close it with ✕,
a click outside, or Escape. One-line hints and warnings that depend on the current state (MAVLink
control active, steering jog without a sensor, a steering limit beyond ±550°) stay in the cards.

**Phone / narrow screen (≤ 768 px).** The sidebar turns into a top bar with a ☰ button, a round
connection dot (green = WebSocket connected, red = disconnected) and the current section name.
☰ opens the section list together with the WebSocket and firmware items; choosing a section closes
it. Cards are shown in one column.

#### Section by section

**Діагностика / Diagnostics** (read-only; the only button is "Probe ECU"):
- **Увага / Attention** box, shown only while something is wrong: steering sensor unhealthy (jog
  without stall protection), steering VESC down or faulted, a steering limit beyond ±550°, MAVLink
  inactive, board I/O fault, low steering VESC input voltage, low 12 V battery (X10 sense; shown
  whether or not the ECU link is up, only while a battery is seen), no ECU link; on aztec since
  1.6.0 the service brake: iBooster **lost** or in **fault** (red, with the action "ignition off and
  on; if that does not help, remove the iBooster's power") and **still starting after 20 s**
  (yellow). "Asleep" (ignition off) is not an item.
  The voltage thresholds are firmware constants (`STEER_VIN_LOW_V`, `BAT12_LOW_V` /
  `BAT12_LOW_CLEAR_V` in `include/Constants.h`); the page only shows the flags the firmware sends.
- **Telemetry**: gear and its sensor code, servo position, brake, throttle (µs), steering, speed,
  MAVLink link. The **Гальмо / Brake** tile (aztec 1.6.0, iBooster) shows the measured brake and
  the rod, e.g. "50% · 8.0 mm", while the unit is ready / braking / releasing; otherwise the state
  in words: "спить (запалювання вимкнено)" / "asleep (ignition off)" (muted), "запускається" /
  "starting" (yellow), "ВТРАЧЕНО" / "LOST" and "НЕСПРАВНІСТЬ" / "FAULT" (red).
- **Кермо: стан / Steering: state**: tiles for angle, rate, left/right limits, sensor state (with
  the "mirrored" marker for a mirrored sensor mount), calibration, VESC driver, sensor zero, motor current, FET temperature and VESC input voltage, plus
  one line of raw LWS status bits and error counters.
- **Vehicle Data (CAN)**: engine data from the ECU, engine hours and trip hours, CAN status, and
  "Probe ECU" with its results. The **Engine RPM** tile shows the EFFECTIVE RPM (`engine_rpm`,
  tacho when fitted, CAN otherwise) whether or not CAN is connected, with a small **TACHO** / **CAN**
  badge (`rpm_source`); "—" when no source is valid.
  Under the CAN status (fw 1.5.38) one muted line shows how the CAN
  task receives — "RX: переривання" / "RX: interrupt" (normal), "RX: опитування (INT не працює)" /
  "RX: polling (INT dead)" in yellow (the MCP2515 INT line does not fire; CAN runs on the 2 ms poll),
  "RX: опитування (без INT)" / "RX: polling (no INT wire)" — plus "втрачено N" / "dropped N" and
  "переповнення N" / "overflow N" when non-zero (telemetry `can_int`, `can_rx_drop`, `can_rx_ovr`;
  also `can_rx_hwm`, `can_tx_fail`, `can_busy_max_us`). Not an attention item. The CAN sniffer's
  summary adds "втрачено в черзі" / "queue drops" (frames dropped from the full receive queue), and a
  sniff whose filters could not be opened ends at once with "Filters could not be opened".
- **MAVLink Command Channels** (since 1.6.5): link rate/age; the remote summary (DS-650 / TX12 /
  none, rate, armed; `n=` and age small and muted); steering and throttle as centre-origin bars from
  servo 1 / 2 (1100..1500..1900 µs; left / right, brake / throttle; raw µs at the right); the
  active remote's controls by function with the channel and raw µs under each (`—` = absent):
  DS-650 — lamps Gear / Ignition / Arm / Headlight lit while CH3 / CH4 / CH5 / CH6 > 1520 µs;
  TX12 — rows Gear L / N / R (CH9), Ignition OFF / ACC / ON (CH10), Arm off / on (CH11, display only,
  ArduPilot convention > 1800 on / < 1200 off, dashed = middle), Headlight off / on (CH12); a grey
  "No remote" while `RC_CHANNELS` is stale or has no channels. Servo channels 3–8 are no longer
  shown. Telemetry `rc_ch` = raw µs of CH3 4 5 6 9 10 11 12 (0 = absent); the page's thresholds
  mirror `include/Constants.h`.
- **Швидкість / Speed**: speed and sensor state, speed limit and limiting, the speed-governor row
  (with the no-speed banner and the at-idle badge), steering authority and scaling base, the bench
  test-speed state, odometer and trip.

**Калібрування / Calibration**:
- **Steering calibration**: jog / nudge / jog speed, Set Left, Set Right, Set sensor zero, the
  angle, the limits and one sensor | calibration status line. The sensor direction (normal or
  mirrored mount) is detected from the first limit capture and shown as "дзеркально" / "mirrored"
  next to the sensor state; right after that capture check that Jog ▶ makes the angle grow. After
  re-mounting the sensor: jog straight ahead, Set sensor zero, then capture both limits.
- **Throttle calibration**: the idle and full sliders always show the saved endpoints and are
  locked; "Start Calibration" unlocks them (engine off), then Save or Cancel.
- **🛑 Гальмо (iBooster) / Brake (iBooster)** (aztec, since 1.6.0, in place of the former brake
  tuning card): three sliders, value on the right, saved on release (no Save button) —
  **maximum stroke** (2.0–16.0 mm, step 0.5 — the firmware refuses other steps, default 16.0 mm = the full external-request stroke;
  100 % brake = this stroke; `set_brake_max_mm`), **apply rate** and **release rate** (1–40 ml/s,
  step 1, default 8 ≈ 15–16 mm/s; `set_brake_apply_rate` / `set_brake_release_rate`). Saved to NVS
  `brake` (`max_mm10`, `apply_mlps`, `release_mlps`) first, then used from the next 10 ms slot;
  **refused while the brake is applied** ("Brake settings: not while braking"). Status lines: the
  unit state in words, `st / is / drv`, the rod in mm, whether the unit sees our frames, pRunout in
  bar. Before the first drive with fluid lower the maximum stroke (e.g. 4 mm) and the rates (e.g.
  2 ml/s) and raise them step by step. There is **no service brake with the ignition off**
  (the unit sleeps) **or on fail-safe** (the ignition opens). The old `set_brake_travel_ms` /
  `set_brake_hold_pwm` commands are gone (handled like any unknown command); the old NVS keys `brake/travel_ms`
  and `brake/hold_pwm` are removed at boot.
- **Engine start** ("Запуск двигуна", since 1.5.33): the pre-crank delay slider ("Pre-crank
  delay", 1–8 s, step 0.5, value on the right, default 3 s; saved on release, no Save button) —
  how long the ignition is on before the starter on an RC or GCS auto-start; the START button in
  Tests → Ignition & lighting has no delay; `set_crank_dwell_ms`, saved to NVS. Under it, since
  1.5.36, the max starter time slider ("Max starter time" / «Макс. час роботи стартера», 2–10 s,
  step 0.5, value on the right, default 5 s; saved on release, no Save button) — the longest the
  starter turns in one start attempt from the RC switch, the GCS or the START button (it stops
  earlier once the engine RPM shows it running); `set_crank_max_ms`, saved to NVS, applies from
  the next attempt; telemetry `crank_max_ms`. No caution line; the ⓘ explains the risk.
- **Headlight washer** ("💦 Омивач фар" / "💦 Headlight washer", since 1.6.3, right after Engine
  start; Relay_8 on both vehicles): at the top the switch "Омивач встановлено" / "Washer fitted"
  (`set_washer_fitted` true/false, any input source, saved to NVS `washer`/`fitted` first and applied
  at once; replies "Headlight washer fitted: ON|OFF" / "Failed to save the washer fitted setting"; its
  state is the telemetry `washer_fitted`, not the click). **It is OFF after the update** — turn it
  on only on the vehicle with the pump; while it is off the Tests button is greyed, every wash is
  refused and the ground station sees no washer (capability bit6 clear). Under it the slider
  "Тривалість омивання" / "Wash duration" (2–20 s, step 0.5, value on the right, default 3 s; saved
  on release, no Save button): `set_washer_pulse_ms` (whole ms, 2000–20000, NaN refused), saved to
  NVS `washer`/`pulse_ms`, applies from the next wash; replies "Washer pulse set to N ms" / "Washer
  pulse out of range (2000-20000 ms)" / "Failed to save the washer pulse"; telemetry
  `washer_pulse_ms`. The slider stays editable while the washer is off, with the muted note
  "Омивач вимкнено — тривалість не діє" / "Washer off — duration not in use". The ⓘ explains both.
- **Gear position defaults**: one servo slider (0–100 %). Press **Start** to unlock it; dragging
  moves the transmission servo (at most 10 commands per second). **Save as R/N/H/L** stores the
  slider value for that gear (always available, it does not move the servo); the button of the
  gear at the current position is highlighted. The ▶ R / N / H / L row moves the servo to a saved
  position. **Done**, or a lost WebSocket connection, locks the slider again. The RPM boost target
  is set in the same card.
- **Gear sensor codes** (aztec only — shown only when the firmware sends `gear_codes`; hidden on the
  quad bike, which senses one line per gear): live bits A/B/C and the decoded gear; **Save as
  R/N/H/L** assigns the live code to a gear (each button shows the stored code, "(default)", or
  "not set"); "Reset to defaults".
- **Speed sensor**: pulses per revolution (with the measurement block, see below) and wheel
  circumference.
- **Speed limit and steering**: speed-limiter floor, the throttle rate ("Плавність газу (обмежувач і
  регулятор)" / "Throttle rate (limiter and governor)", `thr_slew`, relabelled in 1.5.35 — it is
  also the speed governor's output and hand-over rate; command and key unchanged), the throttle
  opening rate, speed-limit readout with the limiter and governor rows, steering authority, steering
  scaling base and bench test speed.
- **Speed governor** ("🎯 Регулятор швидкості", since 1.5.35, right after "Speed limit and
  steering"): the governor ON/OFF button and its eight settings — see "Speed governor" below.
- **Оберти (TACHO) / Tacho (RPM) calibration** (aztec): live frequency, pulses per revolution,
  tacho RPM and RPM source; reference-RPM calibration, a manual ppr select and Reset (see below).

**Тести / Tests** (bench checks):
- **Manual control**: Take / Release control, gear buttons, steering, throttle and brake sliders.
  Disabled while MAVLink control is active. Next to the brake value the service-brake state is
  shown (aztec, iBooster); a brake sent while the unit is unavailable is kept as the target (the
  brake acts as soon as the unit is ready) and the reply says "(brake unavailable)".
- **Ignition & lighting**: ignition OFF / ACC / START, front light, wheel lock (if fitted), the
  **12 V battery** tile and its calibration, and their telemetry. (aztec has no boost board: the
  24 V rail button and reading are gone; `set_boost` is still accepted but only replies "Boost rail
  not fitted".) Since 1.5.34 the lock is set only here or from the ground station, not from the RC
  transmitter; it stays as set until changed here or from the GCS and is released after a reboot.
  Under the lock, since 1.6.3, the button "💦 Омити фари" / "💦 Wash
  headlights" (`wash_headlights`, no value, any input source): one pulse of the washer pump on
  Relay_8 for the duration set in Calibration → Headlight washer; while it runs the button is
  highlighted and counts down (`washer_on`, `washer_left_ms`); a new press restarts it. No stop
  button: the pulse ends by itself, and ignition OFF or a start stops it at once. The reply is shown
  under the button: "Headlight washer ON for N.N s" / "Headlight washer restarted for N.N s", or in
  the error colour "Headlight washer refused - ignition is OFF" / "- engine start in progress" / "-
  relay board unavailable" / "- washer not fitted - enable it in Calibration". With the ignition OFF
  a muted hint "Works only with the ignition on" is shown and the button stays clickable; while the
  washer is not fitted (`washer_fitted` false or absent) the button is disabled and greyed with the
  hint "Омивач не ввімкнено — Калібрування → «Омивач фар»" / "Washer not enabled — Calibration →
  Headlight washer". Telemetry keys: `washer_fitted`, `washer_on`, `washer_left_ms`,
  `washer_pulse_ms`.
- **Relay test**: eight buttons "Relay 1…8" with the relay function (quad bike labels when the
  wheel lock is fitted, aztec labels otherwise; since 1.6.3 Relay 8 is "омивач фар" / "headlight
  washer" on both, Relay 7 stays "spare" — testable whatever the washer switch says); an energised
  relay is highlighted. Switching a
  relay on needs ignition OFF, light off, the wheel lock released (if fitted) and a healthy relay
  board. The subtitle shows the active relay board ("Board: XL9535 @0x20 (auto)"); relay numbers
  mean the same relays on either board.
- **🅿️ Стоянкове гальмо / Parking brake** (aztec only, shown when telemetry carries
  `pbrake_state`): Apply / Release with a second-press confirmation, state, remaining time, travel
  time, throttle release point and direction. See "Parking brake" below.

**Система / System**:
- **System maintenance**: debug output on/off, RPM boost test, firmware upload (OTA), "What's new".
- **Плата реле / Relay board**: Auto / PCA9557 / XL9535 / TCA9554 (Relay_v2) selector, the active board line, a
  "Reboot to apply" note and the detection error (see "Relay board selection" below).
- **Мережа / Network**: the access point SSID and IP address as reported by the firmware
  (read-only; network settings will be added later).
- **Журнал подій / Event journal** (after Network): the last 100 journal lines (monospace, newest
  at the bottom) with a source filter (All, SYS, SRC, STEER, VESC, CAN, I2C, RELAY, SNAP, RTC),
  Refresh, Download and Clear (with a confirm). It refreshes on open and every 5 s while the System
  section is visible. The header shows the self-recovery counters VESC / CAN / I2C (`vesc_resync`,
  `can_reinit`, `i2c_unlock` since boot) and the journal size (`journal_bytes`); when the journal
  cannot write to flash (`journal_bytes` = −1) a red note says so. A **«Запис у flash» / "Write to
  flash"** toggle (default **OFF**, from telemetry `journal_fs`) switches the journal's flash writes;
  the "Storage" row shows "RAM only" / "flash" and the number of lines held in RAM. See "Event
  journal" below.

**Odometer / trip (read-only):** the Speed card **displays** the total odometer (`odo_km`) and the
trip distance (`trip_km`), both in km to 3 decimals and both shown whatever the sensor's health —
distance already driven is not invalidated by the sensor going quiet. The portal offers **no reset
control**: clearing the trip is a **ground-station action only** (`MAV_CMD_USER_1`, see
`MAVLINK_SETUP.md` → "Trip reset"), because the operator drives from the GCS and not from the
vehicle's own WiFi. The odometer cannot be reset at all.

**Engine hours (read-only):** the Vehicle Data (CAN) card **displays** the engine hour meter
(`engine_hours`) in hours to 2 decimals, shown whatever the CAN status — accumulated running time is
not invalidated by the bus going quiet, it merely stops growing — and the portal offers **no reset**,
because the meter has no reset on any interface (see `MAVLINK_SETUP.md` → "Engine hours"). The trip
hours ("мотогодини місії", `engine_trip_hours`) are displayed the same way directly beneath it, also
read-only: they are zeroed by the **ground-station** trip reset, the same `MAV_CMD_USER_1` that
clears the trip distance.

**Speed limit (read-only):** the throttle limiter's ceiling comes **only** from the autopilot's
`SPEED_MAX` parameter (`speed_limit_kmh` in telemetry; `0` / "none" means no limit). The web
portal has no maximum-speed box and no limiter on/off button.
See `MAVLINK_SETUP.md` → "Autopilot speed limit (`SPEED_MAX`)".

**Limiter floor (Speed limit and steering card):** the one limiter setting — the lowest throttle the speed
limiter may leave at and above the limit, 0–20 % (default **0 %** = the calibrated idle position,
which holds the limit most tightly). A higher floor softens engine braking at the cost of a limit
that may not hold. Saved with `set_speed_limit_floor` to NVS `"speed"` / `thr_floor`, reported as
`speed_limit_floor`; out-of-range values are refused by the page and by the firmware. The floor
alone never limits: with no `SPEED_MAX` the throttle passes through. The limiter row ("Limiting
X %", with "at floor" when the ceiling sits on the floor) turns into a warning badge **"Limiter at
floor, speed above limit"** when the ceiling has been at the floor for 2 s while the speed stays
above the limit (`speed_limit_sat`), and reads "Limiter was at floor…" for 10 s after it clears
(`speed_limit_sat_held`, held by the firmware so every client shows it). It means the floor is too
high or the vehicle is going downhill — the limiter does not brake.

**12 V battery (Ignition & lighting card):** the battery (+) is wired to X10 pin 3 and measured on
GPIO9 through the 200K/24K divider (÷9.33); it is the "ECU voltage" (`ecu_voltage`, V, calibrated)
because the Delphi MT05 ECU never answers OBD PID 0x42, and it is reported **whether or not CAN is
connected**. Telemetry: `ecu_voltage`, `ecu_voltage_low`, `bat_v_raw` (V before calibration),
`bat_v_cal` (factor), `bat_v_valid` (false = nothing on X10, raw ≤ 5 V; the tile then reads "not
connected"). The tile shows the calibrated voltage and "raw X.XX V × cal 1.000". **Calibrate:**
measure the battery terminals with a multimeter, type the reading (8–16 V, step 0.01) and press
**Calibrate** — the page sends `cal_bat_v` with `value` = the measured volts; the firmware computes
`cal = measured / raw` from its current averaged raw reading, refuses a factor outside 0.80–1.20 or a
missing battery, saves it to NVS `"bat12"` / `cal` and applies it at once. **Reset** sends
`reset_bat_v_cal` (factor 1.0, saved). The "Attention" box shows "12 V voltage low" below 11.8 V
(cleared above 12.1 V) only while `bat_v_valid`, never while the starter relay is on and for 2 s
after.

**Speed governor (Calibration → "🎯 Регулятор швидкості" / "Speed governor", since 1.5.35):** with
the switch **ON** and an effective speed limit (`SPEED_MAX` from the autopilot; on the buggy also the
gear ceiling L 45 / H 75 / R 20 km/h) the throttle input — RC channel 2 above centre or the web
throttle slider in Tests → Manual control — is a **speed setpoint**: ≤ 5 % = stop (idle at once),
then from ≈ 5 km/h (at most half the limit) up to the limit at 100 %. A closed loop on the wheel
speed sets the throttle; the ceiling limiter stands down meanwhile. The switch is **ON by
default** on the buggy since 1.6.11 (where it was never pressed; a saved state is kept). With the
switch **OFF**, or ON without a limit, the throttle path is exactly as before.

- **Low-speed direct zone (since 1.6.8).** Below the take-over speed **"Регулятор вмикається від" /
  "Governor takes over from"** (`gov_dz_eng`, default 1.8 m/s ≈ 6.5 km/h) the stick is a **direct
  throttle** through the limiter path (as with no governor), capped at **"Прямий газ на малій
  швидкості, макс." / "Direct throttle at low speed, max"** (`gov_dz_max`, default 100 % = no cap), so
  moving off and creeping onto a platform have no governor delay. The governor takes over on the
  first speed reading at or above the take-over speed, bumplessly: it starts from the throttle last
  commanded, its integrator capped at the take-over throttle limit. It hands back to direct when the
  reading stays below **"Повернення до прямого газу нижче" / "Back to direct throttle below"**
  (`gov_dz_rel`, default 1.0 m/s ≈ 3.6 km/h) for 600 ms (three sensor windows) — the throttle then
  blends to the stick value at the throttle rate — or **at once** on a stop request (stick ≤ 5 % or a
  brake) below the take-over speed, so the next nudge is direct again. A web brake ≥ 5 % holds the
  throttle at idle in the zone. A stick of 5 % or less is not a stop in the zone: it passes through
  as a direct throttle of 0–5 %, as with the governor off. Leaving the zone for an ungoverned state
  (governor switched off, no speed signal, no limit, N / UNKNOWN clip) does not step the throttle up:
  it moves from the throttle in use to the new value at the throttle rate (into the 8.5 % clip only
  upward; a brake keeps it at idle until released). Governor row: "мала швидкість — газ напряму (регулятор від NN км/год)"
  / "low speed — direct throttle (governor from NN km/h)"; the limiter's "Limiting" row stays visible
  and the web throttle slider shows "газ напряму" / "direct throttle". The zone applies in every gear
  with a limit (L, H and R). **"Governor takes over from" = 0 switches the zone off** (the governor
  as in 1.6.7; rollback without reflashing).
  - **Hysteresis and the speed quantum.** The buggy's sensor gives 138 mm per pulse (15 pulses/rev,
    2070 mm), so one speed step is 0.69 m/s per 200 ms window. The defaults sit **between** pulse
    counts: 1.8 m/s = the first window with ≥ 3 pulses (2 pulses read ≤ 1.38 and never engage),
    1.0 m/s = windows with ≤ 1 pulse. The two speed rows show km/h and pulses per 200 ms from the
    stored calibration (`speed_ppr` / `speed_circ_mm`) — check it after a calibration change.
  - **Use-time clamp** (stored values are never rewritten): `engageEff = min(eng, 0.75 × L)`,
    `releaseEff = max(0, min(rel, 0.75 × vMin, engageEff − q))` with `vMin = min(1.4 m/s, 0.5 × L)`
    and `q` = mm per pulse / 200 ms. At 10 km/h and above the defaults pass unchanged; at 5 km/h
    they become ≈ 1.04 / 0.35 m/s, at 3 km/h ≈ 0.63 / 0 (then only a stop request returns to
    direct). When the value in use differs (for any of the three clamps), the row shows "діє NN км/год
    (скориговано прошивкою)" / "in use NN km/h (adjusted by the firmware)"; telemetry
    `gov_dz_eng_eff` / `gov_dz_rel_eff`.
  - **Overshoot at low limits.** At a 10 km/h limit the governor takes over at 6.5 km/h, with the
    reading 0.2–0.3 s late, and the limiter stands down in ACTIVE: with a large stick the speed can
    briefly exceed the limit right after the take-over. Mitigations (operator side): lower "Direct
    throttle at low speed, max", the take-over throttle limit, or the take-over speed.

- **It never brakes.** Downhill it closes to idle; the governor row then shows the badge
  **"Регулятор на холостому, швидкість вища за задану — гальмуйте" / "Governor at idle, speed above
  setpoint — brake"** (after 2 s, kept 10 s after it clears; web only).
- **No speed signal = direct throttle (fail-open).** With an invalid speed reading — also from boot
  until the wheels have turned once — the governor does not act and the throttle moves at the
  throttle rate to the direct value: **full stick = full throttle**. Both speed cards show the red
  banner **"Регулятор не діє: немає сигналу швидкості — газ напряму (повний газ = повний газ)" /
  "Governor not acting: no speed signal — direct throttle (full stick = full throttle)"**, and the
  ground station gets `STATUSTEXT` "Gov: NO SPEED - direct throttle" (after 2 s with the stick
  above 5 %, then every 10 s), and "Gov: speed OK - governing" when it governs again.
- **Bypass:** in N / unknown gear, during a gear change (boost or idle hold), during throttle
  calibration and in fail-safe the governor is bypassed; RC brake and a web brake ≥ 5 % close the
  throttle at once while it governs. The autopilot mode is not consulted (use it in MANUAL).
- **Governor row** (Diagnostics "Speed" and Calibration "Speed limit and steering"): "вимкнено" /
  "off", "немає ліміту — газ напряму" / "no limit — direct throttle", "обхід (N / перемикання)" /
  "bypassed (N / shift)", "немає швидкості — газ напряму" / "no speed — direct throttle", or
  "мала швидкість — газ напряму (регулятор від NN км/год)" / "low speed — direct throttle (governor
  from NN km/h)", or "активний: NN км/год, газ NN %" / "active: NN km/h, throttle NN %". While it is active the
  limiter's "Limiting" row is hidden, and the web throttle slider shows "→ NN км/год" (the setpoint).

Settings (NVS `"speed"`, per vehicle, saved first and applied after a successful write; a
compiled default applies **only until a value is saved** — a stored value is never replaced, also
not by a later firmware with other defaults):

| Setting | Command | NVS key / telemetry | Range | Default, buggy (`aztec`) | Default, quad bike (`master`, `old-board`) |
|---|---|---|---|---|---|
| governor on/off | `set_gov_enabled` (bool) | `gov_en` | — | **on** (since 1.6.11) | off |
| Kp, % per m/s | `set_gov_kp` | `gov_kp` | 0.2–10 (step 0.1) | 7.0 | 3.0 |
| Ki, %/s per m/s | `set_gov_ki` | `gov_ki` | 0–5 (step 0.1) | 2.0 | 1.0 |
| setpoint acceleration, m/s² | `set_gov_acc` | `gov_acc` | 0.3–3.0 (step 0.1) | 3.0 | 1.0 |
| setpoint deceleration, m/s² | `set_gov_dec` | `gov_dec` | 0.5–5.0 (step 0.1) | 0.5 | 2.5 |
| take-over throttle limit ("Максимальний газ при переході"; formerly start throttle limit), % | `set_gov_launch` | `gov_launch` | 1–40 (step 0.5) | 40 | 10 |
| take-over speed ("Регулятор вмикається від"), m/s | `set_gov_dz_engage` | `gov_dz_eng` | 0 (zone off) or 0.5–4.0 (step 0.05) | 1.8 | 1.8 (after the port) |
| back to direct below ("Повернення до прямого газу нижче"), m/s | `set_gov_dz_release` | `gov_dz_rel` | 0–3.0 (step 0.05) | 1.0 | 1.0 (after the port) |
| direct throttle at low speed, max ("Прямий газ на малій швидкості, макс."), % | `set_gov_dz_max` | `gov_dz_max` | 5–100 (step 1) | 100 | 100 (after the port) |

The buggy's Kp / Ki / acceleration / deceleration / take-over limit defaults (since 1.6.8) are the
pilot's field values, the only set validated on the Aztec (before: 1.0 / 0.35 / 1.0 / 2.5 / 4 %); a
board that stored its own values keeps them. The take-over throttle limit keeps its NVS key, telemetry
key and command (`gov_launch`, `set_gov_launch`): a value stored under its old name stays in use. On
the engage slider values between 0 and 0.5 snap to 0 or 0.5.

Each setting is a slider: the label with the value in use on the right, then "−", the slider and
"+", with the range ends written under the slider. Releasing the slider sends ONE command (nothing
is sent while dragging); each "−" / "+" tap moves one step and sends one command — use them for the
0.1 steps, which are too fine for a thumb on a phone. Telemetry does not move a slider while it is
held or until it confirms the sent value (≤ 3 s); a refusal, no connection or a disconnect puts the
slider back on the value in use. The sliders stay disabled ("--") until telemetry carries the
values. The page names no default number (it is shared by both vehicles; the sliders show the values
in use). The switch and each setting have their own small ⓘ icon beside the label: it opens a short
help for that one setting — what it is, what "more" and "less" do, and which symptom calls for
changing it, by how much.
Replies: "Speed governor ON/OFF", "Governor Kp set to 1.50", "Governor Kp out of range (0.2-10)",
"Failed to save the governor setting" (same shape for Ki, acceleration, deceleration, take-over
throttle limit — "Governor take-over throttle limit set to 40.0"); "Governor direct-zone engage set to
1.80 m/s", "Governor direct-zone release set to 1.00 m/s", "Governor direct-zone ceiling set to
100 %", "Governor direct-zone engage out of range (0 or 0.5-4.0 m/s)", "… release out of range
(0-3.0 m/s)", "… ceiling out of range (5-100 %)". Accepted from any input source. Telemetry:
`gov_en`, `gov_state` (`off` / `nolimit` / `bypass` / `nospeed` / `lowspeed` / `active`), `gov_sp`
(setpoint, km/h, 0 unless active), `gov_out` (%, 0 unless active), `gov_sat`, the eight settings
(`gov_dz_eng` / `gov_dz_rel` m/s, `gov_dz_max` %) and the thresholds in use `gov_dz_eng_eff` /
`gov_dz_rel_eff` (m/s, 0 when the zone is off or there is no limit).

**Field tuning** (web page only; start from this vehicle's defaults — buggy Kp 7.0 / Ki 2.0 / acc 3.0 /
dec 0.5 / take-over limit 40 %, quad bike Kp 3.0 / Ki 1.0 / acc 1.0 / dec 2.5 / take-over limit 10 %;
check on the card that these are the values in use). Tune at the **10 km/h** limit first, then only check 20 and 30 km/h; one
value at a time, at most five runs per value:
1. *Preparation (governor OFF)*: flat ground, speed sensor calibrated; on the buggy use L. Note the
   throttle % at which the vehicle creeps, the steady throttle at 10 / 20 / 30 km/h, the response to
   a +1 % step at 10 km/h, and the stored throttle calibration (idle / full µs).
2. *Launch and take-over*: `SPEED_MAX` 2.78 m/s (10 km/h), governor ON. With the direct zone on
   (default) the launch is direct throttle: check the take-over at ≈ 6.5 km/h — a sag (throttle
   drop) → raise the take-over throttle limit by 5 %; an overshoot right after it → lower the
   take-over limit by 5 % or "Direct throttle at low speed, max"; flipping between "low speed" and
   "active" at a steady speed → lower "Back to direct throttle below". **Only with the zone off**
   (take-over speed 0): stick to 100 % from rest; does not move within ≈ 2 s on a slope → raise the
   take-over throttle limit by 1 %; lurches when the clutch takes up → lower it by 1 %.
3. *Hold 30 s*: **hunts** (±1 km/h or more, period ≈ 2–4 s, throttle swinging with it) → lower Kp by
   ≈ 20 % and set Ki = Kp / 3 (buggy 7.0 / 2.0 → 5.6 / 1.9 → 4.5 / 1.5; quad 3.0 / 1.0 → 2.4 /
   0.8 → 1.9 / 0.65); never raise the throttle rate to cure it. A throttle flicker of ± 0.5 % with a
   calm speed is normal on the quad. **Slow swing** (period ≥ 5 s, throttle in single ≈ 0.3 % steps)
   → the throttle servo resolution limit: lower Ki by 0.1 and note it (a linkage using more servo
   travel is the fix). **Sluggish** (a 1 km/h gap takes > 8 s, a small slope costs > 5 km/h) → raise
   Kp by ≈ 20 % with Ki = Kp / 3; at the first sign of hunting go back one step.
4. *Steps* 30 → 100 → 30 % at 10 km/h: overshoot > 1.5 km/h → acceleration −0.2 m/s²; closing too
   abruptly → deceleration −0.5 m/s².
5. *Hill*: up — a dip of a few km/h recovering within ≈ 10 s is expected; down — the at-idle badge,
   brake.
6. *20 and 30 km/h* with the 10 km/h values; if they hunt while 10 km/h does not, lower Kp until all
   three are calm. The 10 km/h tune wins.
7. *Buggy only*: repeat in L, once in H at 10 km/h (rougher around the clutch take-up — expected) and
   in R (R ceiling 20 km/h).
Record the final values; a default changes in code only for that vehicle's branch.

**Parking brake (aztec, Tests → "🅿️ Стоянкове гальмо" / "Parking brake"):** the cable actuator on
X7, driven by time. Applied only by an operator command (web card or GCS), never automatically;
refused above 3 km/h. Released by the Release button / GCS, by the throttle drive-away (throttle
> 10 % in L/H/R with the ignition on), and, **since 1.5.37, by a new service-brake press**:

- **Service-brake release.** With the parking brake applied (or "Unknown"), pressing the service
  brake — RC, GCS joystick or the web Brake slider — releases it. While the iBooster is available
  the run starts only when it reports **"reached"** (the rod within 0.2 mm of the pressed target,
  stalled by hydraulic pressure, or at its stroke stop; since 1.6.0 — before it was a time
  estimate), so the service brake takes the load first; a press let go before that does nothing.
  **While the iBooster is not available** (ignition off / asleep, starting, lost, fault) **a press
  releases at once and the service brake does not hold: nothing holds the buggy** (owner decision
  2026-11-23). If the iBooster is ready but its rod does not move for 3 s under the press ("no
  move", journal `BRAKE W no_move`), the hand-over is cancelled and the parking brake stays
  applied — use Release. It needs a **new** press: a brake already held when the
  parking brake was applied does not release it — let go and press again. Any gear, any ignition
  state. The release itself is the usual run (throttle held at idle in L/H/R up to the release
  point; the run completes if the brake is let go). No new control or telemetry key; the card's ⓘ
  explains it.
- **RC-loss consequence (accepted by the owner, "no protection").** The automatic brake on RC
  loss (BlueOS Copilot, ≈ 25 %, 15 s by default) is also a press: the parking brake releases, and
  when the automatic brake ends **nothing holds the buggy** — on a slope or a trailer ramp it rolls.
- **Trailer ramp procedure.** N, engine off (or idling in N), parking brake applied. Press and
  **hold** the service brake firmly; wait until the card shows "Releasing…" and then "Released";
  check the buggy stays put on the service brake alone; then ease the service brake off and roll
  down under control, no throttle. The ignition must be on (ACC is enough): with it off the
  iBooster sleeps and a press releases the parking brake with no service brake at all.
- The firmware never moves or holds the service brake for this; after the release only the
  service brake (and so the link) holds the buggy.

**Relay board selection (System → Relay board card):** three relay boards are supported on header
X15 / I2C2, one at a time: the custom **PCA9557** board at `0x1F`, the **XL9535-K8V5** at
`0x20`–`0x27` (pads A0–A2, default `0x20`) and, since 1.6.9, the owner's **Relay_v2** board with a
**TCA9554** at `0x20`–`0x27` (as built `0x27`). The firmware picks the board **once at boot**, before
any relay is written, from the stored setting — NVS `"relay"` / `board` (uint8: 0 = `auto`, default;
1 = `pca9557`; 2 = `xl9535`; 3 = `tca9554` since 1.6.9; an absent or out-of-range value means `auto`
and is not rewritten). The XL9535 and the TCA9554 share `0x20`–`0x27`: when exactly one address
there answers, a short **read-only kind probe** (address, pointer `0x03`, pointer `0x06`, address —
no data byte, run twice, both runs must agree; see `GPIO_PINOUT_CUSTOM_BOARD_S3.md` §6b) tells them
apart. `auto` uses whichever board answers, and for `0x20`–`0x27` the kind the probe reports; with
**both** boards, **no** board, **several** devices in `0x20`–`0x27`, or an inconclusive probe
(`kind_unknown`) nothing is guessed: no relay is switched on, every relay command is ignored,
`io_relay_fault` is true and the reason is shown. A manual `pca9557` selects that board when both
are connected; a manual `xl9535` / `tca9554` never picks between two addresses, is a fault
(`cfg_mismatch`) if nothing answers in `0x20`–`0x27` or the probe positively finds the other chip,
and is the fallback when the probe is inconclusive (the chosen kind is used, with a log and journal
warning `RELAY W board_probe`). The selector (Auto / PCA9557 / XL9535 / TCA9554 (Relay_v2)) sends
`{"cmd":"set_relay_board","value":"auto|pca9557|xl9535|tca9554"}` (any input source, any ignition
state); the firmware saves it first and replies "Relay board set to … — takes effect after reboot" —
**the running board never changes until a reboot**. Errors: "Relay board must be auto, pca9557,
xl9535 or tca9554", "Failed to save the relay board setting". Telemetry (every frame):
`relay_board` (`"pca9557"` / `"xl9535"` / `"tca9554"` / `"none"`), `relay_board_addr` (7-bit
address as an integer, `null` when `"none"`), `relay_board_cfg` (stored setting, incl. `"tca9554"`),
`relay_board_reboot` (stored setting differs from the one used at boot) and `relay_board_error`
(`null` or `both_found`, `none_found`, `multiple_xl9535` — two or more devices in `0x20`–`0x27`, the
token is kept for compatibility —, `cfg_mismatch`, `init_failed`, `kind_unknown` since 1.6.9). Every
relay write is verified on the expander's pins; after a relay-board reset (e.g. an XL9535 VIN
glitch) the firmware re-initializes the latched board every second until the relays verify again
(it never re-probes or changes the kind).

**Tacho (RPM) calibration card:** engine RPM comes from the ECU tachometer wire (grey J1 pin 6)
through a PC817 on X3 / GPIO14 (wiring: `GPIO_PINOUT_CUSTOM_BOARD_S3.md` §7a); CAN RPM is the
fallback. The card shows `tacho_hz` (one decimal), `tacho_ppr`, `tacho_rpm` and `rpm_source`, and
"немає імпульсів" / "no pulses" while `tacho_hz` is 0. **Calibrate:** with the engine running, type
the reference RPM (300–8000) from the dash — or from the crank sensor, RPM = crank Hz × 60 / 23 —
and press **Calibrate**: the page sends `cal_tacho_ppr` with `value` = the reference; the firmware
computes `raw = Hz × 60 / reference` from its current averaged frequency, snaps it to the nearest of
0.5, 1, 2, 3, 4 and replies e.g. "Tacho: 26.1 Hz × 60 / 1550 = 1.01 → ppr 1". It refuses (old ppr
kept) with no pulses, a reference outside 300–8000, or `raw` more than ±25 % from the snapped value.
**Apply** sends `set_tacho_ppr` with the selected ppr (only 0.5/1/2/3/4 accepted). **Reset** sends
`reset_tacho_ppr`: the stored key is removed and ppr goes back to 1. The ppr lives in NVS `"tacho"` /
`ppr`; storing it also marks the tacho fitted from boot (a stopped engine then reads 0 from the tacho
instead of CAN). All three commands work from any input source; replies start with "Tacho" and are
shown in the card's status line. Telemetry (always emitted, not gated on CAN): `engine_rpm`
(effective), `rpm_source` ("TACHO" / "CAN" / "NONE"), `tacho_hz`, `tacho_ppr`, `tacho_rpm`.
Since fw 1.5.10 the RPM is the **median** of the last 8 periods (in 1.5.10 only, edges closer than
0.5 × that median to the last accepted edge were also rejected — removed in 1.5.11, see below). A monospace **Діагностика / Diagnostics**
block under the tiles shows the raw signal for remote diagnosis — telemetry: `tacho_periods` (string,
the last 8 accepted periods in ms with one decimal, oldest first, e.g. `"42.9 43.1 21.4 21.6 42.8"`,
`""` before the first period; kept after the engine stops), `tacho_min_ms` / `tacho_max_ms` (float,
shortest / longest accepted period in the last 1 s window, 0 = none), `tacho_acc` / `tacho_rej`
(integers, accepted / rejected edges per second over that window) and `tacho_rej_total` (rejected
edges since boot). Healthy signal: alike periods and `tacho_rej` ≈ 0; halves (21 ms among 43 ms) or a
high `tacho_rej` mean noise on the TACHO wire — see `GPIO_PINOUT_CUSTOM_BOARD_S3.md` §7a.
Since fw 1.5.11 the lock window is gone: the ISR sees both edges and a rising edge counts only when
the LOW before it and the HIGH after it each last ≥ 2 ms (`TACHO_MIN_LEVEL_US`); bounce on an edge,
glitches inside a level and narrow spikes are counted in `tacho_rej`. The block gains a line
**high / low, ms: 10.7 / 10.9 (high min/max 10.2 / 11.1)** — telemetry `tacho_hi_ms` (float, the last
high span), `tacho_lo_ms` (float, the last validated low), `tacho_hi_min_ms` / `tacho_hi_max_ms`
(float, shortest / longest high span in the last 1 s window); all ms with one decimal, 0 = none yet.
**Reading the ppr from it** (the ECU TACHO is a ≈50 % duty square wave): high ≈ low ≈ **10.7 ms**
with periods ≈21.4 ms (≈46 Hz at a 1400 RPM idle) means the ECU gives **2 ppr** (the 1.5.10 doubles
were missed pulses); high ≈ low ≈ **21.5 ms** with periods ≈43 ms (≈23 Hz) means **1 ppr** (the
1.5.10 halves were a spurious edge at the slow falling edge, now rejected). Then calibrate against
the dash. A `tacho_hi_min_ms` well below `tacho_hi_ms` means glitches inside the high pulse.

**Measuring pulses per revolution (Speed sensor card):** lift the wheel off the ground, put the
transmission in neutral and put a chalk mark on the tyre. Enter the number of turns (1–20, default
5), press **Start**, turn the wheel by hand exactly that many turns in one direction, wait until the
live count stops changing and press **Stop**. The page computes the result from the firmware's
running pulse total (`speed_pulse_total` in telemetry; the firmware keeps no measurement state) and
shows "N / turns = x.x → R". A fractional part of 0.2 or more is flagged: the turns were inexact or
pulses were missed, so repeat. The sensor has no direction channel, so turning back also **adds**
pulses: on an overshoot, Cancel and start again. The hand-turned distance is added to the odometer
and trip like any pushed distance (about 2 m per turn). Nothing is stored until **Save as
pulses/rev**, which sends the usual `speed_cal_ppr`; a disconnect or a page reload drops the
measurement.

**Event journal (System → Event journal):** a persistent post-mortem record kept on LittleFS as two
plain-text files, `/events.log` (active) and `/events.1` (previous), 128 KB each (≈ 1500 lines,
≈ 17–20 powered hours per file at the idle rate). When the active file is full it is renamed to
`/events.1` (the old `.1` is deleted). Lines are buffered in RAM and written to flash at most once per
second, never while the steering motor is being driven (deferred up to 10 s), and just before a
controlled reboot (OTA). The last 16 unflushed lines also sit in RTC memory and are replayed after a
panic / watchdog / software reset behind an `RTC I replay` line; up to ≈ 1 s of events is lost on a
power cut. A boot counter (NVS `journal`/`boot`) numbers the boots.

**Flash-write switch (default OFF).** Everything above about files applies only while «Запис у
flash» / "Write to flash" is on (NVS `journal`/`fs`, uint8, default 0; survives a reboot). While it is
**off** (the default, so an untested vehicle never sees a flash-erase stall from the journal) the
journal does no LittleFS writes at all — no flush, no rotation, no file access at boot — and runs in
RAM: the newest ≈ 4 KB of lines (`JOURNAL_RAM_BUF_BYTES`, ≈ 45–55 lines; oldest lines dropped) plus
the RTC ring (last 16 lines across a reset). Dedupe, SNAP every 60 s, counters and replay work as
usual; `journal_bytes` reports the RAM bytes, `jflush_max` stays 0, the pre-OTA flush is skipped.
**Everything is lost at power-off.** Files from an earlier period with writes on are still served
(read-only) by tail and download, before the RAM lines; with writes off each part is preceded by a
label line `# --- flash: … ---` / `# --- RAM only: … ---`. Switching is journaled so gaps are
explainable: on → `SYS I journal_fs on=1 ram_dropped=N` and the RAM lines are written to flash at
once; off → `SYS I journal_fs on=0`, one final flush, then the files are left alone (both flushes
still wait for the steering motor, at most 10 s). Clear deletes the files in either mode.

Line format (ASCII, ≤ 120 bytes): `<boot> <uptime_s.mmm> <SRC> <LVL> <event> k=v k=v ...`, levels
`I`/`W`/`E`, sources `SYS SRC STEER VESC CAN I2C RELAY SNAP RTC`; each boot starts with
`# boot=N fw=… reset=…`. The same (source, event) is written at most once per 2 s; repeats are counted
as `sup=N` on the next line of that pair. Examples:

```
47 0.412 SYS I boot reset=POWERON fw=1.5.26 heap=131560 prev_heap_min=?
47 612.447 VESC W resync state=PAYLOAD idle=287 bytes_since_good=1412 drop=1
47 980.113 CAN W lws_silent ms=1200 obd_alive=1 -> reinit
47 980.120 CAN I reinit reason=lws_silent result=ok attempt=1
47 2210.551 I2C W bus_stuck sda=0 scl=1 clocks=3 released=1 reinit=1 by=relay err=5 runs=1
47 60.001 SNAP I heap=126840 min=118204 loop_max=4 jflush_max=38 vin=24.0 fet=40.1
47 60.001 SNAP I lws_fps=100 vesc_good=198 drop=0 resync=0 can_reinit=0 i2c_unlock=0
47 60.002 CAN I stats rx=6000 drop=0 hwm=3 ovr=0 int=5990 poll=10 tx=180 txf=0 bmax=310 miss=0
```

`CAN I stats` (fw 1.5.38, every 60 s): per-window counts of the CAN task — `rx` frames read, `drop`
receive-queue drops, `ovr` MCP2515 RX overflow flags, `int` INT wake-ups, `poll` frames found on a
poll wake, `tx` / `txf` frames sent / failed, `miss` LWS frames missed by the decoder — and the
window maxima `hwm` (receive-queue depth) and `bmax` (longest receive / transmit service pass of
the task, µs; init, re-init and filter-change time is excluded and shown as `cmd_max_us` on the
console `[CAN] task:` line). A chip left down by a failed re-init is retried by the task every 5 s:
`CAN I reinit reason=task_retry result=ok attempt=N after_s=S` when it comes back. Also from the CAN
task: `CAN I init result=ok attempt=1 after_s=0 stk=N` at boot (`stk` = free task stack, bytes),
`CAN E init result=fail …` once if the controller is not ready at power-on and `CAN I init
result=ok attempt=N after_s=S` when a 5 s retry succeeds, `CAN W int state=dead` / `CAN I int
state=ok` when the INT line stops / starts waking the task.

`BRAKE I episode` (aztec, fw 1.6.1): one line per service-brake request episode, written when the
brake state leaves BRAKING / RELEASING (back to READY, or to LOST / FAULT / STARTING / ASLEEP — then
after that slot's `state` line); a re-press during RELEASING continues the same episode. Example:
`BRAKE I episode ms=4210 rod_max=9.85 spd_min=5 runout=103..103 stop=0`. Fields: `ms` episode
duration; `rod_max` highest fresh rod position, mm (`-` if none); `spd_min` lowest vehicle-speed byte
sent to the unit (`0x38B` byte 2, 0.4 km/h per count; since 1.6.1 never below 5 = 2 km/h, also with
the buggy standing or the speed sensor invalid); `runout=<min>..<max>` the lowest and highest
non-zero pressure ceiling the unit reported (`0x38F` byte 3, bar), sampled only after the unit
accepted the request and while the request is sent (`-` if no non-zero sample); `stop=1` the unit
reported 0 at least once (rod at the stroke stop). How to read it: `runout=103..103` = the unit
reported its high ceiling throughout (what the 1.6.1 speed floor is meant to give); `51` anywhere
(`51..51`, `51..103`) = the low ceiling (1.6.0 at standstill gave 51) — report it; `stop=1` = the
stroke stop was reached. Whether a higher reported ceiling means more real brake pressure is not
verified. Normal BRAKING / RELEASING transitions themselves are still not journaled. The line is
subject to the 2 s dedupe: pumping the brake gives at most one `episode` line per 2 s, the next
written one carrying `sup=N`.

The VESC link lines (`link_lost`, `link_up`, `link_down_snap`) use compact keys to stay within the
line limit: `st` parser state, `bsg` bytes since the last good packet, `good`, `crc` / `stop` dropped
packets, `rs` resyncs, `vin`, `fet`, `fault`, `down_ms`. The snapshot is written every 60 s as two
`SNAP` lines.

HTTP API (text/plain, streamed; the main loop never waits for a reader):
- `GET /api/events?tail=N` — the last N lines (default 100, max 500), RAM lines included, oldest
  first. Headers: `X-Journal-Fs` (`0`/`1`) and `X-Journal-Ram-Lines` (lines held in RAM).
- `GET /api/events/download` — `/events.1` then `/events.log`, then the RAM lines, as one attachment
  (`<SSID>-events-boot<N>.log`). Rotation is postponed while it streams.
- `GET /api/events/config` → `{"fs":false}` — the flash-write switch.
- `POST /api/events/config` with `{"fs":true}` / `{"fs":false}` → `{"success":true,"fs":…}`
  (400 `{"success":false,"message":…}` for invalid JSON or a missing boolean `fs`). Applied by the
  main loop on its next iteration (persisted to NVS, `journal_fs on=…` line, flush).
- `POST /api/events/clear` — deletes both files and the RAM buffer (executed by the main loop) and
  writes `SYS I journal_cleared`; answers `{"ok":true}`. The boot counter is kept. Refused (409,
  `{"ok":false,…}`) while a service-brake request is active or the buggy moves (aztec 1.6.0).

**OTA Firmware Update** (Система → System maintenance):
> **aztec 1.6.0:** a web firmware or LittleFS upload is refused before anything is written
> ("OTA refused: brake applied or vehicle moving", HTTP 409) while a service brake is commanded or
> applied (iBooster BRAKING / RELEASING) or the wheel speed is valid and above 1 km/h; ArduinoOTA is
> not served then (the upload invitation times out; one console line). An invalid speed counts as
> standing. A web upload already running when a brake is commanded or the buggy starts moving is
> **aborted** ("OTA aborted…"): a firmware upload leaves the old firmware running; an aborted
> **LittleFS** upload leaves the web page missing until a LittleFS upload by USB or ArduinoOTA.
> A flash erase stalls the CAN task that keeps the brake applied.

1. Build new firmware: `pio run`
2. Locate firmware binary: `.pio/build/esp32-s3-devkitc-1/firmware.bin`
3. Click "Click to select firmware (.bin)" on web portal
4. Select the firmware.bin file
5. Click "Upload Firmware"
6. Vehicle will enter safe state, update, and reboot automatically

## Input Source Priority

The system enforces this priority hierarchy:

1. **S-bus (Highest)** - When S-bus signal is active, web control is disabled
2. **Web** - When S-bus inactive, web commands are accepted
3. **Fail-safe (Lowest)** - When both sources inactive, vehicle enters safe state:
   - Steering: Center (90°)
   - Throttle: Idle (0%)
   - Brakes: Applied
   - Transmission: Neutral

## Configuration

All settings are in [include/Constants.h](include/Constants.h):

```cpp
// WiFi Configuration
#define WIFI_AP_SSID          "QuadBike-Control"
#define WIFI_AP_PASSWORD      ""  // Open network
#define WIFI_AP_IP            IPAddress(192, 168, 10, 1)

// Telemetry Rate
#define TELEMETRY_INTERVAL    200  // ms (5 Hz)

// OTA Configuration
#define OTA_HOSTNAME          "quadbike-control"
#define OTA_PASSWORD          ""   // No password
```

## Troubleshooting

### WiFi AP not appearing
- Check serial monitor for "Web portal initialized" message
- Verify ESP32 has booted successfully
- Check if WiFi is disabled in your region's frequency band

### Cannot access web interface (http://192.168.10.1)
- Ensure you're connected to the `QuadBike-Control` WiFi network
- Check that filesystem was uploaded: `pio run -t uploadfs`
- Check serial monitor for "LittleFS mounted" and "Web page: /index.html.gz (… B, gzip)" (an older
  plain image shows "Web page: /index.html"); "Web page not found" means the image has no page —
  run `pio run -t uploadfs`
- Try accessing by IP: `http://192.168.10.1/index.html` (still works, served from `index.html.gz`)

### Telemetry not updating
- Check WebSocket connection indicator (should show "Connected")
- Open browser developer console (F12) and check for WebSocket errors
- Verify control loop is running (serial monitor should show activity)

### Web control not working
- Check input source indicator - must show "Web" (not "S-bus" or "Fail-safe")
- If S-bus is active, disconnect S-bus to enable web control
- Check that manual control buttons/sliders are enabled (not greyed out)

### OTA update fails
- Ensure firmware file is valid `.bin` file from PlatformIO build
- Check that device has enough free space for new firmware
- Try OTA update via Arduino IDE OTA (hostname: `quadbike-control`)
- If update fails, device will automatically rollback to previous firmware
- A filesystem (LittleFS) update erases the event journal — download it first
- aztec: "OTA refused: brake applied or vehicle moving" — release the brake and stand still

### Build errors
If you see library-related errors:

```bash
# Clean and rebuild
pio run -t clean
pio run
```

Common missing libraries are installed automatically by PlatformIO:
- ESPAsyncWebServer
- AsyncTCP
- ArduinoJson
- SPIFFS (built-in)

## Serial Commands

Serial commands still work alongside web portal:

**Actuator Control:**
- `s<angle>` - Set steering (0-180°)
- `t<angle>` - Set throttle (0-180°)
- `g<speed>` - Transmission actuator (-255 to +255)
- `b<speed>` - Brake actuator (-255 to +255)

**Gear Selection:**
- `R` - Reverse gear
- `N` - Neutral gear
- `L` - Low gear
- `H` - High gear
- `G` - Display current gear

**Safety:**
- `x` - Emergency stop
- `c` - Safe position (center/idle/stop)

## Architecture

```
ESP32-S3
├── WiFi AP (192.168.10.1)
├── AsyncWebServer (port 80)
│   ├── HTTP: Serves /index.html
│   └── WebSocket (/ws): Real-time telemetry & commands
├── ArduinoOTA (port 3232)
└── Control Loop (100 Hz)
    ├── Input source priority
    ├── Telemetry broadcasting (5 Hz)
    └── Web command processing
```

## Files

**Implementation:**
- [include/WebPortal.h](include/WebPortal.h) - WebPortal class declaration
- [src/WebPortal.cpp](src/WebPortal.cpp) - Web server, WebSocket, OTA
- [data/index.html](data/index.html) - Web interface (HTML/CSS/JS)
- [src/main.cpp](src/main.cpp) - Integration and control loop

**Configuration:**
- [include/Constants.h](include/Constants.h) - WiFi and web server constants
- [platformio.ini](platformio.ini) - Library dependencies and build config

## Safety Notes

⚠️ **Important Safety Considerations:**

1. **Web control is secondary** - S-bus always has priority when active
2. **Open WiFi network** - Anyone within range can connect (suitable for single operator)
3. **Manual control testing** - Test in safe environment before field use
4. **OTA updates** - Vehicle enters safe state during updates (brakes applied, neutral)
5. **Fail-safe behavior** - System defaults to safe state when no control source active
6. **Control loop timing** - Web portal designed not to interfere with 100 Hz control loop

## Next Steps

1. **Test WiFi AP** - Verify you can connect and access web interface
2. **Test telemetry** - Check that all vehicle data displays correctly
3. **Test manual control** - With S-bus disconnected, test gear/steering/throttle
4. **Test S-bus priority** - Connect S-bus and verify web control is disabled
5. **Test OTA update** - Perform test firmware update in safe environment
6. **Load testing** - Connect multiple clients and verify performance

## Support

For issues or questions:
- Check serial monitor output for detailed logs
- Review OpenSpec documentation: `openspec/changes/add-web-portal/`
- Submit issues to project repository

---

**Access URL:** http://192.168.10.1 (after connecting to QuadBike-Control WiFi)
