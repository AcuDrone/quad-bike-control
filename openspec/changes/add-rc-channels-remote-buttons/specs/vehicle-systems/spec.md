## ADDED Requirements

### Requirement: Remote Input Baseline
The vehicle layer SHALL process the remote buttons and switches only while MAVLink is in control
(input source MAVLINK and `isSignalValid()`), only while `RC_CHANNELS` is fresh, and once per fresh
`RC_CHANNELS` sample. Only the decoder of the active remote (see `mavlink-interface` "Active Remote
Detection") SHALL run; with no active remote nothing SHALL act.

A **baseline** SHALL be taken — the values of the next sample are stored and cause **no action** —
when:
- the active remote changes (including from none to a remote);
- the first sample arrives after `RC_CHANNELS` was not fresh (this includes the first sample after
  boot);
- MAVLink was not in control in any loop since the previous sample: after an ESP32 fail-safe and
  after a period of web-portal control.

A baseline SHALL also clear the pending level-remote gear and all confirmation counters. The current
`rc_.resync()` call in every loop whose input source is not MAVLink
(`VehicleController::update()`), which today makes the first valid frame re-apply gear, ignition and
headlight and call `requestCrank()` with the ignition channel in ON, SHALL be replaced by this
baseline request. After a fail-safe, the switch levels SHALL NOT be re-applied and the starter SHALL
NOT be cranked because of a switch position.

#### Scenario: Fail-safe exit with the TX12 ignition switch in ON
- **WHEN** the level remote is active with CH10 in the ON band, the `SERVO_OUTPUT_RAW` stream is lost
  (fail-safe: all relays off) and returns with CH10 still in the ON band
- **THEN** the first fresh sample SHALL be a baseline
- **AND** `requestCrank()` SHALL NOT be called and the ignition SHALL stay OFF
- **AND** moving CH10 to OFF and back to ON SHALL then call `requestCrank()`

#### Scenario: Hand-over from the TX12 to the DS-650
- **WHEN** the level remote was active with CH9 in R and the gear is R, and the autopilot switches to
  the DS-650 (`chancount` 16 → 6) whose CH3–CH6 read 1000 µs
- **THEN** the first pulse-remote sample SHALL be a baseline and no gear, ignition, light or arm
  action SHALL follow
- **AND** the gear SHALL stay R

#### Scenario: Hand-over from the DS-650 to the TX12
- **WHEN** the pulse remote was active and the autopilot switches to the TX12 (`chancount` 6 → 16)
  with CH9 in L, CH10 in OFF and CH12 OFF while the vehicle is in R with the engine running and the
  headlight on
- **THEN** the first level-remote sample SHALL be a baseline
- **AND** the gear SHALL stay R, the ignition ON and the headlight on

#### Scenario: Boot with the switches in ON
- **WHEN** the board boots and the first fresh samples carry the level remote with CH10 in ON and
  CH12 ON
- **THEN** the first sample SHALL be a baseline: no crank, the headlight stays off

#### Scenario: Stale RC_CHANNELS
- **WHEN** `RC_CHANNELS` is not fresh while `SERVO_OUTPUT_RAW` is valid
- **THEN** no button or switch SHALL act, steering and throttle SHALL keep working
- **AND** the first sample after the stream returns SHALL be a baseline

#### Scenario: Return from web control
- **WHEN** the web portal was in control and switched the headlight off, and MAVLink control returns
  with the level remote's CH12 ON
- **THEN** the first sample SHALL be a baseline and the headlight SHALL stay off

### Requirement: Pulse Remote Buttons
With the pulse remote active, the vehicle layer SHALL decode `RC_CHANNELS` CH3 (gear), CH4 (ignition),
CH5 (arm) and CH6 (headlight) as momentary buttons. A button value above `RC_BUTTON_THRESHOLD_US`
(1520) SHALL be "pressed", a value in the validity window at or below it "released", and an absent
value SHALL change nothing. A level SHALL become the button's confirmed level only after
`RC_BUTTON_CONFIRM_SAMPLES` (2) consecutive samples. A **press event** SHALL be exactly a change of
the confirmed level from released to pressed; a baseline sets the confirmed level from the baseline
sample (unknown when absent), and unknown → pressed SHALL NOT be an event. The falling edge, the
hold time and the press duration SHALL cause nothing; there SHALL be no hold actions.

Actions per event:
- **CH3 gear toggle**, from the transmission's destination gear: L → R, R → L, N → L, H → R,
  UNKNOWN → L. The request SHALL pass the same interlock as a GCS gear command under MAVLink control
  (engine running and transmission initialised, then the transmission speed interlock). A refused
  press SHALL be dropped and logged, and SHALL NOT be retried or remembered. An accepted press SHALL
  cancel a pending level-remote gear.
- **CH4 ignition toggle**: when the ignition is ON (IGNITION, CRANKING, or ACC with a crank armed) the
  press SHALL switch it OFF (persisting the counters on the transition, aborting a dwell or crank);
  otherwise (OFF or ACC) it SHALL request ON with the existing auto-crank: `requestCrank()` when the
  engine is not running, IGNITION without a crank when it runs. With the relay board unavailable the
  press SHALL be dropped.
- **CH5 arm toggle**: see "Remote Arm/Disarm Button".
- **CH6 headlight toggle**: the headlight SHALL be switched to the opposite of its current state;
  with the relay board unavailable the press SHALL be dropped.

N, H and ACC SHALL NOT be reachable from the pulse remote.

#### Scenario: Gear toggle L to R
- **WHEN** the engine runs, the vehicle is at a standstill in L and CH3 reads 2000 µs for two samples
  after reading 1000 µs
- **THEN** the gear SHALL be set to R exactly once
- **AND** holding CH3 at 2000 µs and releasing it to 1000 µs SHALL cause nothing further

#### Scenario: Gear toggle from N and from H
- **WHEN** a confirmed CH3 press arrives with the destination gear N
- **THEN** L SHALL be selected
- **WHEN** a confirmed CH3 press arrives with the destination gear H (set by the GCS)
- **THEN** R SHALL be selected

#### Scenario: Press refused by the speed interlock is dropped
- **WHEN** a confirmed CH3 press asks for R while the speed interlock refuses ("Gear change blocked:
  vehicle moving")
- **THEN** the gear SHALL NOT change and the press SHALL be dropped
- **AND** when the vehicle later stops, the gear SHALL still not change without a new press

#### Scenario: Single-sample glitch is not a press
- **WHEN** CH3 reads 1000, 2000, 1000 µs on three consecutive samples
- **THEN** no press event SHALL occur

#### Scenario: Press frozen by a link loss
- **WHEN** CH4 was pressed (2000 µs) when the remote's signal was lost and the autopilot keeps
  reporting 2000 µs
- **THEN** exactly one ignition toggle SHALL have happened, at the confirmed rising edge
- **AND** the held value SHALL cause nothing more, and its later return to 1000 µs SHALL cause nothing

#### Scenario: Ignition toggle with auto-crank
- **WHEN** the ignition is OFF, the engine is stopped and a confirmed CH4 press arrives
- **THEN** `requestCrank()` SHALL be called (pre-crank dwell, then the starter)
- **WHEN** a second confirmed CH4 press arrives during the dwell
- **THEN** the ignition SHALL be switched OFF and no crank SHALL follow

#### Scenario: Absent button value
- **WHEN** CH6 reads 0 µs in a sample between a released and a pressed sample
- **THEN** the absent sample SHALL neither confirm nor reset the confirmed level, and SHALL cause no
  action

### Requirement: Level Remote Switches
With the level remote active, the vehicle layer SHALL decode `RC_CHANNELS` CH9 (gear), CH10
(ignition) and CH12 (headlight) as switch levels, with the bands the firmware already uses, unchanged
and identical on every vehicle: gear L 880–1306, N 1307–1733, R 1734–2160 µs; ignition OFF 880–1200,
ACC 1201–1520, ON 1521–2160 µs; headlight ON above 1520 µs. A value outside the validity window
SHALL be absent and SHALL change nothing. CH11 SHALL NOT be read (arm on the level remote belongs to
the autopilot, `RC11_OPTION=153`). The level remote SHALL NOT select H.

A decoded position SHALL act only when it differs from the stored position and has been read on
`RC_SWITCH_CONFIRM_SAMPLES` (2) consecutive samples; the stored position then becomes the new one. A
stable level SHALL never re-apply. The first valid position after a baseline, or after the channel
was absent at the baseline, SHALL be stored without action.

Actions on a change:
- **gear**: the new position SHALL become the pending level gear, applied once the engine runs and
  the transmission accepts it (today's retry); a later change SHALL replace it; an accepted GCS gear
  command, an accepted pulse-remote gear and a baseline SHALL cancel it;
- **ignition**: OFF → ignition OFF with the counters persisted on the transition; ACC → ACC; ON →
  `requestCrank()`, suppressed while the engine runs;
- **headlight**: on or off as decoded.

#### Scenario: Change-only ignition
- **WHEN** CH10 stays in the ON band for minutes after a change to ON was applied, and the GCS then
  switches the ignition OFF
- **THEN** the ignition SHALL stay OFF while CH10 does not change

#### Scenario: Switch passes the middle position
- **WHEN** CH9 moves from L to R and one sample in between reads the N band
- **THEN** N SHALL NOT be applied and R SHALL become the pending gear

#### Scenario: Gear change while the engine is stopped
- **WHEN** CH9 changes from N to L with the engine stopped
- **THEN** L SHALL stay pending and SHALL be applied once the engine runs and the transmission
  accepts it

#### Scenario: Absent value is not a change
- **WHEN** CH10 reads 0 µs for several samples and then returns to the band it had before
- **THEN** no ignition action SHALL follow

#### Scenario: Constant CH3–CH6 ignored on the level remote
- **WHEN** the level remote is active and CH3–CH6 read a constant 1000 µs
- **THEN** they SHALL drive nothing

### Requirement: Remote Arm/Disarm Button
A confirmed CH5 press on the pulse remote SHALL toggle the autopilot's armed state: when the
autopilot's armed state (from its heartbeat) is known and armed, the ESP32 SHALL request DISARM;
when it is known and disarmed, ARM. The request SHALL be sent through the outbound autopilot command
tracker (`mavlink-interface` "Outbound Autopilot Command with Acknowledgement Tracking"). When the
armed state is unknown, or a command is already outstanding, the press SHALL be dropped and logged.
The ESP32 SHALL NOT apply its own interlock to arm/disarm (the autopilot's arming checks decide), and
SHALL NOT arm or disarm on its own: when all remotes are lost it SHALL do nothing about the armed
state, which stays with the autopilot's fail-safe. The level remote's arm (CH11) SHALL NOT be read.
Each finished request SHALL be journaled (see `event-journal` "Remote Control Journal Events").

#### Scenario: Arm from the DS-650
- **WHEN** the autopilot reports disarmed and a confirmed CH5 press arrives
- **THEN** one `MAV_CMD_COMPONENT_ARM_DISARM` with `param1` 1 SHALL be sent to the autopilot

#### Scenario: Disarm from the DS-650
- **WHEN** the autopilot reports armed and a confirmed CH5 press arrives
- **THEN** one `MAV_CMD_COMPONENT_ARM_DISARM` with `param1` 0 SHALL be sent

#### Scenario: Armed state unknown
- **WHEN** the autopilot heartbeat is not current and a confirmed CH5 press arrives
- **THEN** nothing SHALL be sent

#### Scenario: All remotes lost
- **WHEN** the autopilot is armed and `RC_CHANNELS` reports `chancount` 0 or goes stale
- **THEN** the ESP32 SHALL send no arm or disarm command

## MODIFIED Requirements

### Requirement: Last-Change-Wins Arbitration of RC Channels and GCS Commands
The remote buttons and switches (pulse remote CH3 gear, CH4 ignition, CH6 headlight; level remote
CH9 gear, CH10 ignition, CH12 headlight; all from `RC_CHANNELS`) and the GCS commands SHALL be equal
sources, and the most recent change SHALL win. Gear, ignition and headlight SHALL NOT be re-applied
every loop; steering, throttle and brake SHALL still follow `SERVO_OUTPUT_RAW` every loop. The diff
lock and the headlight washer are not remote functions (see "Lock Not Driven by an RC Channel").

- A pulse-remote press SHALL act on the vehicle's current state (a toggle), so it SHALL follow
  whatever a GCS command set before it.
- A level-remote switch SHALL act only on a confirmed change of its decoded position (see "Level
  Remote Switches"). An absent channel, a missing or stale `RC_CHANNELS`, a remote hand-over and a
  fail-safe SHALL NOT be a change and SHALL keep the current vehicle state, which a GCS command may
  have set.
- Every time remote input resumes — at boot, after a stale `RC_CHANNELS`, on a change of the active
  remote, on every exit from the fail-safe source and on every return from the web portal to MAVLink
  control — a baseline SHALL be taken (see "Remote Input Baseline"): the switch levels SHALL NOT be
  re-applied, ignition ON SHALL NOT call `requestCrank()`, and the lock SHALL NOT be touched. A GCS or
  web command given before SHALL therefore stay in force until the next remote change. This replaces
  the earlier re-sync (owner decisions D-A and D-H of add-gcs-vehicle-commands).
- A level-remote gear change requested while the engine is not running, or refused by the speed
  interlock, SHALL stay pending and SHALL be applied once the engine runs and the transmission
  accepts it (owner decision D-E). A GCS gear command or a pulse-remote gear press that is accepted
  later SHALL cancel the pending gear; a rejected one SHALL NOT. A later level change SHALL replace
  it. A pulse-remote gear press refused by an interlock SHALL be dropped, not kept pending.
- The remotes SHALL still not select H.

#### Scenario: Command holds against a constant RC channel
- **WHEN** the level remote's CH12 stays OFF and a GCS headlight ON command is accepted
- **THEN** the headlight SHALL stay on in every following loop while CH12 does not change

#### Scenario: RC edge wins over an earlier command
- **WHEN** a GCS headlight ON was accepted and CH12 then moves from OFF to ON and back to OFF
- **THEN** the headlight SHALL follow the switch: on (no visible change), then off

#### Scenario: Return from web control re-sync
- **WHEN** the web portal was the input source and switched the headlight on and the ignition off,
  and MAVLink control returns (web control released, or the command stream returns while a browser
  is connected) with the level remote's CH12 OFF and CH10 in the ON band
- **THEN** the first fresh sample SHALL be a baseline: the headlight SHALL stay on, the ignition SHALL
  stay off and `requestCrank()` SHALL NOT be called
- **AND** the lock SHALL keep the state the web portal left it in

#### Scenario: Button press after a GCS command
- **WHEN** a GCS headlight ON was accepted and a confirmed pulse-remote CH6 press arrives
- **THEN** the headlight SHALL go off

#### Scenario: CH7 is not an arbitrated channel
- **WHEN** a GCS diff-lock ON was accepted and servo channel 7 then moves from 1100 µs to 1900 µs and
  back to 1100 µs
- **THEN** the lock SHALL stay on

#### Scenario: Channel loss is not a change
- **WHEN** a GCS ignition ON command was accepted and the level remote's CH10 reads 0 µs in the
  following samples
- **THEN** the ignition SHALL stay ON
- **AND** when CH10 returns to the same in-band OFF position it had before, the ignition SHALL stay ON

#### Scenario: Fail-safe exit re-sync
- **WHEN** the command stream is lost with no browser connected (fail-safe, all relays off except the
  lock) and returns with the level remote's CH10 in the ON band
- **THEN** the first fresh sample SHALL be a baseline: no `requestCrank()`, gear and headlight
  unchanged
- **AND** the lock SHALL keep the state it had before the loss

#### Scenario: RC-only vehicle unchanged
- **WHEN** the ground station never sends a vehicle command
- **THEN** gear, ignition (including the auto-crank on a change to ON or an ignition press) and
  headlight SHALL follow the active remote's changes and presses
- **AND** the lock SHALL change only on a web or GCS command

#### Scenario: Pending RC gear superseded by the GCS
- **WHEN** CH9 moves to L with the engine stopped, the engine starts, and before the transmission
  accepts L a GCS gear N command is accepted
- **THEN** the pending gear L SHALL be cancelled and the target SHALL be N

### Requirement: Lock Not Driven by an RC Channel
The lock function (`setWheelLock()`, "wheel lock" / "diff lock" in the API) SHALL NOT be driven by
any RC / MAVLink channel: neither by a `SERVO_OUTPUT_RAW` servo output (servo channel 7 included)
nor by any `RC_CHANNELS` channel. Their values — in band or out of band, changing or constant, on any
sample including a baseline — SHALL have no effect on the lock. The lock SHALL be changed only by
the web `set_wheel_lock` command and by the GCS `MAV_CMD_USER_2` lock function (`param1` 4), each
with its existing checks. A lock state set by either SHALL be held until the next web or GCS lock
command; the fail-safe all-off SHALL keep it, as before. At boot the lock SHALL be released
(`RelayController::begin()` writes the port all-off with the lock state false; the lock state is not
persisted), and it SHALL stay released until a web or GCS lock command.

#### Scenario: Channel 7 switch moved
- **WHEN** MAVLink is in control with the lock released and servo channel 7 moves from 1100 µs to
  1900 µs and back
- **THEN** the lock SHALL stay released in every loop, `wheel_lock_on` SHALL stay `false` and
  `EFI_DIGITAL_FLAG_WHEEL_LOCK` SHALL stay clear
- **AND** no lock relay write SHALL be made

#### Scenario: Engaged lock survives channel 7 at the opposite position
- **WHEN** the lock was engaged from the web or by an accepted GCS lock ON, and servo channel 7
  reads 1100 µs, then 1900 µs, then 1100 µs
- **THEN** the lock SHALL stay engaged

#### Scenario: Gaining MAVLink control does not touch the lock
- **WHEN** the lock was engaged from the web while the web portal was in control, and MAVLink
  control returns (web control released, fail-safe exit, or the command stream returns while a
  browser is connected)
- **THEN** the first fresh `RC_CHANNELS` sample SHALL be a baseline
- **AND** the lock SHALL stay engaged

#### Scenario: Boot with channel 7 high
- **WHEN** the board boots and the first valid frames carry servo channel 7 at 1900 µs
- **THEN** the lock SHALL be released and SHALL stay released until a web or GCS lock command

#### Scenario: Web and GCS still drive the lock
- **WHEN** a web `set_wheel_lock` command, or a GCS lock command accepted under MAVLink control,
  arrives on a build where the lock is fitted
- **THEN** the lock SHALL be set as commanded and reported in `wheel_lock_on` and
  `EFI_STATUS.pt_compensation` bit0, as before this change
