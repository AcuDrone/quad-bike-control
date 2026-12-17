# event-journal Specification

## Purpose
TBD - created by archiving change add-event-journal-and-link-recovery. Update Purpose after archive.
## Requirements
### Requirement: Event Journal Storage and Rotation
The system SHALL keep a persistent event journal as two plain-text files on the LittleFS partition:
`/events.log` (active) and `/events.1` (previous), each limited to `JOURNAL_FILE_MAX_BYTES`
(128 KB). The journal SHALL survive an application OTA. It is erased by `pio run -t uploadfs` and by
a web filesystem OTA, and this SHALL be documented in `WEB_PORTAL_SETUP.md`.

#### Scenario: Rotation by rename
- **WHEN** a flush would make `/events.log` exceed `JOURNAL_FILE_MAX_BYTES`
- **THEN** `/events.1` SHALL be deleted, `/events.log` SHALL be renamed to `/events.1`, and the
  pending lines SHALL be written to a new `/events.log`
- **AND** no more than two journal files SHALL exist at any time

#### Scenario: Application OTA keeps the journal
- **WHEN** a new application image is installed by OTA and the device reboots
- **THEN** both journal files SHALL still be present and the new boot SHALL append to `/events.log`

#### Scenario: Filesystem OTA suspends the journal
- **WHEN** a filesystem (LittleFS) OTA starts and the filesystem is unmounted
- **THEN** the journal SHALL stop all file I/O and keep new lines in RAM and in the RTC ring only

### Requirement: Event Line Format
Each event SHALL be one ASCII line of at most `JOURNAL_LINE_MAX` (120) bytes in the form
`<boot> <uptime_s.mmm> <SRC> <LVL> <event> k=v k=v ...`, where `<boot>` is the boot counter, the
uptime is seconds with millisecond resolution, `<SRC>` is one of `SYS SRC STEER VESC CAN I2C RELAY
SNAP RTC BRAKE` and `<LVL>` is `I`, `W` or `E`. Values SHALL contain no spaces. Each boot SHALL begin
with a comment header line `# boot=<N> fw=<version> reset=<reason>`.

#### Scenario: Line is formatted
- **WHEN** the VESC parser resynchronizes 612.447 s after boot 47
- **THEN** a line of the form `47 612.447 VESC W resync state=PAYLOAD idle=287 bytes_since_good=1412 drop=1`
  SHALL be journaled

#### Scenario: Brake source
- **WHEN** the service brake becomes `READY` 3.2 s after boot 47
- **THEN** a line of the form `47 3.200 BRAKE I state from=STARTING to=READY st=5 is=0 drv=1
  rod=0.02 ign=1 crank=0` SHALL be journaled

#### Scenario: Over-long line is truncated
- **WHEN** a formatted line would exceed `JOURNAL_LINE_MAX` bytes
- **THEN** it SHALL be cut to fit and end with `~` before the newline

### Requirement: Boot Record and Boot Counter
The system SHALL keep a boot counter in NVS (namespace `journal`, key `boot`), incremented once per
boot, and SHALL journal a boot record with the reset reason, firmware version, free heap and the
previous session's minimum free heap.

#### Scenario: Boot after power-on
- **WHEN** the device boots from power-on
- **THEN** the boot counter SHALL be incremented and stored
- **AND** a `# boot=N fw=... reset=POWERON` header and a `SYS I boot reset=POWERON fw=... heap=...
  prev_heap_min=?` line SHALL be journaled

#### Scenario: Boot after a crash
- **WHEN** the device boots after a panic or watchdog reset
- **THEN** the boot line SHALL name that reset reason and SHALL carry the previous session's minimum
  free heap kept in RTC memory

### Requirement: Unflushed Event Replay After Reset
Every accepted line SHALL also be stored in an `RTC_NOINIT` ring of the last `JOURNAL_RTC_RING` (16)
lines not yet written to flash. A successful flush SHALL mark the ring empty. At the next boot, unless
the reset reason is power-on or the ring fails its magic/CRC check, the unflushed lines SHALL be
written to the journal verbatim behind a replay marker, and the ring SHALL be cleared.

#### Scenario: Replay after a panic
- **WHEN** the firmware panics with 3 journal lines not yet flushed
- **THEN** at the next boot a line `RTC I replay n=3 lost=0 from_boot=<previous boot>` SHALL be
  written followed by the 3 lines with their original boot number and uptime

#### Scenario: Power loss
- **WHEN** power is removed and restored
- **THEN** the RTC ring content SHALL be discarded and no replay SHALL be written

#### Scenario: More unflushed lines than the ring holds
- **WHEN** more than 16 lines were pending at the reset
- **THEN** the newest 16 SHALL be replayed and `lost` SHALL report the number missing

### Requirement: Buffered Journal Flush
Lines SHALL be appended to a RAM buffer (`JOURNAL_RAM_BUF_BYTES`, 4 KB) by a non-blocking call that
never accesses flash. While flash writes are switched on (see Journal Flash-Write Switch) the buffer
SHALL be written to flash from the main loop at most once per `JOURNAL_FLUSH_MS` (1 s) and only when it holds data (earlier when ≥ 75 % full), and immediately
before a controlled reboot. While the steering motor is actively driven (closed-loop move, jog,
nudge, rate drive, park pulse), or a service-brake request is active (`BRAKING` or `RELEASING`), a due
flush SHALL be deferred, for at most `JOURNAL_FLUSH_DEFER_MAX_MS` (10 s), because a flash sector erase
stalls both cores, and with them the CAN task, for tens of milliseconds. A flash write failure SHALL
never affect vehicle control.

#### Scenario: Idle flush cadence
- **WHEN** no line was logged since the last flush
- **THEN** no flash write SHALL occur

#### Scenario: Controlled reboot
- **WHEN** an OTA update completes and the device is about to restart
- **THEN** `SYS I reboot why=ota` SHALL be logged and the buffer SHALL be flushed before the restart

#### Scenario: Flash write fails
- **WHEN** a flush fails
- **THEN** the lines SHALL be kept and retried on the next flush
- **AND** if the buffer overflows, the oldest lines SHALL be dropped and the next written line SHALL be
  `SYS W journal_drop n=<count>`
- **AND** after 3 consecutive failed flushes, or a failed filesystem mount, file output SHALL be
  disabled for the session while the RAM buffer and RTC ring keep working and `journal_bytes`
  reports −1

#### Scenario: Flush deferred while the steering drives
- **WHEN** a flush is due while the steering motor is being driven
- **THEN** no flash write SHALL occur until the drive ends
- **AND** if the drive lasts longer than 10 s from the moment the flush became due, the flush SHALL
  run anyway
- **AND** a flush before a controlled reboot SHALL never be deferred

#### Scenario: Flush deferred while the service brake is requested
- **WHEN** a flush is due while a service-brake request is active
- **THEN** no flash write SHALL occur until the request ends, for at most 10 s from the moment the
  flush became due

#### Scenario: Loop never waits for the journal
- **WHEN** an HTTP handler holds the journal lock at the moment a flush is due
- **THEN** the main loop SHALL skip that flush and retry one second later instead of waiting

### Requirement: Event Deduplication
The journal SHALL write the same (source, event) pair at most once per `JOURNAL_DEDUPE_MS` (2 s),
independent of the key=value fields. Suppressed repeats SHALL be counted and reported.

#### Scenario: Burst of identical events
- **WHEN** `I2C W input_fail` is logged 10 times within 1 s
- **THEN** only the first SHALL be written
- **AND** the next written `I2C input_fail` line SHALL carry `sup=9`

#### Scenario: Suppressed count without a later repeat
- **WHEN** a suppressed count is still pending 60 s later
- **THEN** the next snapshot SHALL be preceded by `SYS I suppressed src=<SRC> ev=<event> n=<count>`

#### Scenario: Exempt lines
- **WHEN** a boot header, boot line, reboot line, RTC replay marker or SNAP line is logged
- **THEN** it SHALL never be suppressed

### Requirement: Journaled Event Catalogue
The system SHALL journal at least: boot and controlled reboot; RTC replay; input-source change;
fail-safe entry and exit; steering mode change with reason; stall-stop; USB diagnostics lock acquire
and release; LWS health change with fault token and frame rate; VESC link lost / link up with a parser
snapshot (parser state, bytes since the last good packet, good and dropped counters, input voltage, FET
temperature, fault code); `link_down_snap` every `VESC_LINK_DOWN_SNAP_MS` (10 s) while the link is
down; VESC fault-code change; VESC parser resync; CAN bus-off; CAN silence detections and re-inits with
reason, result and the time to the first frame after a re-init; relay write fault and recovery with the
I2C error code and address; opto-input read failure and recovery; I2C bus unlock attempts; relay board
errors; main-loop overruns above `JOURNAL_LOOP_OVERRUN_MS` (50 ms) with the slowest phase; free heap
below `JOURNAL_HEAP_WARN_BYTES` and its recovery.

#### Scenario: VESC link loss
- **WHEN** the steering VESC driver reports no valid reply for `STEER_VESC_COMM_TIMEOUT_MS`
- **THEN** `VESC E link_lost` SHALL be journaled with the parser snapshot
- **AND** while the link stays down a `VESC W link_down_snap` line SHALL follow every 10 s
- **AND** `VESC I link_up` with `down_ms` SHALL be journaled when replies resume

#### Scenario: Fail-safe entry
- **WHEN** the input source becomes FAILSAFE
- **THEN** `SRC I change` and `SRC W failsafe_enter` SHALL be journaled

#### Scenario: Steering mode change
- **WHEN** the steering mode changes from POSITION to RATE because the LWS timed out
- **THEN** `STEER I mode from=POSITION to=RATE reason=sensor_timeout` (or equivalent tokens) SHALL be
  journaled

#### Scenario: Loop overrun caused by the journal flush
- **WHEN** an iteration exceeds 50 ms and the slowest phase was the journal flush
- **THEN** no `loop_overrun` line SHALL be written; the time SHALL be reported as `jflush_max` in the
  next snapshot

### Requirement: Periodic Snapshot
Every `JOURNAL_SNAP_MS` (60 s) the journal SHALL write `SNAP I` lines with free heap, minimum free
heap, the longest loop iteration and longest journal flush since the previous snapshot, VESC input
voltage and FET temperature, LWS frame rate, VESC good and dropped packet counters, and the session
totals of VESC resyncs, CAN re-inits and I2C unlocks.

#### Scenario: Snapshot line
- **WHEN** 60 s have elapsed since the previous snapshot
- **THEN** two lines like `47 60.001 SNAP I heap=126840 min=118204 loop_max=4 jflush_max=38 vin=24.0
  fet=40.1` and `47 60.001 SNAP I lws_fps=100 vesc_good=198 drop=0 resync=0 can_reinit=0
  i2c_unlock=0` SHALL be written (split so that each stays within `JOURNAL_LINE_MAX`)
- **AND** the loop and flush maxima SHALL restart from zero for the next window

### Requirement: Event Journal HTTP API
The web server SHALL expose the journal over HTTP without blocking the main loop.

#### Scenario: Tail
- **WHEN** a client requests `GET /api/events?tail=N`
- **THEN** the last N lines (default 100, at most 500) of the journal, including lines not yet
  flushed, SHALL be returned as `text/plain`, oldest first
- **AND** the response SHALL carry the headers `X-Journal-Fs` (`0`/`1`, the flash-write setting) and
  `X-Journal-Ram-Lines` (lines currently held in RAM)

#### Scenario: Flash-write configuration
- **WHEN** a client requests `GET /api/events/config`
- **THEN** the reply SHALL be `{"fs":<bool>}` with the current flash-write setting
- **AND WHEN** a client sends `POST /api/events/config` with `{"fs":<bool>}`
- **THEN** the setting SHALL be applied by the main loop and the reply SHALL be
  `{"success":true,"fs":<bool>}`; a body that is not JSON or lacks a boolean `fs` SHALL be answered
  400 with `{"success":false,...}`

#### Scenario: Download
- **WHEN** a client requests `GET /api/events/download`
- **THEN** `/events.1` followed by `/events.log` SHALL be streamed as one `text/plain` attachment
- **AND** rotation SHALL be postponed until the stream ends

#### Scenario: Clear
- **WHEN** a client sends `POST /api/events/clear`
- **THEN** the main loop SHALL delete both files and the RAM buffer and journal `SYS I journal_cleared`
- **AND** the boot counter SHALL NOT be reset

### Requirement: Journal Flash-Write Switch
The journal's flash writes SHALL be controlled by a persisted switch (NVS namespace `journal`, key
`fs`, uint8 0/1), read once at boot, **default 0 = off**. While the switch is off the journal SHALL
perform no LittleFS write of any kind (no flush, no rotation) and no file access at boot; the RAM
buffer SHALL act as a RAM tail holding the newest `JOURNAL_RAM_BUF_BYTES` (4 KB) of lines, dropping
the oldest whole lines without a `journal_drop` line. Everything else SHALL keep working: the RTC
ring and its replay at boot (into the RAM tail), dedupe, the boot header and boot line, SNAP every
60 s, the counters, and `journal_bytes` (reporting the RAM-tail bytes); `jflush_max` stays 0 and a
controlled-reboot flush is a no-op. Journal files written during an earlier period with the switch
on SHALL still be served read-only by tail and download, before the RAM tail, each part preceded by a
`# --- ... ---` label line naming it. Every change of the switch SHALL be journaled so that gaps in
the flash history are explainable.

#### Scenario: Default off — no file I/O, RAM tail served
- **WHEN** the device boots with no `journal`/`fs` key in NVS
- **THEN** the journal SHALL not open, read, write, rename or remove any journal file during normal
  operation
- **AND** `GET /api/events?tail=N` SHALL return the newest lines of the RAM tail behind a
  `# --- RAM only ... ---` label line, preceded by the existing file lines (behind a
  `# --- flash ... ---` label) when the RAM tail has fewer than N lines and journal files exist
- **AND** when the RAM tail is full, logging a new line SHALL drop the oldest whole lines

#### Scenario: Switch turned on
- **WHEN** the operator switches flash writes on
- **THEN** the setting SHALL be saved to NVS, `SYS I journal_fs on=1 ram_dropped=<n>` SHALL be
  journaled (`n` = RAM-tail lines dropped while off), and the RAM tail SHALL be flushed to
  `/events.log` at once, subject only to the steering-drive deferral (at most 10 s)
- **AND** from then on the journal SHALL flush as described in Buffered Journal Flush

#### Scenario: Switch turned off
- **WHEN** the operator switches flash writes off
- **THEN** the setting SHALL be saved to NVS, `SYS I journal_fs on=0` SHALL be journaled, and the
  buffer SHALL be flushed one final time (subject to the steering-drive deferral)
- **AND** after that flush the journal SHALL not write any journal file again until switched on

#### Scenario: Persisted across reboot
- **WHEN** the switch was set on and the device reboots
- **THEN** the journal SHALL start with flash writes on and flush as before the reboot
- **AND** when it was set off, the journal SHALL start in RAM-only mode

#### Scenario: Clear with flash writes off
- **WHEN** `POST /api/events/clear` is sent while flash writes are off
- **THEN** both journal files SHALL still be deleted (an explicit operator action) and the RAM tail
  emptied

### Requirement: Service Brake Journal Events
The journal SHALL record the service brake's availability and its troubles under the source `BRAKE`.
Normal braking (the `BRAKING` / `RELEASING` transitions) SHALL NOT be journaled; the one exception is the
`episode` line written once per request (see "Service Brake Episode Line").

#### Scenario: Availability transitions
- **WHEN** the brake state changes between `ASLEEP`, `STARTING`, `READY`, `LOST` and `FAULT`
- **THEN** `BRAKE I state from=<s> to=<s> st=<n> is=<n> drv=<n> rod=<mm> ign=<0|1> crank=<0|1>`
  SHALL be journaled
- **AND** these lines SHALL NOT be suppressed by the 2 s dedupe (transitions come in quick pairs,
  e.g. `STARTING` then `READY` within 0.3 s); instead at most 8 are written in a burst and then one
  per second, and the number held back is appended to the next one as `sup=<n>`

#### Scenario: Fault entry
- **WHEN** the state becomes `FAULT`
- **THEN** `BRAKE E fault st= is= drv= rod= tgt= req= flow= vbat= crank=0` SHALL be journaled, at
  level `W` with `crank=1` inside the crank window, `vbat` being the X10 battery voltage or `-`
- **AND** it SHALL be followed by `BRAKE I fault_raw r39d=<hex> r38e=<hex> r38f=<hex>` with the last
  raw bytes of the three unit frames

#### Scenario: Unit lost
- **WHEN** the state becomes `LOST`
- **THEN** `BRAKE E lost age=<ms> tgt= req= vbat= crank=` (level `W` with `crank=1`) and a
  `fault_raw` line SHALL be journaled
- **AND** on the next `READY`, `BRAKE I recovered after_s=<s>` SHALL be journaled

#### Scenario: Long-lasting trouble
- **WHEN** `FAULT` lasts 20 s, `STARTING` lasts 20 s, or `LOST` lasts 20 s
- **THEN** `BRAKE E fault_latched`, `BRAKE E start_timeout` or `BRAKE E no_unit` SHALL be journaled
  once per episode

#### Scenario: Request troubles
- **WHEN** the unit drops an active request, a slot gap above 50 ms occurs, a stale-command episode
  ends, a release times out, or the rod does not move under an accepted request
- **THEN** `BRAKE W unit_drop`, `BRAKE W tx_gap ms=`, `BRAKE W cmd_stale ms=`,
  `BRAKE W release_slow` or `BRAKE W no_move` SHALL be journaled with the target and the rod (and
  the request bit / flow where they apply)
- **AND** a park-brake hand-over cancelled for "no move" SHALL be journaled as
  `BRAKE W pbrake_handover_cancel why=no_move`

#### Scenario: Statistics
- **WHEN** `JOURNAL_SNAP_MS` (60 s) elapses while the ignition is on
- **THEN** `BRAKE I stats tx=<n> miss=<n> gap_max=<ms> bad=<n> drops=<n> cmd_max=<ms>` SHALL be
  journaled with the window's values

### Requirement: Service Brake Episode Line
On aztec, the journal SHALL record one line per service-brake request episode under the source
`BRAKE`:
`BRAKE I episode ms=<n> rod_max=<mm|-> spd_min=<n> runout=<min>..<max> stop=<0|1>`
(`runout=-` when no non-zero sample was taken). This line is the only journal line for normal
braking; the `BRAKING` / `RELEASING` state transitions themselves SHALL stay unjournaled.

- An episode SHALL start in the slot whose brake state enters `BRAKING` from `READY` and SHALL end in
  the first slot whose state is neither `BRAKING` nor `RELEASING`; `RELEASING` back to `BRAKING`
  SHALL continue the same episode. The line SHALL be written once, when the episode ends, whatever
  state ends it.
- A sample SHALL be the byte 3 (pRunout, bar) of each checksum-valid, trusted `0x38F` frame newly
  decoded since the previous slot, taken only in a slot in which the request is sent and a fresh
  `0x39D` reports internal state 3. No other `0x38F` frame SHALL be sampled.
- `runout` SHALL be the lowest and highest non-zero sample; `stop` SHALL be 1 if any sample was 0
  (stroke stop), else 0; `spd_min` SHALL be the lowest `0x38B` byte 2 sent in the episode; `rod_max`
  SHALL be the highest fresh rod position in mm (`-` if none); `ms` SHALL be the episode duration.
- The line SHALL NOT be exempt from the 2 s (source, event) dedupe: at most one `episode` line per
  2 s, the held-back ones counted and appended as `sup=<n>` to the next written one.
- The tracker SHALL be pure logic in `include/IboosterLaw.h`, native-tested.

#### Scenario: Commanded brake at standstill
- **WHEN** the brake is commanded at standstill, the unit accepts the request and reports 103 bar
  throughout, and the brake is then released to `READY`
- **THEN** exactly one line `BRAKE I episode ms=<n> rod_max=<mm> spd_min=5 runout=103..103 stop=0`
  SHALL be journaled when the state returns to `READY`

#### Scenario: Before acceptance and after release
- **WHEN** the unit reports 50 or 51 before it has accepted the request (internal state not 3), or
  reports the decay from 103 to 50 after the request is cleared
- **THEN** those values SHALL NOT appear in `runout`

#### Scenario: Stroke stop
- **WHEN** the unit reports 0 in some samples and 103 in others within one episode
- **THEN** the line SHALL show `runout=103..103 stop=1`
- **AND** when it reports only 0, the line SHALL show `runout=- stop=1`

#### Scenario: Ceiling changes during a hold
- **WHEN** the unit reports 103 and later 51 within one episode
- **THEN** the line SHALL show `runout=51..103`

#### Scenario: Re-press during release
- **WHEN** the state goes `BRAKING` → `RELEASING` → `BRAKING` → `RELEASING` → `READY`
- **THEN** one line SHALL be journaled, covering the whole sequence

#### Scenario: Episode ended by trouble
- **WHEN** an episode ends because the state becomes `LOST`, `FAULT`, `STARTING` or `ASLEEP`
- **THEN** the `episode` line SHALL still be journaled, after the `state` line of that slot

#### Scenario: Pumping the brake
- **WHEN** episodes end less than 2 s apart
- **THEN** at most one `episode` line SHALL be written per 2 s, and the next written one SHALL carry
  `sup=<n>` with the number held back

### Requirement: Headlight Washer Journal Events
The event journal SHALL record headlight-washer pulses under the `RELAY` source, without adding
lines for normal operation beyond one per accepted request:
- `RELAY I washer_on src=<web|gcs> ms=<pulse length> restart=<0|1>` — journaled by
  `VehicleController` for every accepted wash request;
- `RELAY I washer_abort why=<ign_off|crank|all_off|fault|gcs_stop|not_fitted> left_ms=<remaining>` — journaled
  by `RelayController` when a running pulse is ended before its time.

The normal end of a pulse and refused requests SHALL NOT be journaled (including the "not fitted" refusal; a refusal is answered to the
web or GCS requester and logged on the serial console under the `RELAY` / `VEHICLE` debug features).
The existing deduplication (one `(source, event)` pair per `JOURNAL_DEDUPE_MS`) SHALL bound repeated
presses.

#### Scenario: Pulse from the web
- **WHEN** a web wash request is accepted with a 3000 ms pulse
- **THEN** one line `RELAY I washer_on src=web ms=3000 restart=0` SHALL be journaled
- **AND** no line SHALL be journaled when the pulse ends after 3000 ms

#### Scenario: Pulse aborted by ignition OFF
- **WHEN** the ignition is switched `OFF` 1000 ms into a 3000 ms pulse
- **THEN** `RELAY I washer_abort why=ign_off left_ms=2000` (± one loop) SHALL be journaled

#### Scenario: Repeated presses
- **WHEN** the operator presses the wash button five times within 1 s
- **THEN** only the first `washer_on` line SHALL be written and the next written `washer_on` line SHALL
  carry the suppressed count

