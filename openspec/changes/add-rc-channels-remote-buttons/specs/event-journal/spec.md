## ADDED Requirements

### Requirement: Remote Control Journal Events
The event journal SHALL record, under the `SRC` source:
- `SRC I rc_remote from=<none|pulse|level> to=<none|pulse|level> n=<chancount>` — on every change of
  the active remote, including to and from none when `RC_CHANNELS` goes stale or returns;
- `SRC I ap_arm req=<arm|disarm> result=<accepted|denied|temp_rejected|failed|unsupported|cancelled|timeout> tries=<n>`
  — once per finished arm / disarm request from the pulse remote, level `W` for every result other
  than `accepted`.

Individual button presses, switch changes, dropped presses and baselines SHALL NOT be journaled
(they are logged on the serial console under the `VEHICLE` / `MAVLINK` debug features). The existing
deduplication (one `(source, event)` pair per `JOURNAL_DEDUPE_MS`) SHALL bound a flapping remote.

#### Scenario: Hand-over journaled
- **WHEN** the active remote changes from the level remote to the pulse remote
- **THEN** one line `SRC I rc_remote from=level to=pulse n=6` SHALL be journaled

#### Scenario: Arm refused by the autopilot
- **WHEN** a pulse-remote arm request ends with `DENIED` after one send
- **THEN** one line `SRC W ap_arm req=arm result=denied tries=1` SHALL be journaled
