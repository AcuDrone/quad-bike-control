## 0. Preconditions
- [x] 0.1 Owner approved the card layout (mock-up in proposal.md, 2026-11-29). Work on `master`.
- [ ] 0.2 Archive `add-rc-channels-remote-buttons` before this change (both MODIFIED requirements
  come from it); re-run `openspec validate update-remote-status-card --strict` after that archive.

## 1. Firmware telemetry (`master`)
- [x] 1.1 `include/Constants.h`: `RcChannelConfig::LEVEL_ARM_SHOWN` = 11 (display only),
  `RC_TELEMETRY_CHANNEL_COUNT` 8 with the order comment; `FIRMWARE_VERSION` "1.6.5".
- [x] 1.2 `include/WebPortal.h`: `uint16_t rc_ch[RC_TELEMETRY_CHANNEL_COUNT]`.
- [x] 1.3 `src/TelemetryManager.cpp`: fill `rc_ch` from `getRcChannel()` for CH3 4 5 6 9 10 11 12,
  0 outside `rcInWindow()`.
- [x] 1.4 `src/WebPortal.cpp`: `rc_ch` array; capacity comment (+9 slots ≈ 144 B, ≤ 51 B JSON);
  document 9216 → 10240 (worst case ≈ 9.01 KB, ≈ 1.23 KB headroom).

## 2. Web page (`master`)
- [x] 2.1 Card markup: keep link status + remote summary (n= / age as secondary text), steering and
  throttle bars, pulse lamps / level rows / "no remote" placeholder in one grid cell; remove the
  Ch1–Ch8 tiles.
- [x] 2.2 CSS (`.rcx-*`) on the existing variables; container query for narrow cards.
- [x] 2.3 JS `updateRemoteCard()`: `RCX` thresholds with the comment naming the mirrored constants;
  CH11 aux-switch convention; raw captions; dimmed bars while `mav_active` is false.
- [x] 2.4 i18n en + uk (`rcx_*`), `lbl_ch1`…`lbl_ch8` removed; hint lines for the pulse lamps
  (5 Hz refresh) and for CH11 (display only).

## 3. Docs and version
- [x] 3.1 `include/Changelog.h` 1.6.5 entry, uk + en.
- [x] 3.2 `WEB_PORTAL_SETUP.md` card description; `MAVLINK_SETUP.md` web line + servo 3–8 row.

## 4. Verification
- [x] 4.1 `pio run -e esp32-s3-devkitc-1`, `pio run -t buildfs`, `pio test -e native` green.
- [x] 4.2 `openspec validate update-remote-status-card --strict`.
- [x] 4.3 `node --check` on the page script; preview mock (ds650 / tx12 / stale) in headless Chrome
  at 390 px and 1280 px, en + uk: no horizontal overflow, card height constant across the states.

## 5. Release and bench (`master` 1.6.5)
- [ ] 5.1 Flash firmware + LittleFS (gzip page).
- [ ] 5.2 Bench: DS-650 — each button lights its lamp while held, raw 1000 / 2000 under it;
  TX12 — each switch position highlighted as moved, CH11 arm switch shows off / on; remote off →
  "No remote" within ~0.5 s; steering / throttle bars follow the sticks in the right direction.
- [ ] 5.3 `[WEB] telemetry JSON peak` console line: memory well under 10240 with probe + sniff.

## 6. Follow-up: `aztec`
- [x] 6.1 Carried with the next `master` → `aztec` merge (aztec document already 10240; estimate
  ≈ 9.69 KB, ≈ 0.55 KB headroom). Repeat 5.2 on the buggy. — 2026-11-29: merged into `aztec`;
  estimate re-derived from the aztec comment (9.55 + 0.14 ≈ 9.69 KB, ≈ 0.55 KB under 10240, size
  unchanged); no spec re-base needed (both MODIFIED requirements identical on aztec). The bench
  repeat of 5.2 on the buggy is still open.
