# ESP32 TAP & Optimizer Commissioning Diagnostics

## Problem Statement

When commissioning or troubleshooting an ESP32 `tigo_master` + `tigo_monitor` setup over LAN (`esphome logs` via the ESPHome API), operators cannot see why a newly added optimizer fails to appear as an active device or why an active session stalls:

1. **Boot-time initialization is invisible over LAN**: `tigo_master` probes the TAP, reads `GatewayCfg`, and runs `initialize_tap` within the first seconds of boot—before Wi-Fi and the ESPHome API log stream connect. An operator watching LAN logs has no visibility into the TAP's firmware version, 802.15.4 radio state (channel, PAN ID, profile, key status), or whether `initialize_tap` bypassed or provisioned the TAP.
2. **The join-to-telemetry pipeline has silent gaps**: Between `add_optimizer` writing a provisional table entry (`0x8000` bit set) and `Active Device Count` incrementing on the first `0x31` power frame, key milestones are either logged misleadingly (`Frame 09` logged as `IGNORED`), buried in raw hex (`Frame 27` clearing `0x8000`), or not logged at all (`0x06` text query replies such as `!Tests`, `!Info`, `!Smrt`, and whether `optimizer_writes` sent `#00w255` or `^00Smrt_...S...`).
3. **Large `0x0149` poll replies can be truncated mid-frame**: When a TAP bundles a `Frame 09` packet and multiple `0x07` query replies into a single `0x0149` poll response (~560+ bytes, >150 ms on the wire at 38400 baud), a short poll timeout can expire mid-frame, causing `transact()` to abort, `tigo_master` to declare the TAP unresponsive and retry the same cursor in a loop, and `tigo_monitor` to log `Invalid checksum` on the truncated frame.

## Solution

Add comprehensive, zero-reconfiguration diagnostic visibility and fix mid-frame poll truncation across `tigo_master` and `tigo_monitor`:

1. **Replayable Boot & Radio State in `dump_config()`**: Retain the TAP's firmware version, MAC, radio parameters (channel, PAN, profile, key state), `initialize_tap` outcome, and query/table counters in `MasterStatus` / `TapStatus`, and emit them in `dump_config()` whenever an API log client connects—so LAN logs always show the complete TAP and radio state.
2. **Clear Optimizer Join & Query Lifecycle Logging**:
   - Log `Frame 27` state transitions explicitly (when an optimizer transitions from provisional `0x8000` to joined `0x0000`).
   - Clarify `Frame 09` logging to indicate a wireless NetDiag check-in from the optimizer rather than sounding like an error.
   - Log `0x06` optimizer query responses (`!Version`, `!Tests`, `!Info`, `!Smrt`, `!Mppt`, `!ESO`) and `optimizer_writes` actions (`#00w255`, `^00Smrt_...S...`), plus `0x0146` delivery failures clearly.
3. **In-Frame Grace Timeout in `MasterCore::transact()`**: Extend the read deadline while bytes are actively arriving inside an open `7E 07 ... 7E 08` frame so multi-packet `0x0149` poll replies (~560+ bytes) complete cleanly at 38400 baud without triggering false TAP timeouts or checksum errors.

## User Stories

1. As an installer viewing `esphome logs` over LAN after an OTA flash or reboot, I want `dump_config()` to print the TAP's firmware version, MAC, 802.15.4 channel/PAN/profile/key status, and `initialize_tap` outcome, so that I do not need a USB serial cable to verify TAP radio provisioning.
2. As an operator adding a new optimizer, I want a clear log message when `Frame 27` clears the `0x8000` provisional bit for a listed address, so that I know the TAP has completed the wireless join without decoding raw hex frames.
3. As an operator troubleshooting why a joined optimizer reports `Active Device Count: 0`, I want `Frame 09` logs to clearly state that the optimizer checked in over 802.15.4, so that I know the wireless link is working even before `0x31` power frames arrive.
4. As an operator debugging optimizer startup and Rapid Shutdown behavior, I want `tigo_master` to log `0x06` query answers (`!Info`, `!Smrt`, `!Tests`, `!Version`, `!Mppt`, `!ESO`) and any `#00w255` / `^00Smrt_...S...` writes sent, so that I can verify `StartPWM`, `Smrt` mode, and whether `optimizer_writes` is needed or took effect.
5. As an operator running `tigo_master` when a TAP returns a large multi-packet `0x0149` poll reply, I want `MasterCore::transact()` to finish reading an already-started frame before timing out, so that large replies are not truncated into checksum errors and retry loops.
6. As an operator monitoring a running system, I want `dump_config()` and periodic diagnostics to include `Queries` counters (`sent_reads`, `not_taken`, `sent_writes`, `answers`) and poll/timeout/resync counts, so that I can distinguish RS485 bus issues from 802.15.4 wireless issues at a glance.
7. As an operator whose TAP stops answering on RS485, I want `dump_config()` and fault logs to clearly report `no TAP answered at the configured id or the factory address` alongside zero-byte RX diagnostics, so that I can immediately identify a physical power or RS485 wiring fault.

## Implementation Decisions

- **Retained Radio & Initialization Summary (`MasterStatus` / `TapStatus`)**:
  - Extend `TapStatus` with the last read `GatewayCfg` radio summary (channel, PAN ID, profile/slot count, and whether `initialize_tap` bypassed, provisioned, or skipped) and `initialize_tap` outcome string.
  - Emit this summary in `TigoMasterComponent::dump_config()` so every LAN API log connection receives it regardless of how long after boot the client connected.
- **In-Frame Grace in `MasterCore::transact()`**:
  - Track whether the frame splitter is currently inside an unclosed frame or recently received bytes. When the initial `timeout_ms` expires while a frame is mid-stream, grant an additional byte-stream grace window (bounded to prevent hanging on a dead line) so multi-hundred-byte `0x0149` replies finish cleanly at 38400 baud.
- **Query & Join Lifecycle Logging**:
  - Surface `Queries` read answers and `optimizer_writes` triggers via `MasterCore` logging (deduplicated/rate-limited so routine 40-minute `!Info` refreshes remain concise while commissioning answers are immediately visible).
  - Update `Frame 09` log wording in `tigo_monitor` to note that it is a valid 802.15.4 NetDiag check-in (barcode ignored for table identity in favor of 16-char `Frame 27`), and log an explicit `INFO` line when `Frame 27` transitions a node from provisional (`0x8000`) to joined (`0x0000`).

## Testing Decisions

- **Primary Seam**: `MasterCore` against the in-memory `MultiTap` / `TapPort` bus simulator in the host test suite, verifying external behavior:
  1. Large `0x0149` poll replies (>550 bytes) arriving slightly past the initial poll timeout complete without truncation or false `no_reply` faults when bytes are actively streaming.
  2. `TapStatus` / `MasterStatus` accurately captures radio channel, PAN ID, profile, and `initialize_tap` outcome after boot-time `GatewayCfg` read/provisioning.
  3. `Queries` callbacks/logs record `!Info`, `!Smrt`, and `optimizer_writes` (`#00w255`, `^00Smrt_...S...`) events.
- **ESP32 Compile Verification**: Compile `esp32-cca.yaml` (or the repository's ESP32 board configs) with ESP-IDF to confirm zero build regressions and clean memory usage.

## Out of Scope

- Delaying `tigo_master` startup until after Wi-Fi/API connects (retaining boot-time state for `dump_config()` solves LAN visibility without delaying bus control).
- Creating new Home Assistant entities for every raw query string (logs + `dump_config()` provide full diagnostics without entity bloat).
