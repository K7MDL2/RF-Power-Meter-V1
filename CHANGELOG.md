# Changelog & Development Notes

This file contains detailed development notes, optional file-config build flags,
bench test results, and historical release logs moved from [README.md](./README.md).
For user-facing upgrade instructions, see
[MIGRATION_GUIDE_3_1.md](./MIGRATION_GUIDE_3_1.md).

---

## v3.2.4 (12/15/2026) — Meter ID Config, Legacy 11-Band Remap/Sanitize, Fast Restore & Rotator FAST Moves

### Wattmeter Firmware (`RF_Wattmeter_Teensy41_PCB_V1`, `RFPM_Recovery`)
- Added remote **Set Meter ID** command (`cmd1 == 50`, range `100`–`119`),
  persisting `METERID_OFFSET` via `meter_update_setting()` (saving to LittleFS
  File 0 + rebooting in `meter-file` mode, or updating EEPROM + RAM immediately
  in `meter-default` mode).
- Added deterministic legacy EEPROM sanitization (`RFPM_RestoreValidation::sanitize_legacy_meter_v1()`)
  during `RFPM_ConfigMigration::import_legacy()`: detects older 11-band layouts
  (`HF` + `50MHz`/`6M` with slots `11`–`20` erased `0xFF`), maps `50MHz`–`10GHz`
  into 21-band slots `11`–`20` (`6M`–`3cm`), populates `160M`–`10M` (`1`–`10`)
  from `HF`, remaps the selected band index, and repairs `NaN`/non-finite
  calibration floats (`0.0f`), zero slopes (`-0.025f`), and invalid numeric
  fields (`1.00`) while still verifying the raw legacy backup CRC.
- Improved UDP maintenance reliability and throughput: drains up to 8 queued
  UDP packets per `loop()` iteration, flushes `Ethernet.loop()` immediately on
  maintenance replies, and caches the pending maintenance reply while
  `meter_maintenance_reboot.pending()` is active so idempotent retries from the
  same caller re-send the reply without re-writing flash.

### Rotator Controller (`Teensy_UDP_Rotator_Controller`)
- Rotator normal moves now use FAST throughout for starting torque; the
  previous slow start and adaptive slowdown are disabled. Stop, travel-limit,
  and stall checks remain active. Allow for coast and possible overshoot.

### Desktop App (`Desktop_App`)
- Added **Set Meter ID** (`Change_MeterID`) to **Edit Meter Config** (`Cfg_Mtr`),
  transmitting `cmd 50` using the active Meter ID before switching local
  listening state and resetting `meter_protocol_monitor`.
- Preserved full station profile settings in the startup dialog (instead of
  overwriting profiles down to 3 fields), applied selected startup profiles
  immediately, and fixed live profile switching (**Apply Now**) in Station
  Profiles.
- Added matching byte-for-byte legacy backup sanitization
  (`eeprom_restore.sanitize_legacy_meter_image()`) for both legacy migration
  (`meter_migration.py`) and restoring legacy `meter-v1` backups into v3.1+
  file-backed meters (`meter_file_backup.py`), surfacing repair counts in the
  confirmation dialogs.
- Confirmed snapshot/history `CLOSE` replies, added transient `BUSY` retry on
  `START`, tightened chunk upload retries (`0.5 s × 5`), added idempotent
  `COMMIT` retry, and added live phase + elapsed-time status updates to the
  restore progress dialog.
- Fixed **Power Display** (`hide_power_info`) in both `pyRFPowerMeter.py` and
  `meter_panel.py` so dBm readouts hide consistently with Watts/SWR across
  modes `0`, `1`, and `2`.

---

## v3.2.3 (12/7/2026) — Compact 624px Panels, 21-Band Subpanel & Auto-Reopen Multi-Meter

### Desktop App (`pyRFPowerMeter.py`, `meter_panel.py`, `meter_session.py`, `station_profiles.py`)
- Compacted both the main meter bar and floating multi-meter panels from
  `708px` → `624px` with identical Row-1 controls (`[WAIT/RX/TX]`, `[Web/Cfg]`,
  `[Bands...]`), removing redundant inline `Cal?`, `Reset-`, and 7-band
  buttons from the main bar.
- Added a shared live-updating **Select Band** subpanel covering all 21
  predefined HF/VHF/UHF/Microwave bands (`230`–`250`) with live active-band
  highlight tracking while open.
- Added automatic persistence of open floating meter panels
  (`pyRFPowerMeter_open_panels.json`) on exit so any 2nd/3rd meter panel open
  at shutdown reopens automatically in its saved position on next launch.
- Fixed main-bar `Radio:` label to display the profile/rig name (capped at 8
  characters in Station & Meter Profiles to fit the bar width) instead of the
  raw meter ID when WSJT-X is idle.
- Delayed initial `RFPM_SUBSCRIBE` by `0.8 s` when a pre-3.0 legacy reply
  socket is active so pre-3.0 meters (`port - 1`) flip to `RX` in `< 0.5 s`
  without triggering a pre-3.0 `enet_read()` stall/reboot.

---

## v3.2.2 (12/7/2026) — Multi-Meter Panel Parity & Pre-3.0 Legacy Telemetry Fix

### Desktop App Multi-Meter Panels (`meter_panel.py`, `meter_session.py`, `pyRFPowerMeter.py`)
- Redesigned `MeterPanelFrame` to match the main `pyRFPowerMeter.py` bar
  (`708×44` two-row layout, yellow-on-black `HV`/`12V`/`Amps`/`T`/`Band`/`FWD`/`REF`
  and cyan-on-black `dBm` readouts, color-coded `SWR`, matching `HF`–`1296`
  band buttons, `WAIT`/`RX`/`TX` indicator, `Web/Cfg` button, matching `File` /
  `Configuration` menu bar, drag-to-move from any label/background area, and
  clickable Listbox profile picker).
- Added legacy pre-3.0 UDP telemetry support in `MeterSession` (`port - 1`
  fixed reply port listener, e.g. `7943 -> 7942` and `7941 -> 7940` fan-out
  from `UDP_Meter.UDP_Rx_legacy()`), updated `profiles/cabinet_188.json` to
  port `7943`, and suppressed repeated `RFPM_KEEPALIVE` packets once a pre-3.0
  peer is detected so pre-3.0 `sdata[]` never overflows.

---

## v3.2.1 (12/7/2026) — Salted SHA-256 Web Auth, Rotator End-Stop & Stall Fixes, Desktop App UX

### Web UI Security (`RFPM_FeatureConfig`, Wattmeter & Rotator)
- Upgraded `RFPM_FeatureConfig` to `VERSION = 2` with 16-byte salted,
  1000-round FIPS 180-4 SHA-256 password hashes (`web_salt[16]`,
  `web_hash[32]`), constant-time hash comparison, and automatic migration from
  v1 configs.
- Removed hardcoded default `admin`/`0000` credentials and the unencrypted
  in-browser `/api/passwd` password-change modal. Both embedded Web UIs now
  fail closed (`403 Forbidden`) until credentials are explicitly set over the
  LAN UDP feature protocol (`RFPM_FEATURES_V1,SET_AUTH` / `CLEAR_AUTH`) via the
  Desktop App, with a non-blocking 1-second `429 Too Many Requests` cooldown on
  failed logins.

### Rotator Controller (`Teensy_UDP_Rotator_Controller`)
- Fixed end-stop wrap handling so the rotator can reliably move back out of
  CW/CCW limit zones (`de100f7`).
- Fixed `stall_detect` near end stops by tracking unclamped float azimuth,
  surfaced `STALL` status on the Web UI (`2a5e1ab`), and reset
  `stall_detect_timer` on `SLOW -> FAST` transitions for end-stop breakaway
  (`819e1c8`).
- Added bounded 1.5 s manual CW/CCW bump command (`cmd 235`) for end-stop
  diagnostics (`632c023`).

### Desktop App (`Desktop_App`)
- Added **Set Web Login...** and **Lock Web UI** controls to both the
  Wattmeter Features dialog (`device_features.py`) and the Rotator Config
  Editor (`rotator_config_editor.py`), and added direct
  **Configuration → Meter Network, Web & Features...** menu access.
- Enabled click-and-drag window repositioning from any label or background area
  of the main meter bar (`pyRFPowerMeter.py`), both with and without the
  titlebar.

---

## v3.2.0 (12/4/2026) — QNEthernet, Standard Rotator & OTRSP Protocols, Embedded Web UIs

### Networking & Vendored Libraries
- Migrated both Teensy 4.1 controllers (`RF_Wattmeter_Teensy41_PCB_V1` and
  `Teensy_UDP_Rotator_Controller`) from `NativeEthernet`/FNET to vendored
  **`QNEthernet` v0.37.0** (lwIP-based, truly non-blocking TCP/UDP) in
  `libraries/QNEthernet/`.
- Preserved Teensy hardware MAC via `Ethernet.setMACAddress()` so existing DHCP
  reservations and backup `hardware_id` values remain unchanged.
- Added full third-party license and attribution table to `README.md`.

### Rotator Controller (`Teensy_UDP_Rotator_Controller`)
- **Hamlib `rotctld` TCP Server** (`RotorRotctld.h`, configurable port, default
  `4533`): Non-blocking 2-client server supporting `p`/`\get_pos`,
  `P`/`\set_pos`, `S`/`\stop`, `K`/`R`/`\park`, `_`/`\get_info`,
  `\dump_state`, and `q`. Verified live with `AirWSJT-X` / Hamlib conventions.
- **Dual Serial Protocols on `SerialUSB1`** (`RotorSerialProto.h`, auto-detected
  per command line, `9600` default): **Yaesu GS232A/B** (`C`, `C2`, `Mxxx`,
  `Wxxx yyy`, `S`, `A`, `L`, `R`, `X1`–`X4`, `H`/`?`) and **EasyComm II**
  (`AZ`, `AZ EL`, `AZxxx.x`, `EL`, `SA`, `SE`, `ML`, `MR`, `VE`). Verified live
  with **N1MM+ Rotor** (`COM13`, Yaesu protocol).
- **Embedded HTTP Web Monitor & Control UI** (`RotorWebUi.h`,
  `RotorWebServer.h`, TCP port `80`): Self-contained offline dark compass-rose
  UI with live telemetry, click-to-aim, jog, presets, STOP, resizable layout
  (`-`/`+` scale + CSS resize), read-only monitor mode (`MON` / `?kiosk=1`),
  and active-owner indicator (`CTRL WEB` / `UDP` / `ROTCTLD` / `SERIAL`).
- **Two-Mode ADC Software RFI Filter**: Responsive EMA while moving (`0.55`)
  and spike-clamped slow EMA (`0.15`, `±4` count clamp, `1.5`-count deadband)
  while idle to suppress transmitter RFI wobble on `A0`.
- **Relay Timing & Speed Display Fix**: Fixed `rotor_goto_az()` /
  `compute_rotor_move()` so `MovetoPreset` clears once direction is selected
  (eliminating double `move_CW`/`CCW` calls and reverse-direction kicks inside
  `Rotor_StopBand`), and fixed inverted `FAST`/`SLOW` reporting in `/api/status`.

### Wattmeter / Band Decoder (`RF_Wattmeter_Teensy41_PCB_V1`)
- **N1MM+ Compatible Network OTRSP** (`MeterOtrspNet.h`, configurable port,
  default `12060`): Non-blocking TCP (2 clients) + UDP OTRSP listener
  supporting `AUX1<n>`, `AUX2<n>`, `?NAME`, `?AUX1`, `?AUX2`, `?RX1`, `?TX1`,
  integrated with Band Decoder Ports A/B/C, PTT TX interlock, and
  `DIS_OTRSP_BAND_CHANGE`.
- **BCD Priority / Last-One-Wins** (`FEAT_BCD_PRIORITY`): Hardware BCD edges
  take priority when enabled, while external sources (serial/network OTRSP,
  UDP/WSJT-X) follow last-one-wins when BCD is steady.
- **Embedded HTTP Web Monitor UI** (`MeterWebUi.h`, `MeterWebServer.h`, TCP
  port `80`): Offline dark monitor showing live Forward/Reflected W & dBm, SWR
  bar, Band, PTT (`TX`/`RX`), HV/14V/Current/Temp, Band Decoder hex states,
  interlock banner, resizable layout (`-`/`+`), and compact strip (`CMP` /
  `?compact=1`).

### Web Security, Runtime Feature Config & Desktop App
- **HTTP Basic Auth + First-Login Password Change**: Both port 80 web servers
  default to `admin` / `0000`, enforce a password change on first login
  (4–24 printable ASCII chars, no spaces, colons allowed per RFC 7617, rejects
  `0000` and overlong inputs without truncation), and provide a header `PWD`
  button for subsequent password changes.
- **Runtime Feature & Port Config (`RFPM_FeatureConfig.h`, `RFPM_FEATURES_V1`)**:
  Persisted in Teensy EEPROM at offset `2048` (CRC32-protected, separate from
  v3.1 LittleFS/EEPROM configuration images so all v3.1 backups remain 100%
  compatible). Supports live enable/disable and port updates (no reboot),
  `Reset Web Pwd` recovery, and USB Triple Serial port role reporting.
- **Desktop App (`Desktop_App/device_features.py`, `rotator_config_editor.py`,
  `pyRFPowerMeter.py`)**: Added **Network, OTRSP & Serial Features...** dialog
  in `Edit Meter Config` and **Network & Serial Features** panel in
  `Edit Rotor Config`, including TCI 2.0+ port/enable placeholders (`50001`).

### Verification & Bench Testing (v3.2)
- Host C++ unit tests: `test_rotctld.cpp`, `test_rotor_web.cpp`,
  `test_rotor_serial_proto.cpp`, `test_meter_web.cpp`, `test_feature_otrsp.cpp`
  (all passing with `-Wall -Wextra -Werror`).
- Python Desktop tests: `test_device_features.py` + `test_calibration.py`
  (62/62 passing) + `test_enet_routing.py`.
- Live Teensy 4.1 bench tests on `192.168.2.189` (Rotator `765218` /
  `04e9e50bad22`, LittleFS `CRC32 0e05e85b` preserved) and `192.168.2.190`
  (Wattmeter `877356` / `04e9e50d632c`, LittleFS `CRC32 8ff11b92` preserved):
  verified DHCP, UDP, `rotctld` TCP 4533, GS232/EasyComm (`COM13` / N1MM+
  Rotor), Network OTRSP TCP/UDP 12060, HTTP Basic Auth & password change on
  both port 80 servers, and live `RFPM_FEATURES_V1` GET/SET/RESET_PWD.

---

## v3.1.0 — Backups, Versioned LittleFS Configuration & Unified Desktop App

### Architecture & Storage Direction

- Archived the older standalone EEPROM restore and USB-write prototypes.
- Adopted versioned LittleFS configuration (`RFPM_ConfigStore`): stage and
  verify a candidate file, retain the previous five configurations (files `1`–`5`,
  with file `0` active), and reboot to load the active file.
- An interrupted directory exchange or corrupt active file leaves outputs
  inhibited until the operator explicitly runs manual recovery (`KEEP_NEW`,
  `KEEP_OLD`, or `REPAIR_V1`–`REPAIR_V5`). No automatic fallback is performed.
- `RFPM_ConfigMigration::import_legacy` checks legacy meter or rotator EEPROM
  bytes, requires explicit confirmation and a verified-backup match, leaves
  EEPROM untouched, and never silently imports over an existing or damaged file.
- Flash layout uses `RFPM_ConfigStorage` (64 × 4 KiB sectors at flash offset
  `0x740000`). This overlaps the older experimental recovery-image filesystem
  geometry; the two cannot be used together.
- `RFPM_RecoveryStorageArea` enforces compile-time bounds rejecting regions
  below `0x740000` or extending into the Teensy 4.1 EEPROM-emulation region
  (`0x7C0000`). This does not verify the physical device or prevent an uploader
  from erasing reserved flash.
- Teensy 4.1 core flash primitives (`eepromemu_flash_write` / erase)
  unconditionally re-enable interrupts on return; all flash writes must be
  serialized in main-loop context with interrupts enabled and outputs inhibited.

### Build Requirements & Flash Guards

- Development wattmeter and rotator firmware require the in-repository
  `RFPM_Recovery` Arduino library (`--library RFPM_Recovery` with Arduino CLI,
  or install the folder in Arduino IDE).
- Guarded file-config builds require the supplemental linker script
  `RFPM_Recovery\rfpm_teensy41_flash_guard.ld` appended to the Teensy 4.1 linker
  script (handled automatically by `build_firmware.ps1 -Mode file`):

```powershell
--build-property 'build.flags.ld=-Wl,--gc-sections,--relax,--no-warn-rwx-segments "-T{build.core.path}\imxrt1062_t41.ld" "-TC:\path\to\RFPM_Recovery\rfpm_teensy41_flash_guard.ld"'
```

- Offline HEX address verification:

```powershell
python Desktop_App_190\firmware_hex_guard.py <firmware.hex>
```

  Neither the linker guard nor the HEX check prevents an upload or proves
  uploader erase behavior. Do not upload firmware while a recovery is pending.

### Wattmeter File-Backed Configuration & Snapshots

- **Read-only EEPROM snapshot (`RFPM_METER_V1`)**: Captures bytes `0`–`903`
  (`meter-v1` layout) incrementally over UDP without changing the telemetry
  recipient; writes invalidate an in-progress capture. Command-line client:
  `python Desktop_App_190\meter_backup.py 192.168.2.190 meter-backup.json`.
- **Opt-in file-backed mode (`RFPM_METER_FILE_CONFIG`)**: Disabled by default;
  mutually exclusive with `RFPM_METER_RECOVERY_INTERLOCK` and `RESET_EEPROM`.
  - Loads active configuration from LittleFS file `0` into an in-memory 904-byte
    runtime view (`RFPM_MeterRuntimeConfig`) with the four automatic
    operating-state bytes (`OP_MODE_OFFSET`, `COUPLERSETNUM_OFFSET`,
    `SER_DATA_OUT_OFFSET`, `ENET_DATA_OUT_OFFSET`) overlaid from EEPROM so band
    changes and streaming toggles do not rotate configuration history.
  - Configuration writes (`write_Arduino_EEPROM`, `meter_update_setting`) batch
    into a validated candidate image (`RFPM_MeterImageWriter` +
    `RFPM_MeterFileConfig::save_encoded`). Unchanged saves are no-ops without
    history rotation or reboot; changed saves inhibit outputs atomically, stage,
    commit, verify readback, and reboot.
  - Numeric settings are formatted with bounds checks before writing; non-finite
    values reject the save. The legacy 4-byte ASCII format still truncates values
    that do not fit, emitting a debug warning when truncation changes the stored
    numeric value.
  - Factory reset (`reset_EEPROM`) resets both file `0` and the four separate
    EEPROM operating-state bytes.
  - When file configuration is unavailable, outputs are atomically inhibited
    (`meter_inhibit_outputs`) and recovery Ethernet is enabled using
    non-blocking DHCP with a link-checked fallback to the compiled default IP
    (`192.168.2.190`), even if `ENET_ENABLE` was `0`.
  - Active file snapshots use layout `meter-file-v1` (distinct from EEPROM
    `meter-v1`); legacy EEPROM snapshots (`RFPM_METER_LEGACY_V1`) are available
    only when storage is `BLANK` or `UNPROVISIONED`.
- **Optional UDP maintenance flags (`RFPM_METER_UDP_MIGRATION`,
  `RFPM_METER_UDP_RESTORE`)**: Add unauthenticated legacy EEPROM migration
  (`RFPM_METER_MIGRATE_V1`), chunked 32-byte RAM-staged file restore
  (`RFPM_METER_RESTORE_V1`), chunked history read (`RFPM_METER_HISTORY_V1`,
  versions `1`–`5`), and manual recovery (`RFPM_CONFIG_RECOVERY_V1`: `KEEP_NEW`,
  `KEEP_OLD`, `REPAIR_V1`–`REPAIR_V5`), all with `RFPM_MAINT_ACK_V1` reboot
  acknowledgement and a 5-second fallback timer. All requests fit within the
  128-byte `rx_buffer`.
- **Meter bench test results (isolated hardware `04e9e50d632c`, no external
  devices connected)**:
  - Verified pre-upload EEPROM backup (`CRC32 8ff11b92`), guarded firmware
    upload (`HEX 0x60000000–0x6006efff`), `BLANK` boot state and `INTERLOCK` on
    active snapshot, post-upload legacy snapshot match (`0.11s`), migration to
    file `0` + reboot + active verification (`12.14s`), active `meter-file-v1`
    backup (`1.61s`), legacy snapshot rejection while `READY`, unchanged chunked
    restore (`7.70s`, no reboot/history rotation), changed chunked restore
    (`METERID 101 -> 102`, `18.12s`, history v1 verified `CRC32 8ff11b92`), and
    history rollback from v1 back to original calibration data (`23.22s`, final
    state `READY`, `CRC32 8ff11b92`).
  - Not yet hardware-tested on the meter: power-loss interruption recovery,
    factory reset, and physical RF keying / relay load safety.

### Rotator File-Backed Configuration & Snapshots

- **Read-only EEPROM snapshot (`RFPM_SNAPSHOT_V1`)**: Captures bytes `0`–`17`
  (`rotator-v1` layout; presets are not in EEPROM) without acquiring or changing
  the rotator control lease. Command-line client:
  `python Desktop_App_190\rotator_backup.py 192.168.2.189 rotator-backup.json`
  (add `--legacy` for unprovisioned file-config builds).
- **Opt-in file-backed mode (`RFPM_ROTATOR_FILE_CONFIG`)**: Disabled by default;
  mutually exclusive with `RFPM_ROTATOR_RECOVERY_INTERLOCK`. Loads settings from
  file `0`, stops motion before flash writes, and inhibits motion on missing,
  damaged, or interrupted configuration.
- **Optional UDP maintenance flags (`RFPM_ROTATOR_UDP_MIGRATION`,
  `RFPM_ROTATOR_UDP_RESTORE`)**: Add unauthenticated legacy import, file restore,
  history rollback (versions `1`–`5`), and manual recovery (`KEEP_NEW`,
  `KEEP_OLD`, `REPAIR_V1`–`REPAIR_V5`) with `RFPM_MAINT_ACK_V1` reboot
  acknowledgement and a 5-second fallback timer.
- **Rotator soft-start & adaptive slowdown (`RotorSpeedControl.h`)**:
  - Every move starts in SLOW for 3 seconds (`ramp_up_ms = 3000`) before
    ramping to FAST on destination moves `> 10°` and simple left/right moves
    with no destination (`cmd1 == 230` / `231`); destination moves `<= 10°`
    stay in SLOW for the full move.
  - Continuously measures and records FAST and SLOW rotation speeds (deg/s) in
    RAM (1 s sampling window, clamped to `0.5`–`30.0` deg/s with EMA smoothing)
    and uses the recorded slow speed to enter sticky SLOW deceleration 3
    seconds before reaching the destination or manual limit (floored at
    `SlowdownDegrees`, capped at `45°`).
- **Rotator bench test results (isolated hardware `04e9e50bad22`, motor power
  disconnected)**:
  - Verified migration, changed and unchanged restores, acknowledgment
    confirmations, simulated lost-reply and lost-confirmation unknown-outcome
    diagnostics with read-only verification, history rotation, and persistence
    across firmware upload.
  - Not yet hardware-tested on the rotator: physical motor/relay safety,
    interrupted-write recovery, and general uploader preservation.

### Optional Interlocks, Boot Status & Input Hardening

- **Compile-time EEPROM interlocks** (`RFPM_METER_RECOVERY_INTERLOCK`,
  `RFPM_ROTATOR_RECOVERY_INTERLOCK`): Disabled in normal builds; require a ready
  journal with no retained restore binding and structural validation before
  enabling outputs. Not a complete restore safeguard.
- **Boot-status query (`RFPM_RECOVERY_V1`)**: Read-only UDP query via
  `python Desktop_App_190\recovery_status.py <meter|rotator> <ip>`. Reports
  `READY`, `PENDING`, `RECOVERY_REQUIRED`, `UNPROVISIONED`, `BLANK`,
  `UNAVAILABLE`, `ERROR`, or `INVALID_IMAGE`.
- **Meter input & calibration output hardening**:
  - Normal USB input assembles one bounded line at a time separately from
    Ethernet and discards invalid/oversized lines through newline.
  - Meter UDP commands require one complete newline-terminated line per
    datagram; malformed or multi-command datagrams are rejected without
    redirecting telemetry.
  - Calibration-table output (`print_cal_table`) rejects invalid/oversized rows
    with `150,ERROR,<row-index>` instead of emitting truncated records.
  - Pre-3.0 protocol identification uses command `51`; partial pre-3.0 capture
    and offline review (`legacy_meter_migration.py`) assist upgrades from
    pre-3.0 firmware.
- **Unintegrated host-only prototypes**: Retained full-EEPROM (4,284-byte)
  before-image helper (`eeprom_backup.py`), USB line-framing and epoch-bound
  read-only status prototypes (`RFPM_USBRecovery*.h`), and read-only restore
  preflight (`eeprom_restore.py`).
- **Desktop UX & window persistence**:
  - Main window, startup dialog, config/table/rotator editors, debug log, and
    backup/inspection windows remember positions independently in JSON files
    beside the script/executable.
  - Windows consoleless launch via `Desktop_App_190\pyRFPowerMeter.pyw` with
    portable **File → Show Debug Log** viewer.
  - Asynchronous meter reset with 5-second timeout (not transaction-bound).

---

## 12/1/2026 — v3.0.0 — Networking, PTT and Startup Configuration

1. Teensy wattmeter and rotator obtain addresses via DHCP; use DHCP
   reservations per MAC (printed on the serial console at startup). EEPROM
   layout and calibration are unchanged.
2. All networking is non-blocking: DHCP runs in the background and local GPIO
   control (PTT, band decoding, rotor movement, stall detection) never waits on
   networking. Recovers automatically from cable pulls.
3. UDP replies and telemetry go to the latest caller's source IP/port; desktop
   apps use one auto-assigned local port with subscribe/keepalive messages. The
   rotator grants exclusive control to the first caller (10-second lease,
   released on exit); other callers get `RTR1-BUSY`.
4. Wattmeter PTT input is interrupt-driven: outputs switch ~5 ms after input
   settles (3 ms debounce + 2 ms amp/transverter sequencing) independent of loop
   activity. Release to RX always unkeys, even on an invalid band input. Nextion
   shows TX (red) / RX (green) from the hardware PTT path.
5. Desktop startup dialog adds an optional meter IP address entry and saves
   selections (port, meter ID, meter IP) to a JSON config file with Browse
   support.
6. Fixed a rotator `teensyMAC()` buffer overflow that could corrupt memory and
   hang startup.
7. **Breaking change**: This UDP protocol is not compatible with pre-3.0
   firmware or desktop apps; update firmware and desktop apps together. No
   wattmeter telemetry is sent until a client contacts it.

---

## 11/24/2026 — v2.8.2

1. Improvements around RF power measurement speed and accuracy.
2. Improved forward and reflected power calibration and synchronized both
   desktop apps.
3. Improved SSB peak sampling, power display response, and TX display update
   rates (PEP-style measurement and display).
4. Lowered Forward Power display threshold from 10 W to 1 W (`< 1 W` displays 0
   to block noise).
5. Faster desktop and Nextion updates during TX, slower in RX to reduce CPU and
   network/USB traffic when idle.

---

## 7/27/2026 — v2.8.1

1. Cleaned up debug/output messages.
2. Improved UDP and serial busy/spin timeouts to reduce CPU usage.

---

## 6/28/2026 — v2.8 — Band Decoder Connections and Serial Port Selection

1. Decoder responds to the last IP address it receives a remote command from
   instead of a hard-coded desktop IP.
2. Desktop app restricts Windows serial port selection to valid USB serial ports
   and accepts Linux `/dev/ttyXXX` ports.

---

## 5/13/2026 — Headless Band Decoder Branch

- Added `#ifdef` guards (`ADS1115_ADC`, `ENET`, `NEXTION`, `SSD1306_OLED`) for
  headless Teensy 4.0/4.1 band-decoder-only builds with off-the-shelf opto
  modules while retaining USB remote configuration.

---

## 5/8/2024 — 160M through 10GHz Band Support & Table Editor

- Expanded firmware to 20 predefined ham bands (160M–10GHz) plus `HF` (commands
  230–250).
- Added **Edit Meter Table** window in `Desktop_App_190` with scrolling 20-band
  list and moved global Temp/HV/12V/Current calibration fields there.

---

## 4/28/2024 — Multi-Instance Desktop App & Linux Support

- Added `Desktop_App_190` as a second independent desktop instance (Meter ID
  101) with configurable `HIDE_POWER_INFO` modes (`0`, `1`, `2`).
- Verified Python desktop app on Linux Mint.

---

## 2022–2023 — PCB V1 Hardware, Configurable IP & Field Testing

- **7/2/2023**: Tuned telemetry rate to eliminate sluggish PTT and command
  responses.
- **10/30/2022**: Added EEPROM-stored IP subnet/host bytes (`IP_ADR1`,
  `MY_IP_ADR0`, `DEST_IP_ADR0`).
- **9/8/2022**: Fixed EEPROM read bug for temperature scaling factor.
- **4/15/2022**: Installed PCB V1 in metal enclosure; invalid band inputs
  (`0x00`, `0x30`, `0xFF`, `0x3F`) block PTT; fixed Ethernet retry slowdown.
- **4/11/2022**: Field tested at 500 W on 144 MHz and 222 MHz SSB; PCB Rev 0.04
  updates (footprint fixes, 12 V on DB15 pin 15, internal watchdog timer).
- **4/9/2022**: Initial opto-coupled PCB V1 design for high-RFI environments
  with combo Ethernet/USB2 jack and 2× PTT outputs.

---

## 2020–2021 — Initial Releases (v1.00–v2.5)

- **v2.5 (1/1/2021 – 2/10/2021)**: Added Teensy 4.1 UDP Rotator Controller
  (stall detection, limits, slowdown, 10 presets), ADS1115 16-bit ADC support
  (400 kHz I2C, single-shot mode), and initial Ethernet UDP support.
- **v2.4 (12/12/2020 – 12/29/2020)**: First working port from PSoC5LP to Teensy
  4.1; added full 3-port Band Decoder (Ports A/B/C, 5 translation modes,
  Follow-PTT, 2nd sequenced PTT output, OTRSP serial decoding, SSD1306 OLED).
- **v2.3 (11/6/2020)**: Added LoRa remote Nextion link (PSoC5), SWR TX/RX
  transient spike suppression, 28 V / 14 V / current / temperature telemetry
  (message 171) and calibration commands (84–88), and titlebar-hide mode.
- **v2.2 (7/27/2020)**: Added N1MM+ OTRSP AUX1/AUX2 serial decoding on PSoC5.
- **v2.0–v2.1 (7/2020)**: Release V2 rollup and 2.4"/3.5" Nextion touchscreen
  support.
- **v1.00–v1.02 (5/2020)**: Initial M5Stack/Nano/PSoC5LP RF Power Meter with
  11 bands and comma-separated string protocol (v1.02+ protocol incompatible with
  v1.00/1.01).

See also the [GitHub Wiki Revision History](https://github.com/K7MDL2/RF-Power-Meter-V1/wiki/Revision-History).
