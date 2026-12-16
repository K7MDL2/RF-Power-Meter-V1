# RF-Power-Meter

DIY RF SWR/Wattmeter, 3-Port Band Decoder, and UDP Rotator Controller built on
Teensy 4.1 (with legacy PSoC5LP, M5Stack, and Arduino Nano code), paired with a
cross-platform Python desktop monitoring and configuration application.

- **Detailed development notes & full release history:** [CHANGELOG.md](./CHANGELOG.md)
- **Upgrading from pre-3.1 to v3.1+:** [MIGRATION_GUIDE_3_1.md](./MIGRATION_GUIDE_3_1.md)
- **Hardware drawings, BOM & setup:** [Project Wiki](https://github.com/K7MDL2/RF-Power-Meter-V1/wiki)

---

## Key Features

### Teensy 4.1 RF Wattmeter & Band Decoder (`RF_Wattmeter_Teensy41_PCB_V1`)
- **Dual-Detector RF Power & SWR**: Supports logarithmic RF detectors (such as
  ADL5519 1 MHz–10 GHz or dual AD8318 modules) via an external 16-bit ADS1115
  I2C ADC (860 SPS single-shot, 400 ms peak hold on forward power, 1 W display
  threshold) plus onboard analog monitoring for HV, 14 V, current, and
  temperature with configurable alarm thresholds.
- **21-Band Calibration Table**: 20 predefined amateur bands (160 M through
  10 GHz) plus a fallback `HF` band, with per-band forward/reflected coupling
  factor, slope, offset, and 2-point auto-calibration.
- **3-Port Band Decoder**: Hardware 6-bit band input and N1MM+ OTRSP serial
  input driving Ports A (8-bit), B (8-bit), and C (3-bit) with five translation
  modes (*Transparent*, *1-of-8*, *Custom*, *OTRSP Lookup*, *OTRSP Direct*) and
  per-port *Follow-PTT* mode.
- **Interrupt-Driven PTT Sequencing**: Local PTT switches ~5 ms after input
  settles (3 ms debounce + 2 ms amp/transverter sequencing) independent of main
  loop activity. Invalid band inputs block TX keying; release to RX always
  unkeys.
- **Standalone Operation**: Local GPIO control (PTT, band decoding, RF
  measurement, optional Nextion/OLED displays) never blocks on USB or Ethernet.
- **Non-Blocking DHCP & Caller-Directed UDP**: Obtains an IP via DHCP (port
  `7941`), recovers automatically from cable pulls, and replies to the latest
  caller.

### Teensy 4.1 UDP Rotator Controller (`Teensy_UDP_Rotator_Controller`)
- Headless Ethernet UDP rotator controller (DHCP, port `7946`) with 10 presets,
  CW/CCW limits, FAST-only movement (including near targets and limits), stall
  detection, two-mode ADC RFI software filter, and exclusive 10-second caller
  ownership lease. Allow for coast and possible overshoot at FAST speed.
- Standard external rotator interfaces: **Hamlib `rotctld`** TCP (configurable
  port, default `4533`) and auto-detected **Yaesu GS232A/B** + **EasyComm II**
  over USB `SerialUSB1` (`9600` default).

### Embedded HTTP Web UIs (Port 80)
- Both the **Rotator** (`http://<rotator-ip>/`) and **Wattmeter**
  (`http://<meter-ip>/`) serve self-contained, offline-ready dark Web UIs over
  `QNEthernet` with resizable scaling (`-` / `+` buttons + CSS drag resize),
  monitor-only / compact modes (`MON` / `?kiosk=1` on rotator, `CMP` /
  `?compact=1` on wattmeter), and **HTTP Basic Auth** (default `admin` /
  `0000`, forcing a 4–24 character password change on first login, with a
  header `PWD` button for later changes and a `Reset Web Pwd` recovery button
  in the Desktop App).
- On the Rotator Web UI, the header **`CTRL`** badge shows which source
  currently has control authority:

| `CTRL` Value | Meaning |
| :--- | :--- |
| **`WEB`** (green) | No external app holds control — the Web UI is free to move the rotator. |
| **`UDP`** (amber) | The Desktop App (`pyRFPowerMeter.py`) holds the 10-second UDP control lease. Web, `rotctld`, and serial motion commands yield to it until released or idle for 10 s (`STOP` always works). |
| **`ROTCTLD`** (amber) | A Hamlib `rotctld` TCP client (such as `AirWSJT-X`) is connected on port `4533`. |
| **`SERIAL`** (amber) | A Yaesu GS232 / EasyComm II motion command (such as `N1MM+ Rotor` on `SerialUSB1`) was received within the last 10 seconds. |

### Python Desktop Application (`Desktop_App`)
- Unified cross-platform Tkinter GUI (Windows `.pyw` consoleless launch, Linux,
  Raspberry Pi OS) with USB serial and Ethernet UDP support, automatic band
  tracking from WSJT-X UDP broadcasts, calibration & band-decoder editors,
  live rotator configuration editor, portable Debug Log viewer, and per-window
  position persistence.
- The wattmeter configuration editors display and accept custom band-decoder
  patterns in hexadecimal (`0x00`–`0xFF`); the `0x` prefix is optional.
- Supports multiple wattmeters from one unified codebase via **File → Station
  Profiles...** (`--profile <name|path>`) and **File → Open Additional Meter
  Panel...** (each panel has independent Backup & Restore bound to its own
  meter IP/port, while a single configured rotator is controlled by the app):

| Profile (`profiles/`) | Rig name    | Meter ID | Reserved meter IP | Meter UDP | WSJT-X | Rotator |
| --------------------- | ----------- | -------- | ----------------- | --------- | ------ | ------- |
| `cabinet_188.json`    | Cabinet     | 100      | 192.168.2.188     | 7941      | 2238   | Off     |
| `k3_2m_190.json`      | K3 w/2M Amp | 101      | 192.168.2.190     | 7941      | 2239   | On      |

The startup dialog preserves all settings in a selected station profile and
applies them to that session. An older startup file without a profile name is
shown as `Mtr` plus its ID; use Station Profiles to set the desired name and
other settings. Missing settings use the application's current defaults and
should be reviewed, especially rotator and WSJT-X settings.

### v3.1 Configuration Backup & Versioned LittleFS Storage
- Read-only checksum-verified UDP configuration backups and byte-level
  inspection/comparison for both wattmeter and rotator.
- Opt-in versioned LittleFS configuration (`RFPM_METER_FILE_CONFIG`,
  `RFPM_ROTATOR_FILE_CONFIG`) keeping active file `0` plus five historical
  versions (`1`–`5`), with UDP legacy migration, restore, history rollback, and
  explicit manual recovery.
- On the wattmeter, automatic operating state (selected band, operating mode,
  and serial/Ethernet streaming toggles) remains in EEPROM separate from file
  history; when file configuration is unavailable, outputs are atomically
  inhibited and recovery Ethernet is enabled (DHCP + `192.168.2.190` fallback).

---

## Change Highlights

[!NOTE] 🟡 **BREAKING CHANGES in 3.0 and higher**

Both 3.1 and higher have major rewrites affecting protocols, EEPROM storage, backup/restore, LittleFS usage, performance.  A guide and tools are provided to migrate config and calibration from pre 3.1 installs but there are minor value changes due to exported value rounding in pre-3.1 systems. Cal procedure and relibility is improved and once you are on 3.1+, you can get full backup and restore of data with full accuracy, and it has a rotating config file history 5 deep you can select from if ever needed.

- **v3.2.4 (12/15/2026)**: Added remote **Set Meter ID** (`cmd 50`) in
  wattmeter firmware and **Edit Meter Config**; added byte-for-byte matching
  C++/Python legacy EEPROM/backup sanitization (remapping older 11-band layouts
  onto the 21-band table with `160M`–`10M` populated from `HF` and repairing
  `NaN`/zero slopes) for both migration and v3.1+ restore; sped up and hardened
  UDP file restore (8-packet UDP drain per loop, confirmed `CLOSE`, transient
  `BUSY` and idempotent `COMMIT` retries, `0.5 s` chunk retry, live progress
  status); preserved full Station Profiles in the startup dialog and fixed live
  profile switching and dBm hiding under `hide_power_info`; and switched normal
  rotator moves to FAST throughout for starting torque.
- **v3.2.3 (12/7/2026)**: Compacted main and floating meter panels from `708px`
  to `624px` with matching `[RX/TX/WAIT]`, `[Web/Cfg]`, and `[Bands...]`
  controls; added a live-updating 21-band (`HF`–`10G`) Select Band subpanel;
  added automatic reopen of floating meter panels across restarts; enforced an
  8-char profile/rig name limit matching the bar width; and eliminated the
  startup `WAIT` delay on pre-3.0 legacy meters.
- **v3.2.2 (12/7/2026)**: Redesigned additional multi-meter panels
  (`meter_panel.py`) to match the main `708×44` meter bar look, menu bar,
  drag-to-move, and clickable profile picker; fixed live telemetry for pre-3.0
  meters on secondary UDP ports (`port - 1` reply listener + legacy fan-out and
  automatic `RFPM_KEEPALIVE` suppression for pre-3.0 firmware).
- **v3.2.1 (12/7/2026)**: Hardened both embedded HTTP Web UIs with salted
  1000-round SHA-256 password hashing, constant-time verification, fail-closed
  `403` until credentials are configured via the Desktop App (`Set Web Login...`
  / `Lock Web UI`), and non-blocking `429` failed-login cooldown; fixed rotator
  end-stop wrap/breakaway stall detection with bounded 1.5 s manual bump
  diagnostics (`cmd 235`) and Web UI `STALL` indicator; and added direct
  **Configuration → Meter Network, Web & Features...** menu access plus full
  bar drag-to-move in the Desktop App.
- **v3.2.0 (12/4/2026)**: Migrated both Teensy 4.1 controllers from
  `NativeEthernet` to vendored `QNEthernet` (`v0.37.0`); added Hamlib `rotctld`
  TCP (configurable port, default `4533`), auto-detected Yaesu GS232A/B &
  EasyComm II serial (`SerialUSB1`, tested with N1MM+ Rotor), two-mode ADC RFI
  filter, and N1MM+ Network OTRSP (TCP + UDP, default `12060`) with BCD
  priority; added password-protected, resizable HTTP Web UIs (port `80`,
  first-login password change, `MON`/`CMP` monitor modes) on both controllers;
  and added live runtime feature/port/serial-role configuration and Web
  Password Reset to the Desktop App.
- **v3.1.0**: Added read-only UDP backups, inspection/comparison, opt-in
  versioned LittleFS configuration (active + 5 histories) for both rotator and
  wattmeter, explicit legacy EEPROM migration, chunked meter file restore,
  history rollback, manual recovery, rotator 3-second soft-start & adaptive
  slowdown, live rotator config editor, unified cross-platform `Desktop_App`
  (Windows, Linux, Raspberry Pi OS) with station profiles and multi-meter
  panels, and vendored Teensy 4.1 libraries (`libraries/` + `build_firmware.ps1`).
  See [CHANGELOG.md](./CHANGELOG.md) for full technical details and bench test
  status.
- **v3.0.0 (12/1/2026)**: Switched Teensy wattmeter and rotator to non-blocking
  DHCP and caller-directed UDP replies, made wattmeter PTT interrupt-driven with
  guaranteed unkey on RX, added rotator 10-second control leases, and added
  persistent JSON startup configuration in the desktop app.
- **v2.8.x (6/2026–11/2026)**: Improved RF power sampling/PEP display response,
  lowered forward display cutoff to 1 W, improved serial/UDP responsiveness, and
  added Linux serial port support.

---

## Important User Notes & Warnings

- **Breaking Change (Pre-3.0 → v3.0+):** The v3.0+ DHCP and caller-directed
  UDP protocol is **not compatible** with pre-3.0 firmware or desktop apps.
  Update firmware and desktop apps together, configure DHCP reservations by MAC
  address, and back up pre-3.0 settings first using
  [MIGRATION_GUIDE_3_1.md](./MIGRATION_GUIDE_3_1.md).
- **Standalone First:** Both Teensy controllers are designed to operate
  standalone; USB and Ethernet are optional.
- **Unauthenticated UDP Maintenance:** v3.1 backup, migration, restore,
  rollback, and recovery UDP protocols are **unauthenticated**. Checksums and
  device MAC IDs detect accidental corruption, not attackers. Use maintenance
  features only on an **isolated, trusted network**.
- **Opt-In File Mode & Physical Isolation:** File-backed configuration and UDP
  maintenance are opt-in compile-time features (`build_firmware.ps1 -Mode file`)
  and disabled in default EEPROM builds. Always **physically disconnect RF
  keying/relay loads (meter) and motor power (rotator)** before uploading
  firmware, migrating, restoring, or recovering. Host tests and isolated bench
  tests do not replace physical load isolation during maintenance.
- **Backup Format Distinction:** Meter EEPROM backups (`meter-v1`) and
  configuration-file backups (`meter-file-v1`) are distinct formats; file
  backups store file bytes, not the live EEPROM operating state. Both cover the
  904-byte configuration layout (not the full 4,284-byte Teensy EEPROM).
- **Windows Launch:** Use `Desktop_App\pyRFPowerMeter.pyw` (optionally with
  `--profile <name>`) on Windows to launch without a console window; use
  **File → Show Debug Log** to view logs.

---

## Repository Structure

- `RF_Wattmeter_Teensy41_PCB_V1/` — Primary Teensy 4.1 PCB V1 wattmeter & band
  decoder firmware and host tests.
- `Teensy_UDP_Rotator_Controller/` — Teensy 4.1 headless UDP rotator controller
  firmware.
- `RFPM_Recovery/` — In-repository Arduino library for LittleFS configuration
  storage, validation, recovery status, and flash guard linker script.
- `libraries/` & `build_firmware.ps1` — Vendored pinned copies of all non-core
  Arduino libraries (`ADS1115_WE`, `QNEthernet`, `WDT_T4`,
  `ITEADLIB_Arduino_Nextion_patched`) and a reproducible offline build script
  that does not depend on external `Documents\Arduino\libraries`.
- `Desktop_App/` — Unified Python Tkinter desktop application, station
  profiles, multi-meter panels, and CLI backup/migration/recovery utilities.
- `Nextion Files/` — 2.4" and 3.5" Nextion touchscreen `.HMI` files.
- `RF_Wattmeter_Teensy41/`, `RF_Wattmeter_PSoC5LP/`, `RF_Power_meter/`,
  `RF_Nano_Headless/` — Earlier/alternative hardware platform ports.

---

## Planned Future Enhancements (ToDo)

### Desktop App
- **v3.3 — TCI 2.0+ Client**: Add a TCI 2.0+ client to `Desktop_App` so it can
  connect to TCI servers (such as `sdroxide`, ExpertSDR3, Thetis, or the
  companion [K7MDL2/DigiBridge](https://github.com/K7MDL2/DigiBridge) ESP32-S3
  DigiRig TCI server) to synchronize band selection and exchange RF
  power/SWR/auxiliary telemetry alongside amps, tuners, and loggers (building on
  the [K7MDL2/TCI-BLE-CI-V-Bridge](https://github.com/K7MDL2/TCI-BLE-CI-V-Bridge)
  ecosystem).
- Add an **Export / Import Editable JSON** workflow for meter and rotator
  backups so operators can edit human-readable named fields offline and
  re-pack a validated, checksummed backup file for restore (without manual
  checksum calculation).
- *(Ideas / Future Evaluation)* Evaluate whether expanded web-based
  configuration and control pages make sense alongside the compact Desktop App
  (tradeoffs: shared browser window sizing across multiple meters and TCI
  desktop integration favor keeping the Desktop App as the primary compact
  multi-meter, backup, and calibration UI while embedded web pages serve as
  lightweight monitors/controls).

### Wattmeter / Band Decoder
- *(Future / Optional after v3.3 Desktop TCI Client)* Evaluate an optional
  native Teensy 4.1 TCI 2.0+ client over `QNEthernet` for headless operation
  with TCI servers (`sdroxide` / **DigiBridge**), reusing the authority and
  priority rules proven in v3.3.

### Rotator Controller
- Optional hardware enhancement: add an RC low-pass filter (e.g., 1–4.7 kΩ +
  0.1 µF) on `A0` and a ferrite choke on the rotor cable for transmitter RF
  immunity.

---

## Licenses & Third-Party Attributions

This repository's original source code is licensed under the **MIT License**
(Copyright (c) 2020 K7MDL2 — see [LICENSE](./LICENSE)).

### Vendored & Linked Libraries

| Library | Author / Upstream | License | Notes |
| :--- | :--- | :--- | :--- |
| **QNEthernet** (`v0.37.0`) | Shawn Silverman ([ssilverman/QNEthernet](https://github.com/ssilverman/QNEthernet)) | **AGPL-3.0-or-later** ([LICENSE](./libraries/QNEthernet/LICENSE)) | lwIP-based non-blocking Ethernet stack for Teensy 4.1. Distributed firmware binaries linked with QNEthernet are subject to AGPL-3.0-or-later source-availability terms. |
| **ADS1115_WE** (`v1.5.5`) | Wolfgang Ewald ([wollewald/ADS1115_WE](https://github.com/wollewald/ADS1115_WE)) | **MIT** ([LICENSE](./libraries/ADS1115_WE/LICENSE)) | 16-bit I2C ADC driver for RF forward/reflected power and temperature. |
| **WDT_T4** (`v0.1`) | Antonio Brewer / tonton81 ([tonton81/WDT_T4](https://github.com/tonton81/WDT_T4)) | **MIT** ([LICENSE](./libraries/WDT_T4/LICENSE)) | Teensy 4.x hardware watchdog timer library. |
| **ITEADLIB_Arduino_Nextion** (patched) | ITEAD Studio ([itead/ITEADLIB_Arduino_Nextion](https://github.com/itead/ITEADLIB_Arduino_Nextion)) | **MIT** ([license.md](./libraries/ITEADLIB_Arduino_Nextion_patched/license.md)) / **GPL-2.0-or-later** (per source file headers) | Patched Nextion HMI display driver. |
| **Teensyduino Core & Standard Libraries** | PJRC (`EEPROM`, `LittleFS`, `Wire`, `SPI`, `SD`, `SdFat`, `SoftwareSerial`) | MIT / BSD / GPL (per Teensyduino distribution) | Provided by the `teensy:avr` board package. |

### UI & Protocol References

- **PyroRotator** (PJ4 / PyroLabs, [Pyrodrifter/PyroRotator](https://github.com/Pyrodrifter/PyroRotator)): Visual layout and `/api/status` monitor/kiosk inspiration for the Teensy rotator and wattmeter web monitor UIs (the Teensy `QNEthernet` HTTP server and front-end HTML/SVG/JS were implemented from scratch).
- **Hamlib `rotctld`** ([hamlib.github.io](https://hamlib.github.io/)), **Yaesu GS232A/B**, **EasyComm II**, **N1MM+ OTRSP**, and **WSJT-X**: Interoperability protocol specifications referenced for control and telemetry compatibility; no third-party protocol source code is copied.
