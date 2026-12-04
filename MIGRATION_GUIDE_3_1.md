# Operator's Guide: Migrating to v3.1+ from Pre-3.1

This guide walks through upgrading a **Teensy 4.1 RF Wattmeter / Band Decoder**
or **Teensy 4.1 UDP Rotator Controller** from pre-3.1 firmware (pre-3.0 or
v3.0.x) to **v3.1 or higher (v3.1 / v3.2+)**, including migrating calibration
and configuration to the versioned LittleFS file store.

> **Already on v3.1.0 and upgrading to v3.2+?**
> No re-migration is required. Your existing LittleFS active configuration
> (file `0`), 5 history versions (`1`–`5`), and v3.1 backup JSON files carry
> forward unchanged. v3.2 runtime feature flags, network ports, and Web UI
> login credentials are stored separately at EEPROM offset `2048` (defaulting
> to `admin` / `0000` with a first-login password change prompt).

---

## 1. Before You Start — Safety & Prerequisites

1. **Physically isolate all connected equipment before flashing or migrating:**
   - **Wattmeter / Band Decoder**: Disconnect RF keying (PTT), transverter,
     amplifier, and antenna-switch relay cables.
   - **Rotator Controller**: Disconnect motor AC/DC power so relays cannot turn
     the antenna.
2. **Use an isolated, trusted network:**
   - UDP backup, migration, restore, rollback, and recovery commands are
     **unauthenticated**. Checksums and hardware MAC IDs detect accidental
     corruption, not unauthorized senders.
3. **Update firmware and desktop apps together:**
   - v3.0+ UDP networking (DHCP + caller-directed replies) is **not compatible**
     with pre-3.0 firmware or desktop apps.
   - v3.1 maintenance replies (`*_ACK` + `RFPM_MAINT_ACK_V1`) require the
     matching v3.1 `Desktop_App` scripts.
4. **Preserve calibration data BEFORE uploading firmware:**
   - Firmware upload can erase flash or EEPROM depending on build/uploader
     behavior. Never flash without a verified backup saved off the device.
5. **Know which path applies to your device:**
   - **Pre-3.0 firmware (v2.8.x or earlier)** → Start at [Section 2](#2-upgrading-a-pre-30-wattmeter-v28x-and-earlier).
   - **v3.0.x / `3.0.0-recovery-dev1` Wattmeter** → Start at [Section 3](#3-migrating-a-v30x-wattmeter-to-v31-file-configuration).
   - **v3.0.x / `3.0.0-recovery-dev1` Rotator** → Start at [Section 4](#4-migrating-a-v30x-rotator-to-v31-file-configuration).

---

## 2. Upgrading a Pre-3.0 Wattmeter (v2.8.x and Earlier)

Pre-3.0 firmware does not support the `RFPM_METER_V1` EEPROM snapshot endpoint
or DHCP. Capture its live settings first before flashing.

### Step 2.1 — Capture Partial Pre-3.0 Settings

1. Launch the source-based v3.1 `Desktop_App\pyRFPowerMeter.py` (or `.pyw`).
2. Connect to the meter over its main USB serial port or UDP:
   - Pre-3.0 UDP firmware sends replies to desktop port `7940`. Ensure your PC
     uses the configured destination IP and allows inbound UDP `7940`.
3. Once telemetry is flowing, choose **Configuration → Legacy Upgrade &
   Migration (Pre-3.1) → Capture Pre-3.0 Meter Settings (Partial)...**.
4. Confirm the meter is pre-3.0 and save to a new JSON file (do not send other
   commands during capture).
   - *Limitation*: This captures 21 rounded calibration rows and one decoder
     report for the current band; it is **not** a full raw EEPROM image. Keep
     any written calibration notes as well.

### Step 2.2 — Set Up DHCP Reservation

v3.0+ firmware obtains its IP via DHCP instead of static EEPROM bytes:
1. Note the Teensy's MAC address (printed on the USB debug serial console at
   startup, e.g. `MAC: 04:e9:e5:xx:xx:xx`).
2. Create a DHCP reservation on your router (for example `192.168.2.190` for
   Meter ID 101 or `192.168.2.188` for Meter ID 100).

### Step 2.3 — Flash v3.1 Firmware & Verify

1. If you want standard EEPROM mode first, flash the default v3.1 build (no
   file-config flags), verify the meter boots and gets its DHCP address, and
   take a full `meter-v1` EEPROM backup using **Configuration → Legacy Upgrade
   & Migration (Pre-3.1) → Backup Legacy Meter EEPROM (v3.0)...** (or
   `meter_backup.py`).
2. Run **Configuration → Legacy Upgrade & Migration (Pre-3.1) → Review Pre-3.0
   Meter Settings (Offline)...** (or
   `python Desktop_App\legacy_meter_migration.py legacy.json meter-backup.json`)
   to confirm your calibration rows survived the upgrade intact.
3. Once you have a verified `meter-v1` EEPROM backup, continue to
   [Section 3](#3-migrating-a-v30x-wattmeter-to-v31-file-configuration) to move
   to LittleFS file-backed configuration.

---

## 3. Migrating a v3.0.x Wattmeter to v3.1 File Configuration

> **Note:** Default v3.1 builds continue to use EEPROM. File-backed
> configuration is enabled at compile time with `RFPM_METER_FILE_CONFIG`,
> `RFPM_METER_UDP_MIGRATION`, `RFPM_METER_UDP_RESTORE`, and the supplemental
> linker guard `RFPM_Recovery\rfpm_teensy41_flash_guard.ld`.

### Step 3.1 — Take a Verified Pre-Upload EEPROM Backup

If the meter is running snapshot-capable v3.0/v3.1 EEPROM firmware:

```powershell
python Desktop_App\meter_backup.py 192.168.2.190 meter-pre-upload.json
```

(Or use **Configuration → Legacy Upgrade & Migration (Pre-3.1) → Backup Legacy
Meter EEPROM (v3.0)...** in `Desktop_App`.)
Confirm the command reports success and verify the target hardware ID matches
your meter.

### Step 3.2 — Build, Check HEX Guard, and Upload

1. Compile the wattmeter sketch with:
   - Board: `teensy:avr:teensy41:usb=serial3,speed=600,opt=o2std,keys=en-us`
   - Libraries: `RF_Wattmeter_Teensy41_PCB_V1\nextion_patched\ITEADLIB_Arduino_Nextion_patched`, `WDT_T4`, and `RFPM_Recovery`
   - Flags: `-DRFPM_METER_FILE_CONFIG -DRFPM_METER_UDP_MIGRATION -DRFPM_METER_UDP_RESTORE`
   - Linker guard: `RFPM_Recovery\rfpm_teensy41_flash_guard.ld`
2. Check the generated `.hex` file does not overlap `0x60740000`:

```powershell
python Desktop_App\firmware_hex_guard.py <path-to-RF_Wattmeter_Teensy41_PCB_V1.ino.hex>
```

3. With RF keying and relay loads disconnected, upload to the wattmeter's
   Teensy USB port.

### Step 3.3 — Verify `BLANK` Recovery State

After upload, the meter will **not** enable outputs and will **not**
automatically format LittleFS or import EEPROM. It enables recovery Ethernet
(non-blocking DHCP, with a link-checked fallback to `192.168.2.190` after 10
seconds if no DHCP lease is received, even if Ethernet was previously disabled).

Check status from a terminal:

```powershell
python Desktop_App\recovery_status.py meter 192.168.2.190
```

Expected output:
- `Device: meter-v1  Hardware ID: <your-mac>  Boot status: BLANK` (or
  `UNPROVISIONED`).

### Step 3.4 — Migrate Legacy EEPROM to File 0

1. In `Desktop_App`, choose **Configuration → Legacy Upgrade & Migration
   (Pre-3.1) → Migrate Meter EEPROM to v3.1 File...**.
2. Select your pre-upload backup (`meter-pre-upload.json`) and choose a new
   filename for the live post-upload legacy backup.
3. Confirm the read-only preflight. The app reads the live legacy EEPROM via
   `RFPM_METER_LEGACY_V1`, verifies every byte matches your pre-upload backup,
   and saves the verified second backup.
4. Confirm the migration prompt. The meter inhibits outputs, formats blank
   LittleFS flash, writes and verifies file `0`, sends `IMPORTED_ACK`, receives
   the desktop's `RFPM_MAINT_ACK_V1`, and reboots.
5. Wait for the app to report that the meter is `READY` and its active file `0`
   matches the backup byte-for-byte.

### Step 3.5 — Save a Fresh Configuration-File Backup

Choose **Configuration → Meter Backup & Restore → Backup Meter
Configuration...** and save a verified `meter-file-v1` backup.

> **Operating State vs. Configuration File:** In file-backed mode, the four
> automatic operating-state bytes (**selected band**, **operating mode**,
> **serial data output**, and **Ethernet data output**) remain stored in EEPROM
> so band changes and streaming toggles do not rotate the five LittleFS history
> files. Configuration-file backups (`meter-file-v1`) record the file's stored
> bytes, not the live EEPROM operating state.

---

## 4. Migrating a v3.0.x Rotator to v3.1 File Configuration

1. **Disconnect motor power.**
2. Take a verified pre-upload backup:
   ```powershell
   python Desktop_App\rotator_backup.py 192.168.2.189 rotator-pre-upload.json
   ```
   *(Note: rotator presets are not stored in EEPROM and are not included.)*
3. Build the rotator sketch with `-DRFPM_ROTATOR_FILE_CONFIG
   -DRFPM_ROTATOR_UDP_MIGRATION -DRFPM_ROTATOR_UDP_RESTORE` and
   `RFPM_Recovery\rfpm_teensy41_flash_guard.ld`, verify with
   `firmware_hex_guard.py`, and upload.
4. Verify boot status is `BLANK` or `UNPROVISIONED`:
   ```powershell
   python Desktop_App\recovery_status.py rotator 192.168.2.189
   ```
5. In `Desktop_App`, choose **Configuration → Legacy Upgrade & Migration
   (Pre-3.1) → Migrate Rotor EEPROM to v3.1 File...**, select
   `rotator-pre-upload.json`, save a new post-upload legacy backup, and confirm
   migration.
6. Confirm the app verifies `READY` and matching active settings after reboot.

---

## 5. Restore, History Rollback, and Manual Recovery

Once running in file-backed mode, each changed configuration save or restore
retains the previous active configuration as **version 1** (newest) through
**version 5** (oldest). Identical restores are no-ops and do not rotate history
or reboot.

| Task | Wattmeter (**Configuration → Meter Backup & Restore**) | Rotator (**Configuration → Rotor Backup & Restore**) |
| ---- | ------------------------------------------------------ | ---------------------------------------------------- |
| Back up active file | **Backup Meter Configuration...** | **Backup Rotor Configuration...** |
| Inspect / compare | **Inspect / Compare Meter Backups...** | **Inspect / Compare Rotor Backups...** |
| Restore from backup | **Restore Meter Configuration...** | **Restore Rotor Configuration...** |
| Roll back history (1–5) | **Rollback Meter History (1-5)...** | **Rollback Rotor History (1-5)...** |
| Recover interrupted/damaged file | **Recover Meter Configuration...** | **Recover Rotor Configuration...** |

### Manual Recovery Operations

If a write is interrupted by power loss or file `0` is damaged, outputs remain
inhibited on reboot. Check status first with `recovery_status.py`:

- **`RECOVERY_REQUIRED`** (interrupted directory exchange):
  - Choose `KEEP_NEW` to finish switching to the staged configuration, or
    `KEEP_OLD` to keep the previous active configuration.
- **`INVALID_IMAGE`** (corrupt active file `0`):
  - Choose `REPAIR_V1` through `REPAIR_V5` to copy a verified history version
    into file `0` (history files `1`–`5` are left untouched).

### If an Operation Reports "Outcome Unknown" or Times Out

**Do not retry blindly.** A lost reply or confirmation does not mean the flash
write failed:
1. Keep all RF keying, relay loads, and motor power disconnected.
2. Run `python Desktop_App\recovery_status.py <meter|rotator> <ip>` to see
   whether the controller is `READY`, `PENDING`, `RECOVERY_REQUIRED`, or
   `INVALID_IMAGE`.
3. Capture a read-only backup and inspect the active bytes before deciding
   whether to retry or roll back.

---

## 6. Post-Migration Verification Checklist

Before reconnecting RF keying, transverters, amplifiers, antenna relays, or
rotator motor power:

- [ ] `recovery_status.py` reports `READY` and the expected hardware MAC ID.
- [ ] A fresh read-only configuration backup has been saved and inspected.
- [ ] Band calibration rows, PTT input/output polarities, and band-decoder
      patterns (meter) or CW/CCW limits and offset (rotator) have been
      independently verified.
- [ ] Normal standalone operation (power cycle without PC/network connected)
      has been verified on the bench.
