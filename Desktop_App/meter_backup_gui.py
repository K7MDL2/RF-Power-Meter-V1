"""Desktop controls for wattmeter configuration backup, restore, and migration."""

import queue
import re
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog

import eeprom_backup_gui
import eeprom_restore
import meter_backup
import meter_config_recovery
import meter_file_backup
import meter_file_restore
import meter_migration
import window_position


def backup_meter(parent, host, port):
    if not eeprom_backup_gui.messagebox.askyesno(
        "Legacy Meter EEPROM backup",
        f"Back up saved legacy EEPROM from {host}:{port} over UDP?\n\n"
        "Confirm this is the intended meter running snapshot-capable EEPROM firmware. "
        "Older pre-3.0 firmware cannot back up EEPROM and may redirect telemetry. "
        "Unsaved edits are not included.",
        parent=parent,
    ):
        return
    eeprom_backup_gui.backup(parent, host, port, "Meter",
                             meter_backup.read_meter, meter_backup.write_backup)


def inspect_meter_backup(parent):
    eeprom_backup_gui.inspect(parent, "Meter", meter_backup.read_backup,
                              meter_backup.describe_backups)


def backup_meter_file(parent, host, port):
    if not eeprom_backup_gui.messagebox.askyesno(
        "Meter configuration backup",
        f"Back up the active configuration file from {host}:{port} over UDP?\n\n"
        "Requires v3.1 file-backed meter firmware. "
        "Older firmware may redirect telemetry. Use on an isolated trusted network and "
        "verify the target. Current EEPROM operating state and unsaved edits are not included.",
        parent=parent,
    ):
        return
    eeprom_backup_gui.backup(parent, host, port, "Meter", meter_file_backup.read_meter_file,
                             meter_file_backup.write_backup, medium="configuration file")


def inspect_meter_file_backup(parent):
    eeprom_backup_gui.inspect(parent, "Meter", meter_file_backup.read_backup,
                              meter_file_backup.describe_backups, medium="configuration file")


def migrate_meter_file(parent, host, port):
    title = "Meter legacy EEPROM migration"
    original_path = filedialog.askopenfilename(
        parent=parent, title="Select meter EEPROM backup saved before firmware upload",
        filetypes=[("JSON files", "*.json"), ("All files", "*")])
    if not original_path:
        return
    current_path = filedialog.asksaveasfilename(
        parent=parent, title="Save a new backup of current legacy EEPROM",
        defaultextension=".json", filetypes=[("JSON files", "*.json"), ("All files", "*")],
        confirmoverwrite=False)
    if not current_path:
        return
    if not messagebox.askyesno(
        title, f"Compare the backup with the legacy EEPROM at {host}:{port} and save a new backup?\n\n"
        "This check is read-only; migration requires a separate confirmation. Requires "
        "v3.1 file-backed meter firmware on an isolated trusted network.",
        parent=parent):
        return

    progress = tk.Toplevel(parent)
    progress.title(title)
    tk.Label(progress, text="Checking legacy meter EEPROM...").pack(padx=24, pady=20)
    window_position.track_auxiliary_window(
        progress, "pyRFPowerMeter_meter_migration_preflight_window.json", allow_close=False)
    results = queue.Queue()

    def worker():
        try:
            original = meter_migration._read_validated_legacy(original_path)
            current = meter_file_backup.read_legacy_meter(host, port)
            if (original["hardware_id"], original["eeprom_hex"]) != (
                    current["hardware_id"], current["eeprom_hex"]):
                raise ValueError("Live legacy EEPROM does not match the pre-upload backup")
            meter_backup.write_backup(current_path, current)
            results.put(((original, current), None))
        except (OSError, ValueError) as error:
            results.put((None, error))

    thread = threading.Thread(target=worker, daemon=True)

    def poll():
        if thread.is_alive():
            progress.after(100, poll)
            return
        try:
            result, error = results.get_nowait()
        except queue.Empty:
            progress.destroy()
            messagebox.showerror(title, "Preflight failed unexpectedly; see console for details.",
                                 parent=parent)
            return
        progress.destroy()
        if error is not None:
            messagebox.showerror(title, f"Preflight failed: {error}", parent=parent)
            return
        original, current = result
        _, repairs = eeprom_restore.sanitize_legacy_meter_image(bytes.fromhex(current["eeprom_hex"]))
        repair_note = (
            f"\n\nNote: {len(repairs)} legacy NaN/zero-slope/uninitialized field(s) "
            "will be replaced with safe defaults during migration."
            if repairs else ""
        )
        if not messagebox.askyesno(
            title, f"Backups match for meter {current['hardware_id']}.\n"
            f"Verified backup: {current_path}{repair_note}\n\n"
            "Migrate these settings to LittleFS file 0 and reboot the meter?\n\n"
            "Isolate RF keying and relay loads first. UDP maintenance is "
            "unauthenticated: use only on an isolated trusted network.",
            parent=parent):
            return
        _run_meter_migration(parent, host, port, original_path, current_path, original, current)

    thread.start()
    progress.after(100, poll)


def _run_meter_migration(parent, host, port, original_path, current_path, original, current):
    title = "Meter legacy EEPROM migration"
    progress = tk.Toplevel(parent)
    progress.title(title)
    tk.Label(progress, text="Migrating and verifying meter configuration...").pack(padx=24, pady=20)
    window_position.track_auxiliary_window(
        progress, "pyRFPowerMeter_meter_migration_window.json", allow_close=False)
    results = queue.Queue()

    def worker():
        try:
            results.put((meter_migration.migrate(
                host, port, original_path, current_path, confirmed=True,
                original_snapshot=original, saved_snapshot=current), None))
        except (OSError, ValueError) as error:
            results.put((None, error))

    thread = threading.Thread(target=worker, daemon=True)

    def poll():
        if thread.is_alive():
            progress.after(100, poll)
            return
        try:
            result, error = results.get_nowait()
        except queue.Empty:
            progress.destroy()
            messagebox.showerror(title, "Migration outcome unknown: worker failed unexpectedly. "
                                 "Keep loads isolated and inspect the meter; do not retry blindly.",
                                 parent=parent)
            return
        progress.destroy()
        if error is not None:
            messagebox.showerror(title, f"Migration failed: {error}\n\nKeep loads isolated. "
                                 "If the outcome is unknown, inspect the meter before any retry.",
                                 parent=parent)
            return
        messagebox.showinfo(
            title, f"Meter {result['hardware_id']} reports active file configuration matching the backup.\n"
            f"Backup: {current_path}\n\nVerify calibration, polarities and physical safety before "
            "reconnecting RF keying or relay loads.", parent=parent)

    thread.start()
    progress.after(100, poll)


def rollback_meter_file(parent, host, port):
    version = simpledialog.askinteger(
        "Meter file rollback", "Select history version (1 = newest, 5 = oldest):",
        parent=parent, minvalue=1, maxvalue=5)
    if version is not None:
        restore_meter_file(parent, host, port, history_version=version)


def restore_meter_file(parent, host, port, *, history_version=None):
    title = "Meter file rollback" if history_version is not None else "Meter file restore"
    if history_version is not None:
        candidate_path = filedialog.asksaveasfilename(
            parent=parent, title=f"Save a new backup of history version {history_version}",
            defaultextension=".json", filetypes=[("JSON files", "*.json"), ("All files", "*")],
            confirmoverwrite=False)
    else:
        candidate_path = filedialog.askopenfilename(
            parent=parent, title="Select meter configuration or EEPROM backup to restore",
            filetypes=[("JSON files", "*.json"), ("All files", "*")])
    if not candidate_path:
        return
    before_path = filedialog.asksaveasfilename(
        parent=parent, title="Save a new backup of current active configuration file",
        defaultextension=".json", filetypes=[("JSON files", "*.json"), ("All files", "*")],
        confirmoverwrite=False)
    if not before_path:
        return
    if not messagebox.askyesno(
        title, f"Prepare {'history rollback' if history_version else 'file restore'} for meter at "
        f"{host}:{port} and save a verified before-backup?\n\n"
        "This check is read-only; writing requires a separate confirmation. "
        "Use only on an isolated trusted network.",
        parent=parent):
        return

    progress = tk.Toplevel(parent)
    progress.title(title)
    tk.Label(progress, text="Preparing verified meter backups...").pack(padx=24, pady=20)
    window_position.track_auxiliary_window(
        progress, "pyRFPowerMeter_meter_restore_preflight_window.json", allow_close=False)
    results = queue.Queue()

    def worker():
        try:
            if history_version is not None:
                res = meter_file_restore.prepare_history(
                    host, port, history_version, candidate_path, before_path)
            else:
                res = meter_file_restore.prepare(host, port, candidate_path, before_path)
            results.put((res, None))
        except (OSError, ValueError) as error:
            results.put((None, error))

    thread = threading.Thread(target=worker, daemon=True)

    def poll():
        if thread.is_alive():
            progress.after(100, poll)
            return
        try:
            result, error = results.get_nowait()
        except queue.Empty:
            progress.destroy()
            messagebox.showerror(title, "Prepare failed unexpectedly; see console for details.",
                                 parent=parent)
            return
        progress.destroy()
        if error is not None:
            messagebox.showerror(title, f"Prepare failed: {error}", parent=parent)
            return
        candidate, before = result
        repairs = []
        if history_version is None:
            _, repairs = meter_file_backup.read_validated_candidate(
                candidate_path, return_repairs=True)
        repair_note = (
            f"\n\nNote: {len(repairs)} legacy NaN/zero-slope/uninitialized field(s) "
            "in this backup will be replaced with safe defaults during restore."
            if repairs else ""
        )
        if not messagebox.askyesno(
            title, f"Verified before-backup saved: {before_path}\n"
            f"Target meter: {before['hardware_id']}{repair_note}\n\n"
            "Write the selected configuration to file 0 (rotating history) and reboot the meter?\n\n"
            "Isolate RF keying and relay loads first. Unauthenticated UDP maintenance: use only "
            "on an isolated trusted network.",
            parent=parent):
            return
        _run_meter_restore(parent, host, port, candidate_path, before_path,
                           candidate, before, history_version)

    thread.start()
    progress.after(100, poll)


def _run_meter_restore(parent, host, port, candidate_path, before_path,
                       candidate, before, history_version):
    title = "Meter file rollback" if history_version is not None else "Meter file restore"
    progress = tk.Toplevel(parent)
    progress.title(title)
    status_var = tk.StringVar(value="Restoring and verifying meter configuration...")
    tk.Label(progress, textvariable=status_var, width=48, anchor="w").pack(padx=24, pady=20)
    window_position.track_auxiliary_window(
        progress, "pyRFPowerMeter_meter_restore_window.json", allow_close=False)
    results = queue.Queue()
    status_holder = ["Restoring and verifying meter configuration..."]
    started_at = time.monotonic()

    def worker():
        try:
            results.put((meter_file_restore.restore(
                host, port, candidate_path, before_path, confirmed=True,
                candidate_snapshot=candidate, before_snapshot=before,
                history_version=history_version,
                on_status=lambda msg: status_holder.__setitem__(0, msg)), None))
        except (OSError, ValueError) as error:
            results.put((None, error))

    thread = threading.Thread(target=worker, daemon=True)

    def poll():
        if thread.is_alive():
            elapsed = int(time.monotonic() - started_at)
            status_var.set(f"{status_holder[0]} ({elapsed}s)")
            progress.after(100, poll)
            return
        try:
            result, error = results.get_nowait()
        except queue.Empty:
            progress.destroy()
            messagebox.showerror(title, "Restore outcome unknown: worker failed unexpectedly. "
                                 "Keep loads isolated and inspect the meter; do not retry blindly.",
                                 parent=parent)
            return
        progress.destroy()
        if error is not None:
            messagebox.showerror(title, f"Restore failed: {error}\n\nKeep loads isolated. "
                                 "If the outcome is unknown, inspect the meter before any retry.",
                                 parent=parent)
            return
        messagebox.showinfo(
            title, f"Meter {result['hardware_id']} active configuration matches the restored backup.\n"
            f"Before-backup: {before_path}\n\nVerify calibration, polarities and physical safety "
            "before reconnecting RF keying or relay loads.", parent=parent)

    thread.start()
    progress.after(100, poll)


def manual_recovery_meter(parent, host, port):
    title = "Meter configuration recovery"
    operation = simpledialog.askstring(
        title,
        "Enter recovery operation:\n"
        "  KEEP_NEW or KEEP_OLD (for RECOVERY_REQUIRED)\n"
        "  REPAIR_V1 .. REPAIR_V5 (for INVALID_IMAGE)",
        parent=parent)
    if not operation:
        return
    operation = operation.strip().upper()
    if operation not in ("KEEP_NEW", "KEEP_OLD") and not re.fullmatch(r"REPAIR_V[1-5]", operation):
        messagebox.showerror(title, "Invalid recovery operation.", parent=parent)
        return
    if not messagebox.askyesno(
        title, f"Send recovery command {operation} to meter at {host}:{port}?\n\n"
        "Isolate RF keying and relay loads first. Unauthenticated UDP maintenance: use only "
        "on an isolated trusted network.",
        parent=parent):
        return

    progress = tk.Toplevel(parent)
    progress.title(title)
    tk.Label(progress, text=f"Running meter recovery ({operation})...").pack(padx=24, pady=20)
    window_position.track_auxiliary_window(
        progress, "pyRFPowerMeter_meter_recovery_window.json", allow_close=False)
    results = queue.Queue()

    def worker():
        try:
            results.put((meter_config_recovery.recover(host, port, operation, confirmed=True), None))
        except (OSError, ValueError) as error:
            results.put((None, error))

    thread = threading.Thread(target=worker, daemon=True)

    def poll():
        if thread.is_alive():
            progress.after(100, poll)
            return
        try:
            result, error = results.get_nowait()
        except queue.Empty:
            progress.destroy()
            messagebox.showerror(title, "Recovery outcome unknown: worker failed unexpectedly.",
                                 parent=parent)
            return
        progress.destroy()
        if error is not None:
            messagebox.showerror(title, f"Recovery failed: {error}", parent=parent)
            return
        messagebox.showinfo(
            title, f"Meter {result['hardware_id']} recovered and reports READY.\n\n"
            "Verify calibration, polarities and physical safety before reconnecting loads.",
            parent=parent)

    thread.start()
    progress.after(100, poll)
