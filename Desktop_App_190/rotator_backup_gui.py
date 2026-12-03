"""Desktop controls for rotator backups and experimental file maintenance."""

import queue
import threading
import re
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog

import eeprom_backup_gui
import eeprom_restore
import rotator_backup
import rotator_config_recovery
import rotator_file_restore
import rotator_migration
import window_position


def backup_rotator(parent, host, port):
    eeprom_backup_gui.backup(parent, host, port, "Rotator",
                             rotator_backup.read_rotator, rotator_backup.write_backup)


def inspect_rotator_backup(parent):
    eeprom_backup_gui.inspect(parent, "Rotator", rotator_backup.read_backup,
                              rotator_backup.describe_backups)


def prepare_file_migration(parent, host, port, *, migrate=False):
    title = "Rotator file migration preflight"
    original_path = filedialog.askopenfilename(
        parent=parent, title="Select rotator backup saved before firmware upload",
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
        title, f"Compare the backup with the legacy EEPROM at {host}:{port} "
        "and save a new backup?\n\n"
        "This check is read-only; migration requires a separate confirmation. Use only with "
        "experimental file-config firmware: older firmware may change rotator ownership. "
        "Device IDs are not authenticated; use a trusted network and verify the target independently.",
        parent=parent):
        return

    progress = tk.Toplevel(parent)
    progress.title(title)
    tk.Label(progress, text="Checking legacy rotator settings...").pack(padx=24, pady=20)
    window_position.track_auxiliary_window(
        progress, "pyRFPowerMeter_rotator_migration_preflight_window.json", allow_close=False)
    results = queue.Queue()

    def worker():
        try:
            results.put((eeprom_restore.prepare_rotator_file_migration(
                host, port, original_path, current_path), None))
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
            messagebox.showerror(title, "Preflight failed unexpectedly; see the console for details. "
                                 "Any new backup may be incomplete or unverified.", parent=parent)
            return
        progress.destroy()
        if error is not None:
            messagebox.showerror(title, f"Preflight failed: {error}\n\nAny new backup may be "
                                 "incomplete or unverified. Choose a new filename if retrying.",
                                 parent=parent)
            return
        original, current = result
        if migrate:
            if messagebox.askyesno(
                title, f"Backups match for rotator {current['hardware_id']}.\n"
                f"Verified backup: {current_path}\n\n"
                "Migrate these settings to LittleFS and reboot the controller?\n\n"
                "Disconnect motor power first. This experimental operation may require manual "
                "recovery if interrupted. The UDP command is unauthenticated: use an isolated, "
                "trusted network. A timeout can leave the outcome unknown.",
                parent=parent):
                _migrate_file(parent, host, port, original_path, current_path, original, current)
            return
        messagebox.showinfo(
            title, f"Matching hardware ID: {current['hardware_id']}\n"
            f"Pre-upload firmware: {original['firmware']}\n"
            f"Current firmware: {current['firmware']}\n"
            f"Verified legacy backup: {current_path}\n\n"
            "The 18 legacy bytes match. No migration or restore was performed or authorized. "
            "Recheck before any future write. Hardware IDs are not authenticated; calibration, "
            "limits and physical safety were not checked.", parent=parent)

    thread.start()
    progress.after(100, poll)


def _migrate_file(parent, host, port, original_path, current_path, original, current):
    title = "Rotator file migration"
    progress = tk.Toplevel(parent)
    progress.title(title)
    tk.Label(progress, text="Migrating and verifying rotator configuration...").pack(padx=24, pady=20)
    window_position.track_auxiliary_window(
        progress, "pyRFPowerMeter_rotator_migration_window.json", allow_close=False)
    results = queue.Queue()

    def worker():
        try:
            results.put((rotator_migration.migrate(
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
                                 "Keep motor power disconnected and inspect the controller; do not retry blindly.",
                                 parent=parent)
            return
        progress.destroy()
        if error is not None:
            messagebox.showerror(
                title, f"Migration failed: {error}\n\nKeep motor power disconnected. "
                "If the outcome is unknown, inspect the controller before any retry. "
                f"Saved backup: {current_path}", parent=parent)
            return
        messagebox.showinfo(
            title, f"Rotator {result['hardware_id']} reports active settings matching the verified backup.\n"
            f"Backup: {current_path}\n\nDevice identity is not authenticated. Check configuration, "
            "limits and physical safety before reconnecting motor power.", parent=parent)

    thread.start()
    progress.after(100, poll)


def rollback_file(parent, host, port):
    version = simpledialog.askinteger(
        "Rotator file rollback", "Select history version (1 = newest, 5 = oldest):",
        parent=parent, minvalue=1, maxvalue=5)
    if version is not None:
        restore_file(parent, host, port, history_version=version)


def manual_recovery(parent, host, port):
    title = "Rotator manual configuration recovery"
    choice = simpledialog.askstring(
        title,
        "Interrupted exchange choice:\nKEEP_NEW = finish new staged config\n"
        "KEEP_OLD = restore prior config\nREPAIR = replace corrupt active file from history\n\n"
        "Requires experimental file-config and UDP-restore firmware. "
        "Released v3.0 and 3.0.0-recovery-dev1 firmware do not support this operation.",
        parent=parent)
    if choice is None:
        return
    operation = choice.strip().upper()
    if operation == "REPAIR":
        version = simpledialog.askinteger(
            "Select retained version", "Repair with history version (1 = newest, 5 = oldest):",
            parent=parent, minvalue=1, maxvalue=5)
        if version is None:
            return
        operation = f"REPAIR_V{version}"
    if operation not in ("KEEP_NEW", "KEEP_OLD") and not re.fullmatch(r"REPAIR_V[1-5]", operation):
        messagebox.showerror(title, "Choose KEEP_NEW, KEEP_OLD, or REPAIR.", parent=parent)
        return
    if not messagebox.askyesno(
        title, f"Explicitly run {operation} on the rotator at {host}:{port}?\n\n"
        "Released v3.0 and 3.0.0-recovery-dev1 firmware do not support this operation. "
        "Disconnect motor power first. This will stop motion and may reboot the controller. "
        "This is an unauthenticated experimental UDP operation; use an isolated trusted network. "
        "A timeout can leave the outcome unknown.",
        parent=parent):
        return

    progress = tk.Toplevel(parent)
    progress.title(title)
    tk.Label(progress, text="Recovering and verifying rotator configuration...").pack(padx=24, pady=20)
    window_position.track_auxiliary_window(
        progress, "pyRFPowerMeter_rotator_manual_recovery_window.json", allow_close=False)
    results = queue.Queue()

    def worker():
        try:
            results.put((rotator_config_recovery.recover(
                host, port, operation, confirmed=True), None))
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
            messagebox.showerror(
                title, "Recovery outcome unknown: worker failed unexpectedly. "
                "Keep motor power disconnected and inspect the controller before retrying.",
                parent=parent)
            return
        progress.destroy()
        if error is not None:
            messagebox.showerror(
                title, f"Recovery failed: {error}\n\nKeep motor power disconnected. "
                "If the outcome is unknown, inspect the controller before any retry.",
                parent=parent)
            return
        messagebox.showinfo(
            title, f"Rotator {result['hardware_id']} returned READY with active settings:\n"
            f"{result['eeprom_hex']}\n\nDevice identity is not authenticated. "
            "Check configuration and physical safety before reconnecting motor power.",
            parent=parent)

    thread.start()
    progress.after(100, poll)


def restore_file(parent, host, port, *, history_version=None):
    title = "Rotator file rollback" if history_version is not None else "Rotator file restore"
    if history_version is None:
        candidate_path = filedialog.askopenfilename(
            parent=parent, title="Select rotator settings backup to restore",
            filetypes=[("JSON files", "*.json"), ("All files", "*")])
    else:
        candidate_path = filedialog.asksaveasfilename(
            parent=parent, title=f"Save selected history version {history_version}",
            defaultextension=".json", filetypes=[("JSON files", "*.json"), ("All files", "*")],
            confirmoverwrite=False)
    if not candidate_path:
        return
    before_path = filedialog.asksaveasfilename(
        parent=parent, title="Save a new backup of current rotator configuration",
        defaultextension=".json", filetypes=[("JSON files", "*.json"), ("All files", "*")],
        confirmoverwrite=False)
    if not before_path:
        return
    if not messagebox.askyesno(
        title, f"Check {'the backup' if history_version is None else f'history version {history_version}'} "
        f"against the rotator at {host}:{port} and save its current "
        "configuration?\n\nThis check is read-only. Unsaved edits are not included. "
        "A separate confirmation is required to restore. Use only experimental file-config "
        "firmware on an isolated trusted network; device IDs are not authenticated.",
        parent=parent):
        return

    def run_phase(text, operation, done, write_phase):
        progress = tk.Toplevel(parent)
        progress.title(title)
        tk.Label(progress, text=text).pack(padx=24, pady=20)
        window_position.track_auxiliary_window(
            progress, "pyRFPowerMeter_rotator_restore_window.json", allow_close=False)
        results = queue.Queue()

        def worker():
            try:
                results.put((operation(), None))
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
                messagebox.showerror(
                    title, ("Restore outcome unknown: worker failed unexpectedly. " if write_phase else
                            "Preflight failed unexpectedly. ") +
                    "See the console; keep motor power disconnected and inspect before retrying.\n\n"
                    f"Candidate path: {candidate_path}\nBefore-image path: {before_path}\n"
                    "New files may be incomplete or unverified.",
                    parent=parent)
                return
            progress.destroy()
            if error is not None:
                messagebox.showerror(
                    title, f"{'Restore' if write_phase else 'Preflight'} failed: {error}\n\n"
                    "Keep motor power disconnected. If the outcome is unknown, inspect before retrying. "
                    f"\n\nCandidate path: {candidate_path}\nBefore-image path: {before_path}\n"
                    "New files may be incomplete or unverified.", parent=parent)
                return
            done(result)

        thread.start()
        progress.after(100, poll)

    def prepared(result):
        candidate, current = result
        selected = (f"history version {history_version}" if history_version is not None else
                    f"the selected backup from firmware {candidate['firmware']}")
        if not messagebox.askyesno(
            title, f"Rotator {current['hardware_id']} current settings saved to:\n{before_path}\n\n"
            f"Candidate saved at: {candidate_path}\n"
            f"Current bytes: {current['eeprom_hex']}\nSelected bytes: {candidate['eeprom_hex']}\n\n"
            f"Restore {selected} and reboot if changed?\n\n"
            "Disconnect motor power first. This experimental operation may require manual recovery "
            "if interrupted. UDP is unauthenticated: use an isolated trusted network. "
            "A timeout can leave the outcome unknown.",
            parent=parent):
            return

        def completed(actual):
            messagebox.showinfo(
                title, f"Rotator {actual['hardware_id']} reports active settings matching the selected backup.\n"
                f"Before-image: {before_path}\n\nDevice identity is not authenticated. Check configuration, "
                "limits and physical safety before reconnecting motor power.", parent=parent)

        run_phase("Restoring and verifying configuration...",
                  lambda: rotator_file_restore.restore(host, port, candidate_path, before_path, confirmed=True,
                                                       candidate_snapshot=candidate, before_snapshot=current,
                                                       history_version=history_version),
                  completed, True)

    def prepare():
        if history_version is not None:
            return rotator_file_restore.prepare_history(host, port, history_version, candidate_path, before_path)
        return rotator_file_restore.prepare(host, port, candidate_path, before_path)

    run_phase("Checking and saving current configuration...",
              prepare, prepared, False)
