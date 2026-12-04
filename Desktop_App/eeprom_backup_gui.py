"""Shared desktop controls for read-only EEPROM backups."""

import queue
import threading
import tkinter as tk
from tkinter import filedialog, messagebox
import eeprom_restore
import legacy_meter_migration
import window_position


def backup(parent, host, port, device, read_snapshot, write_backup, *, medium="EEPROM"):
    path = filedialog.asksaveasfilename(
        parent=parent, title=f"Save {device.lower()} {medium} backup",
        defaultextension=".json", filetypes=[("JSON files", "*.json"), ("All files", "*")],
        confirmoverwrite=False,
    )
    if not path:
        return

    progress = tk.Toplevel(parent)
    progress.title(f"{device} backup")
    tk.Label(progress, text=f"Reading the {device.lower()} {medium}...").pack(padx=24, pady=20)
    window_position.track_auxiliary_window(
        progress, f"pyRFPowerMeter_{device.lower()}_backup_window.json", allow_close=False)
    results = queue.Queue()

    def worker():
        try:
            snapshot = read_snapshot(host, port)
            write_backup(path, snapshot)
            results.put((snapshot, None))
        except (OSError, ValueError) as error:
            results.put((None, error))

    thread = threading.Thread(target=worker, daemon=True)

    def poll():
        if thread.is_alive():
            progress.after(100, poll)
            return
        try:
            snapshot, error = results.get_nowait()
        except queue.Empty:
            progress.destroy()
            messagebox.showerror(f"{device} backup",
                                 "Backup failed unexpectedly; see the console for details.",
                                 parent=parent)
            return
        progress.destroy()
        if error is not None:
            messagebox.showerror(
                f"{device} backup",
                f"Backup failed: {error}\n\nAny new file may be incomplete or unverified. "
                "Choose a new filename if retrying.",
                parent=parent,
            )
        else:
            messagebox.showinfo(
                f"{device} backup",
                f"Saved {medium} settings for {snapshot['hardware_id']} to:\n{path}",
                parent=parent,
            )

    thread.start()
    progress.after(100, poll)


def inspect(parent, device, read_backup, describe_backups, *, medium="EEPROM"):
    first_path = filedialog.askopenfilename(
        parent=parent, title=f"Open {device.lower()} {medium} backup",
        filetypes=[("JSON files", "*.json"), ("All files", "*")],
    )
    if not first_path:
        return
    try:
        first = read_backup(first_path)
        second = None
        if messagebox.askyesno(f"{device} backup", "Compare with a second backup?", parent=parent):
            second_path = filedialog.askopenfilename(
                parent=parent, title=f"Open second {device.lower()} {medium} backup",
                filetypes=[("JSON files", "*.json"), ("All files", "*")],
            )
            if not second_path:
                return
            second = read_backup(second_path)
        description = describe_backups(first, second)
    except (OSError, ValueError) as error:
        messagebox.showerror(f"{device} backup", f"Cannot inspect backup: {error}", parent=parent)
        return

    window = tk.Toplevel(parent)
    window.title(f"{device} {medium} backup inspection")
    window.geometry("720x580")
    scrollbar = tk.Scrollbar(window)
    scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
    horizontal = tk.Scrollbar(window, orient=tk.HORIZONTAL)
    horizontal.pack(side=tk.BOTTOM, fill=tk.X)
    text = tk.Text(window, wrap=tk.NONE, yscrollcommand=scrollbar.set,
                   xscrollcommand=horizontal.set)
    scrollbar.config(command=text.yview)
    horizontal.config(command=text.xview)
    text.pack(fill=tk.BOTH, expand=True)
    text.insert("1.0", description)
    text.config(state=tk.DISABLED)
    window_position.track_auxiliary_window(
        window, f"pyRFPowerMeter_{device.lower()}_inspection_window.json")


def review_legacy_meter(parent):
    title = "Legacy meter settings review"
    legacy_path = filedialog.askopenfilename(
        parent=parent, title="Select partial legacy meter report",
        filetypes=[("JSON files", "*.json"), ("All files", "*")])
    if not legacy_path:
        return
    backup_path = filedialog.askopenfilename(
        parent=parent, title="Select current v3 meter EEPROM backup",
        filetypes=[("JSON files", "*.json"), ("All files", "*")])
    if not backup_path:
        return
    try:
        description = legacy_meter_migration.compare(legacy_path, backup_path)
    except (OSError, ValueError) as error:
        messagebox.showerror(title, f"Cannot review settings: {error}", parent=parent)
        return
    window = tk.Toplevel(parent)
    window.title(title)
    window.geometry("720x580")
    scrollbar = tk.Scrollbar(window)
    scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
    text = tk.Text(window, wrap=tk.WORD, yscrollcommand=scrollbar.set)
    scrollbar.config(command=text.yview)
    text.pack(fill=tk.BOTH, expand=True)
    text.insert("1.0", description)
    text.config(state=tk.DISABLED)
    window_position.track_auxiliary_window(window, "pyRFPowerMeter_legacy_review_window.json")


def preflight(parent, host, port, device):
    title = f"{device.capitalize()} restore preflight"
    candidate_path = filedialog.askopenfilename(
        parent=parent, title="Select backup to check",
        filetypes=[("JSON files", "*.json"), ("All files", "*")],
    )
    if not candidate_path:
        return
    before_path = filedialog.asksaveasfilename(
        parent=parent, title="Save a new backup of current EEPROM",
        defaultextension=".json", filetypes=[("JSON files", "*.json"), ("All files", "*")],
        confirmoverwrite=False,
    )
    if not before_path:
        return
    warning = (
        f"Check this backup against {device} at {host}:{port} and save its current EEPROM?\n\n"
        "This is read-only and does not restore anything. Unsaved edits are not included. "
        "Verify the target independently and use a trusted network."
    )
    if device == "meter":
        warning += (" The meter must have experimental snapshot firmware; older firmware "
                    "may redirect telemetry.")
    if not messagebox.askyesno(title, warning, parent=parent):
        return

    progress = tk.Toplevel(parent)
    progress.title(title)
    tk.Label(progress, text=f"Checking backup and reading {device} EEPROM...").pack(padx=24, pady=20)
    window_position.track_auxiliary_window(
        progress, f"pyRFPowerMeter_{device}_preflight_window.json", allow_close=False)
    results = queue.Queue()

    def worker():
        try:
            results.put((eeprom_restore.prepare_restore(
                device, host, port, candidate_path, before_path), None))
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
                title, "Preflight failed unexpectedly; see the debug log for details. "
                "Any new backup file may be incomplete or unverified.", parent=parent)
            return
        progress.destroy()
        if error is not None:
            messagebox.showerror(
                title, f"Preflight failed: {error}\n\nAny new backup file may be incomplete "
                "or unverified. Choose a new filename if retrying.", parent=parent)
            return
        candidate, current = result
        messagebox.showinfo(
            title, f"Matching hardware ID: {current['hardware_id']}\n"
            f"Backup firmware: {candidate['firmware']}\n"
            f"Target firmware: {current['firmware']}\n"
            f"Verified current EEPROM backup: {before_path}\n\n"
            "Read-only preflight only: no restore was performed or authorized. "
            "Recheck before any future restore. Hardware IDs are not authenticated; "
            "calibration, limits and physical safety were not checked.", parent=parent)

    thread.start()
    progress.after(100, poll)
