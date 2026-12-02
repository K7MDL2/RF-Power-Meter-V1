"""Shared desktop controls for read-only EEPROM backups."""

import queue
import threading
import tkinter as tk
from tkinter import filedialog, messagebox
import window_position


def backup(parent, host, port, device, read_snapshot, write_backup):
    path = filedialog.asksaveasfilename(
        parent=parent, title=f"Save {device.lower()} EEPROM backup",
        defaultextension=".json", filetypes=[("JSON files", "*.json"), ("All files", "*")],
        confirmoverwrite=False,
    )
    if not path:
        return

    progress = tk.Toplevel(parent)
    progress.title(f"{device} backup")
    tk.Label(progress, text=f"Reading the {device.lower()} EEPROM...").pack(padx=24, pady=20)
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
                f"Saved EEPROM settings for {snapshot['hardware_id']} to:\n{path}",
                parent=parent,
            )

    thread.start()
    progress.after(100, poll)


def inspect(parent, device, read_backup, describe_backups):
    first_path = filedialog.askopenfilename(
        parent=parent, title=f"Open {device.lower()} EEPROM backup",
        filetypes=[("JSON files", "*.json"), ("All files", "*")],
    )
    if not first_path:
        return
    try:
        first = read_backup(first_path)
        second = None
        if messagebox.askyesno(f"{device} backup", "Compare with a second backup?", parent=parent):
            second_path = filedialog.askopenfilename(
                parent=parent, title=f"Open second {device.lower()} EEPROM backup",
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
    window.title(f"{device} EEPROM backup inspection")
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
