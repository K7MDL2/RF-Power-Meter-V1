"""GUI editor for reading and updating Teensy rotator calibration and limit settings."""

from pathlib import Path
import queue
import struct
import tempfile
import threading
import tkinter as tk
from tkinter import messagebox

import eeprom_restore
import rotator_backup
import rotator_file_restore
import window_position


FIELDS = (
    ("adc_low", "ADC low counts", 0, 1023, "0-1023 counts (full CCW)"),
    ("adc_high", "ADC high counts", 0, 1023, "0-1023 counts (full CW)"),
    ("cw_limit", "CW limit", 0, 360, "0-360 deg"),
    ("ccw_limit", "CCW limit", 0, 360, "0-360 deg"),
    ("start_pos", "Start position", 0, 360, "0-360 deg (0/1=N center, 180=S)"),
    ("stall_dist", "Stall distance", 0, 255, "deg required within timeout"),
    ("stall_timeout", "Stall timeout", 0, 65535, "ms"),
    ("stop_band", "Stop band", 0, 255, "deg"),
    ("offset", "Azimuth offset", -360, 360, "-360 to 360 deg"),
)
STRUCT_FORMAT = "<5HBHBh"


def decode_fields(image_hex):
    image = bytes.fromhex(image_hex)
    if len(image) != rotator_backup.IMAGE_SIZE or image[0] != ord("G"):
        raise ValueError("Invalid or uninitialized rotator configuration image")
    values = struct.unpack_from(STRUCT_FORMAT, image, 2)
    return {field[0]: value for field, value in zip(FIELDS, values)}


def encode_fields(base_image_hex, values):
    base = bytearray.fromhex(base_image_hex)
    if len(base) != rotator_backup.IMAGE_SIZE or base[0] != ord("G"):
        raise ValueError("Invalid base rotator configuration image")
    parsed = []
    for key, label, low, high, _ in FIELDS:
        raw = values[key]
        if isinstance(raw, bool):
            raise ValueError(f"{label} must be an integer")
        try:
            num = int(str(raw).strip(), 10)
        except ValueError as error:
            raise ValueError(f"{label} must be an integer") from error
        if not low <= num <= high:
            raise ValueError(f"{label} must be between {low} and {high}")
        parsed.append(num)
    if parsed[0] == parsed[1]:
        raise ValueError("ADC low counts and ADC high counts must be different")
    struct.pack_into(STRUCT_FORMAT, base, 2, *parsed)
    image = bytes(base)
    eeprom_restore.validate_candidate_image("rotator", image)
    return image.hex()


def open_editor(parent, host, port, current_az_fn=None):
    window = tk.Toplevel(parent)
    window.title("Remote Rotator Configuration Editor")
    window.geometry("580x500")
    window.resizable(False, False)

    state = {"snapshot": None, "busy": False}
    entries = {}

    header = tk.Frame(window, padx=14, pady=10)
    header.pack(fill=tk.X)
    az_text = current_az_fn() if callable(current_az_fn) else "--"
    az_label = tk.Label(header, text=f"Current AZ: {az_text}   ({host}:{port})",
                        font=("Helvetica", 12, "bold"))
    az_label.pack(anchor=tk.W)
    status_var = tk.StringVar(value="Loading configuration from rotator...")
    tk.Label(header, textvariable=status_var, fg="navy", anchor=tk.W).pack(fill=tk.X, pady=(4, 0))

    form = tk.Frame(window, padx=14, pady=6)
    form.pack(fill=tk.BOTH, expand=True)
    for row, (key, label, _, _, hint) in enumerate(FIELDS):
        tk.Label(form, text=f"{label}:", anchor=tk.E, width=18).grid(
            row=row, column=0, padx=(0, 8), pady=4, sticky=tk.E)
        var = tk.StringVar(value="")
        entry = tk.Entry(form, textvariable=var, width=12)
        entry.grid(row=row, column=1, pady=4, sticky=tk.W)
        tk.Label(form, text=hint, fg="gray35", anchor=tk.W).grid(
            row=row, column=2, padx=(10, 0), pady=4, sticky=tk.W)
        entries[key] = var

    buttons = tk.Frame(window, padx=14, pady=12)
    buttons.pack(fill=tk.X)
    reload_btn = tk.Button(buttons, text="Reload from Rotator", width=18)
    save_btn = tk.Button(buttons, text="Save to Rotator", width=18)
    close_btn = tk.Button(buttons, text="Close", width=10, command=window.destroy)
    reload_btn.pack(side=tk.LEFT, padx=(0, 8))
    save_btn.pack(side=tk.LEFT, padx=(0, 8))
    close_btn.pack(side=tk.RIGHT)

    def set_busy(flag, message=None):
        state["busy"] = flag
        btn_state = tk.DISABLED if flag else tk.NORMAL
        reload_btn.config(state=btn_state)
        save_btn.config(state=btn_state if state["snapshot"] is not None else tk.DISABLED)
        if message is not None:
            status_var.set(message)

    def populate(snapshot):
        state["snapshot"] = snapshot
        decoded = decode_fields(snapshot["eeprom_hex"])
        for key, value in decoded.items():
            entries[key].set(str(value))
        if callable(current_az_fn):
            az_label.config(text=f"Current AZ: {current_az_fn()}   ({host}:{port})")
        set_busy(False, f"Loaded {snapshot['hardware_id']} (firmware {snapshot['firmware']})")

    def run_async(work, on_success, on_error, busy_message):
        set_busy(True, busy_message)
        results = queue.Queue()

        def worker():
            try:
                results.put((work(), None))
            except (OSError, ValueError) as error:
                results.put((None, error))

        thread = threading.Thread(target=worker, daemon=True)

        def poll():
            if not window.winfo_exists():
                return
            if thread.is_alive():
                window.after(100, poll)
                return
            try:
                result, error = results.get_nowait()
            except queue.Empty:
                set_busy(False, "Operation failed unexpectedly.")
                messagebox.showerror("Rotator configuration", "Operation failed unexpectedly.", parent=window)
                return
            if error is not None:
                on_error(error)
            else:
                on_success(result)

        thread.start()
        window.after(100, poll)

    def do_reload():
        if state["busy"]:
            return
        run_async(
            lambda: rotator_backup.read_ready_rotator(host, port),
            populate,
            lambda error: (
                set_busy(False, f"Load failed: {error}"),
                messagebox.showerror(
                    "Rotator configuration",
                    f"Could not read rotator configuration from {host}:{port}:\n{error}",
                    parent=window,
                ),
            ),
            f"Reading configuration from {host}:{port}...",
        )

    def do_save():
        if state["busy"] or state["snapshot"] is None:
            return
        before = state["snapshot"]
        try:
            old_values = decode_fields(before["eeprom_hex"])
            raw_values = {key: var.get() for key, var in entries.items()}
            new_hex = encode_fields(before["eeprom_hex"], raw_values)
            new_values = decode_fields(new_hex)
        except ValueError as error:
            messagebox.showerror("Invalid rotator setting", str(error), parent=window)
            return

        if new_hex == before["eeprom_hex"]:
            status_var.set("No settings changed.")
            messagebox.showinfo("Rotator configuration", "No settings changed; nothing written.",
                                parent=window)
            return

        diff_lines = [
            f"  {label}: {old_values[key]} -> {new_values[key]}"
            for key, label, _, _, _ in FIELDS
            if old_values[key] != new_values[key]
        ]
        if not messagebox.askyesno(
            "Save rotator configuration",
            f"Save these changes to rotator {before['hardware_id']} at {host}:{port}?\n\n"
            + "\n".join(diff_lines)
            + "\n\nThe rotator will save to file 0 (retaining previous history) and reboot.\n"
            "Disconnect motor power first. Use on an isolated trusted network.",
            parent=window,
        ):
            return

        candidate = dict(before, eeprom_hex=new_hex)

        def save_work():
            with tempfile.TemporaryDirectory() as folder:
                cand_path = Path(folder) / "candidate.json"
                before_path = Path(folder) / "before.json"
                rotator_backup.write_backup(cand_path, candidate)
                rotator_backup.write_backup(before_path, before)
                return rotator_file_restore.restore(
                    host, port, cand_path, before_path, confirmed=True,
                    candidate_snapshot=candidate, before_snapshot=before,
                )

        def save_ok(actual):
            populate(actual)
            messagebox.showinfo(
                "Rotator configuration saved",
                f"Rotator {actual['hardware_id']} rebooted and verified the new configuration.",
                parent=window,
            )

        def save_err(error):
            set_busy(False, f"Save failed: {error}")
            messagebox.showerror(
                "Rotator configuration save failed",
                f"Save failed: {error}\n\nKeep motor power disconnected and reload/inspect "
                "before retrying.",
                parent=window,
            )

        run_async(save_work, save_ok, save_err, "Saving configuration and waiting for reboot...")

    reload_btn.config(command=do_reload)
    save_btn.config(command=do_save)
    window_position.track_auxiliary_window(window, "pyRFPowerMeter_rotator_config_window.json")
    do_reload()
    return window
