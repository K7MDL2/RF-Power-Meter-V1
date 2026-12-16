"""Unified station/meter profile management for pyRFPowerMeter."""

import json
import os
from pathlib import Path
import re
import tkinter as tk
from tkinter import filedialog, messagebox


MAX_PROFILE_NAME_LEN = 8

DEFAULT_PROFILE = {
    "profile_name": "K3 2M",
    "port": "UDP",
    "meter_id": "101",
    "meter_ip": "192.168.2.190",
    "meter_port": 7941,
    "hide_power_info": 1,
    "hide_titlebar": False,
    "wsjtx_port": 2239,
    "rotor_enable": True,
    "rotor_ip": "192.168.2.189",
    "rotor_port": 7946,
    "rotor_id": "100",
}

POWER_DISPLAY_MODES = (
    (0, "0 - Show All (Fwd, Ref, SWR)"),
    (1, "1 - Forward Power Only"),
    (2, "2 - Hide All Power"),
)


def valid_ipv4(text):
    parts = str(text).strip().split(".")
    if len(parts) != 4:
        return False
    return all(part.isdigit() and 0 <= int(part) <= 255 for part in parts)


def profiles_dir(app_dir):
    return os.path.join(app_dir, "profiles")


def slugify_name(name):
    slug = re.sub(r"[^a-zA-Z0-9_-]+", "_", str(name).strip()).strip("_").lower()
    return slug or "default"


def profile_window_position_path(app_dir, profile_path):
    if not profile_path:
        return os.path.join(app_dir, "pyRFPowerMeter_window.json")
    stem = Path(profile_path).stem
    if stem == "pyRFPowerMeter_config":
        return os.path.join(app_dir, "pyRFPowerMeter_window.json")
    return os.path.join(app_dir, f"pyRFPowerMeter_window_{slugify_name(stem)}.json")


def normalize_profile(raw, defaults=None):
    base = dict(DEFAULT_PROFILE if defaults is None else defaults)
    if not isinstance(raw, dict):
        raise ValueError("Profile must be a JSON object")

    profile = dict(base)
    name = raw.get("profile_name", raw.get("rig_name", profile["profile_name"]))
    if isinstance(name, str) and name.strip():
        profile["profile_name"] = name.strip()[:MAX_PROFILE_NAME_LEN]

    port = raw.get("port", profile["port"])
    if isinstance(port, str) and port.strip():
        profile["port"] = port.strip()

    meter_id = str(raw.get("meter_id", profile["meter_id"])).strip()
    if not (meter_id.isdigit() and 100 <= int(meter_id) < 120):
        raise ValueError("Meter ID must be between 100 and 119")
    profile["meter_id"] = meter_id

    meter_ip = str(raw.get("meter_ip", profile["meter_ip"])).strip()
    if meter_ip:
        if not valid_ipv4(meter_ip):
            raise ValueError(f"Invalid meter IPv4 address: {meter_ip}")
        profile["meter_ip"] = meter_ip

    for port_key, label in (("meter_port", "Meter UDP port"),
                            ("wsjtx_port", "WSJT-X UDP port"),
                            ("rotor_port", "Rotator UDP port")):
        val = raw.get(port_key, profile[port_key])
        if isinstance(val, bool):
            raise ValueError(f"{label} must be an integer")
        try:
            num = int(str(val).strip(), 10)
        except ValueError as error:
            raise ValueError(f"{label} must be an integer") from error
        if not 1 <= num <= 65535:
            raise ValueError(f"{label} must be between 1 and 65535")
        profile[port_key] = num

    hpi = raw.get("hide_power_info", profile["hide_power_info"])
    if isinstance(hpi, bool):
        raise ValueError("Power display mode must be 0, 1, or 2")
    try:
        hpi_int = int(str(hpi).strip(), 10)
    except ValueError as error:
        raise ValueError("Power display mode must be 0, 1, or 2") from error
    if hpi_int not in (0, 1, 2):
        raise ValueError("Power display mode must be 0, 1, or 2")
    profile["hide_power_info"] = hpi_int

    profile["hide_titlebar"] = bool(raw.get("hide_titlebar", profile["hide_titlebar"]))
    profile["rotor_enable"] = bool(raw.get("rotor_enable", profile["rotor_enable"]))

    rotor_ip = str(raw.get("rotor_ip", profile["rotor_ip"])).strip()
    if not valid_ipv4(rotor_ip):
        raise ValueError(f"Invalid rotator IPv4 address: {rotor_ip}")
    profile["rotor_ip"] = rotor_ip

    rotor_id = str(raw.get("rotor_id", profile["rotor_id"])).strip()
    if not (rotor_id.isdigit() and 100 <= int(rotor_id) < 120):
        raise ValueError("Rotator ID must be between 100 and 119")
    profile["rotor_id"] = rotor_id

    return profile


def startup_profile(raw, defaults, port, meter_id, meter_ip):
    profile = dict(raw)
    if not profile.get("profile_name") and not profile.get("rig_name"):
        profile["profile_name"] = f"Mtr {meter_id}"
    profile.update(port=port, meter_id=meter_id)
    if meter_ip:
        profile["meter_ip"] = meter_ip
    return normalize_profile(profile, defaults=defaults)


def load_profile(path, defaults=None):
    with open(path, "r", encoding="utf-8") as stream:
        raw = json.load(stream)
    return normalize_profile(raw, defaults=defaults)


def save_profile(path, profile):
    normalized = normalize_profile(profile)
    parent = os.path.dirname(os.path.abspath(path))
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as stream:
        json.dump(normalized, stream, indent=2)
        stream.write("\n")
    return normalized


SAMPLE_PROFILES = {
    "cabinet_188.json": {
        "profile_name": "Cabinet",
        "port": "UDP",
        "meter_id": "100",
        "meter_ip": "192.168.2.188",
        "meter_port": 7941,
        "hide_power_info": 2,
        "hide_titlebar": False,
        "wsjtx_port": 2238,
        "rotor_enable": False,
        "rotor_ip": "192.168.2.189",
        "rotor_port": 7946,
        "rotor_id": "100",
    },
    "k3_2m_190.json": {
        "profile_name": "K3 2M",
        "port": "UDP",
        "meter_id": "101",
        "meter_ip": "192.168.2.190",
        "meter_port": 7941,
        "hide_power_info": 1,
        "hide_titlebar": False,
        "wsjtx_port": 2239,
        "rotor_enable": True,
        "rotor_ip": "192.168.2.189",
        "rotor_port": 7946,
        "rotor_id": "100",
    },
}


def ensure_sample_profiles(app_dir):
    folder = profiles_dir(app_dir)
    if os.path.isdir(folder) and list_profiles(app_dir):
        return
    try:
        os.makedirs(folder, exist_ok=True)
        for filename, data in SAMPLE_PROFILES.items():
            target = os.path.join(folder, filename)
            if not os.path.exists(target):
                save_profile(target, data)
    except OSError as error:
        print(f"Could not initialize sample profiles in {folder}: {error}")


def list_profiles(app_dir):
    folder = profiles_dir(app_dir)
    if not os.path.isdir(folder):
        return []
    found = []
    for entry in sorted(os.listdir(folder)):
        if entry.lower().endswith(".json"):
            full = os.path.join(folder, entry)
            if os.path.isfile(full):
                found.append(full)
    return found


def resolve_profile_path(spec, app_dir):
    if not spec:
        return None
    if os.path.isfile(spec):
        return os.path.abspath(spec)
    candidates = [
        os.path.join(app_dir, spec),
        os.path.join(app_dir, f"{spec}.json"),
        os.path.join(profiles_dir(app_dir), spec),
        os.path.join(profiles_dir(app_dir), f"{spec}.json"),
    ]
    for candidate in candidates:
        if os.path.isfile(candidate):
            return os.path.abspath(candidate)
    raise FileNotFoundError(f"Profile not found: {spec}")


def parse_cli_args(argv, app_dir):
    """Parse --profile <name|path> while preserving legacy positional args:
    [port] [meter_id] [HIDE].
    """
    profile_path = None
    positional = []
    i = 1
    while i < len(argv):
        arg = argv[i]
        if arg == "--profile":
            if i + 1 >= len(argv):
                raise ValueError("--profile requires a profile name or JSON path")
            profile_path = resolve_profile_path(argv[i + 1], app_dir)
            i += 2
        elif arg.startswith("--profile="):
            profile_path = resolve_profile_path(arg.split("=", 1)[1], app_dir)
            i += 1
        else:
            positional.append(arg)
            i += 1

    port_override = None
    meter_id_override = None
    hide_override = None
    for idx, arg in enumerate(positional):
        if arg.upper() == "HIDE":
            hide_override = True
        elif idx == 0:
            port_override = arg
        elif idx == 1 and arg.isdigit() and 100 <= int(arg) < 120:
            meter_id_override = arg

    return {
        "profile_path": profile_path,
        "port": port_override,
        "meter_id": meter_id_override,
        "hide_titlebar": hide_override,
    }


def open_profile_manager(parent, app_dir, active_profile_path, active_profile, on_apply=None):
    window = tk.Toplevel(parent)
    window.title("Station & Meter Profiles")
    window.geometry("680x500")
    window.resizable(False, False)

    selected_path = [active_profile_path or os.path.join(profiles_dir(app_dir), "k3_2m_190.json")]

    left = tk.Frame(window, padx=10, pady=10)
    left.pack(side=tk.LEFT, fill=tk.Y)
    tk.Label(left, text="Saved Profiles", font=("Helvetica", 11, "bold")).pack(anchor=tk.W)
    listbox = tk.Listbox(left, width=24, height=18)
    listbox.pack(fill=tk.Y, expand=True, pady=(4, 6))
    profile_paths = []

    right = tk.Frame(window, padx=10, pady=10)
    right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

    vars_map = {
        "profile_name": tk.StringVar(),
        "port": tk.StringVar(),
        "meter_id": tk.StringVar(),
        "meter_ip": tk.StringVar(),
        "meter_port": tk.StringVar(),
        "hide_power_info": tk.IntVar(value=1),
        "hide_titlebar": tk.BooleanVar(value=False),
        "wsjtx_port": tk.StringVar(),
        "rotor_enable": tk.BooleanVar(value=True),
        "rotor_ip": tk.StringVar(),
        "rotor_port": tk.StringVar(),
        "rotor_id": tk.StringVar(),
    }

    vcmd_name = (window.register(lambda proposed: len(proposed) <= MAX_PROFILE_NAME_LEN), "%P")

    rows = (
        (f"Profile / Rig Name (max {MAX_PROFILE_NAME_LEN}):", "profile_name", 12),
        ("Port (UDP/COM/tty):", "port", 16),
        ("Meter ID (100-119):", "meter_id", 8),
        ("Meter IP:", "meter_ip", 16),
        ("Meter UDP Port:", "meter_port", 8),
        ("WSJT-X UDP Port:", "wsjtx_port", 8),
        ("Rotator IP:", "rotor_ip", 16),
        ("Rotator UDP Port:", "rotor_port", 8),
        ("Rotator ID (100-119):", "rotor_id", 8),
    )
    row_idx = 0
    for label, key, width in rows:
        tk.Label(right, text=label, anchor=tk.E, width=24).grid(
            row=row_idx, column=0, padx=(0, 8), pady=3, sticky=tk.E)
        entry_kwargs = {"textvariable": vars_map[key], "width": width}
        if key == "profile_name":
            entry_kwargs["validate"] = "key"
            entry_kwargs["validatecommand"] = vcmd_name
        tk.Entry(right, **entry_kwargs).grid(
            row=row_idx, column=1, pady=3, sticky=tk.W)
        row_idx += 1

    tk.Label(right, text="Power Display:", anchor=tk.E, width=20).grid(
        row=row_idx, column=0, padx=(0, 8), pady=3, sticky=tk.E)
    pframe = tk.Frame(right)
    pframe.grid(row=row_idx, column=1, sticky=tk.W)
    for val, text in POWER_DISPLAY_MODES:
        tk.Radiobutton(pframe, text=text, variable=vars_map["hide_power_info"], value=val).pack(anchor=tk.W)
    row_idx += 1

    tk.Checkbutton(right, text="Hide Titlebar (compact mode)",
                   variable=vars_map["hide_titlebar"]).grid(row=row_idx, column=1, sticky=tk.W, pady=2)
    row_idx += 1
    tk.Checkbutton(right, text="Enable Rotator Control (1 rotator per app)",
                   variable=vars_map["rotor_enable"]).grid(row=row_idx, column=1, sticky=tk.W, pady=2)
    row_idx += 1

    path_var = tk.StringVar(value=selected_path[0])
    tk.Label(right, textvariable=path_var, fg="gray35", wraplength=380, justify=tk.LEFT).grid(
        row=row_idx, column=0, columnspan=2, sticky=tk.W, pady=(6, 4))
    row_idx += 1

    def load_into_form(profile, path):
        selected_path[0] = path
        path_var.set(path)
        for key, var in vars_map.items():
            var.set(profile[key])

    def read_from_form():
        raw = {key: var.get() for key, var in vars_map.items()}
        return normalize_profile(raw)

    def refresh_list():
        listbox.delete(0, tk.END)
        profile_paths[:] = list_profiles(app_dir)
        for p in profile_paths:
            listbox.insert(tk.END, Path(p).stem)

    def on_select(_event=None):
        sel = listbox.curselection()
        if not sel:
            return
        path = profile_paths[sel[0]]
        try:
            load_into_form(load_profile(path), path)
        except (OSError, ValueError) as error:
            messagebox.showerror("Profile error", str(error), parent=window)

    def do_save_as():
        try:
            prof = read_from_form()
        except ValueError as error:
            messagebox.showerror("Invalid profile", str(error), parent=window)
            return
        os.makedirs(profiles_dir(app_dir), exist_ok=True)
        path = filedialog.asksaveasfilename(
            parent=window, initialdir=profiles_dir(app_dir),
            initialfile=f"{slugify_name(prof['profile_name'])}.json",
            defaultextension=".json", filetypes=[("JSON files", "*.json")],
        )
        if not path:
            return
        save_profile(path, prof)
        load_into_form(prof, path)
        refresh_list()
        messagebox.showinfo("Profile saved", f"Saved profile to:\n{path}", parent=window)

    def do_save():
        try:
            prof = read_from_form()
        except ValueError as error:
            messagebox.showerror("Invalid profile", str(error), parent=window)
            return
        save_profile(selected_path[0], prof)
        refresh_list()
        messagebox.showinfo("Profile saved", f"Saved profile to:\n{selected_path[0]}", parent=window)

    def do_apply():
        try:
            prof = read_from_form()
        except ValueError as error:
            messagebox.showerror("Invalid profile", str(error), parent=window)
            return
        save_profile(selected_path[0], prof)
        refresh_list()
        if callable(on_apply):
            on_apply(prof, selected_path[0])
        window.destroy()

    def do_copy_shortcut():
        stem = Path(selected_path[0]).stem
        cmd = f'pyRFPowerMeter.pyw --profile {stem}'
        window.clipboard_clear()
        window.clipboard_append(cmd)
        messagebox.showinfo("Shortcut command copied",
                            f"Copied to clipboard:\n{cmd}", parent=window)

    listbox.bind("<<ListboxSelect>>", on_select)
    tk.Button(left, text="New / Save As...", command=do_save_as).pack(fill=tk.X, pady=2)
    tk.Button(left, text="Copy Shortcut Cmd", command=do_copy_shortcut).pack(fill=tk.X, pady=2)

    btns = tk.Frame(right)
    btns.grid(row=row_idx, column=0, columnspan=2, sticky=tk.W, pady=(6, 0))
    tk.Button(btns, text="Save", width=10, command=do_save).pack(side=tk.LEFT, padx=(0, 6))
    tk.Button(btns, text="Apply Now", width=12, command=do_apply).pack(side=tk.LEFT, padx=(0, 6))
    tk.Button(btns, text="Close", width=10, command=window.destroy).pack(side=tk.LEFT)

    refresh_list()
    load_into_form(normalize_profile(active_profile), selected_path[0])
    return window
