"""UDP client and GUI dialog for Teensy runtime feature flags, ports, and USB serial roles."""

import queue
import socket
import threading
import tkinter as tk
from tkinter import messagebox

import window_position


PROTOCOL = "RFPM_FEATURES_V1"

FEAT_WEB_ENABLE          = 1 << 0
FEAT_OTRSP_NET_ENABLE    = 1 << 1
FEAT_TCI_ENABLE          = 1 << 2
FEAT_SERIAL_PROTO_ENABLE = 1 << 3
FEAT_ROTCTLD_ENABLE      = 1 << 4
FEAT_BCD_PRIORITY        = 1 << 5
FEAT_PWD_CHANGED         = 1 << 6

DEFAULT_OTRSP_PORT = 12060
DEFAULT_ROTCTLD_PORT = 4533
DEFAULT_TCI_PORT = 50001


def parse_features_response(text):
    text = text.strip()
    if not text.startswith(f"{PROTOCOL},OK,"):
        raise ValueError(f"Unexpected features response: {text!r}")
    parts = text.split(",")
    if len(parts) < 8:
        raise ValueError(f"Incomplete features response: {text!r}")
    result = {"device": parts[2]}
    # Rejoin tail in case serials=... contains commas (semicolon-delimited in firmware)
    tail = ",".join(parts[3:])
    serials_marker = ",serials="
    if serials_marker in tail:
        kv_part, serials_raw = tail.split(serials_marker, 1)
    else:
        kv_part, serials_raw = tail, ""
    for item in kv_part.split(","):
        if "=" not in item:
            continue
        k, v = item.split("=", 1)
        if k == "flags":
            result["flags"] = int(v, 16)
        elif k in ("otrsp", "rotctld", "tci", "pwd_changed"):
            result[k] = int(v, 10)
        elif k == "web_user":
            result["web_user"] = v.strip()
    for req in ("flags", "otrsp", "rotctld", "tci"):
        if req not in result:
            raise ValueError(f"Missing {req} in features response")
    result.setdefault("pwd_changed", 1 if (result["flags"] & FEAT_PWD_CHANGED) else 0)
    result.setdefault("web_user", "")
    result["serials"] = [s.strip() for s in serials_raw.split(";") if s.strip()]
    return result


def _udp_exchange(host, port, payload, timeout=1.5):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((host, port))
        sock.settimeout(timeout)
        raw = payload.encode("ascii")
        for _ in range(3):
            sock.send(raw)
            try:
                resp = sock.recv(512)
            except socket.timeout:
                continue
            return parse_features_response(resp.decode("ascii", errors="replace"))
    raise TimeoutError(f"No {PROTOCOL} response from {host}:{port}")


def get_features(host, port):
    return _udp_exchange(host, port, f"{PROTOCOL},GET")


def set_features(host, port, flags, otrsp_port=DEFAULT_OTRSP_PORT,
                 rotctld_port=DEFAULT_ROTCTLD_PORT, tci_port=DEFAULT_TCI_PORT):
    for name, val in (("OTRSP port", otrsp_port), ("rotctld port", rotctld_port), ("TCI port", tci_port)):
        if not isinstance(val, int) or not (1024 <= val <= 65535):
            raise ValueError(f"{name} must be an integer between 1024 and 65535")
    cmd = f"{PROTOCOL},SET,flags={flags & 0xFFFF:04x},otrsp={otrsp_port},rotctld={rotctld_port},tci={tci_port}"
    return _udp_exchange(host, port, cmd)


def set_web_auth(host, port, username, password):
    user = (username or "").strip()
    pwd = password or ""
    if not (1 <= len(user) <= 23) or any(ord(c) < 0x21 or ord(c) > 0x7E or c in ":," for c in user):
        raise ValueError("Username must be 1-23 printable ASCII chars (no spaces, ':' or ',').")
    if not (6 <= len(pwd) <= 32) or any(ord(c) < 0x21 or ord(c) > 0x7E or c == "," for c in pwd):
        raise ValueError("Password must be 6-32 printable ASCII chars (no spaces or ',').")
    return _udp_exchange(host, port, f"{PROTOCOL},SET_AUTH,user={user},pass={pwd}")


def clear_web_auth(host, port):
    return _udp_exchange(host, port, f"{PROTOCOL},CLEAR_AUTH")


def reset_web_password(host, port):
    return clear_web_auth(host, port)


def prompt_set_web_auth(parent, device_label, current_user, on_submit):
    """Modal dialog to set or reset salted SHA-256 web login credentials."""
    dlg = tk.Toplevel(parent)
    dlg.title(f"Set Web UI Login ({device_label})")
    dlg.resizable(False, False)
    dlg.transient(parent)
    dlg.grab_set()
    u_var = tk.StringVar(value=current_user or "")
    p1_var = tk.StringVar()
    p2_var = tk.StringVar()
    body = tk.Frame(dlg, padx=14, pady=12)
    body.pack(fill=tk.BOTH)
    tk.Label(
        body,
        text=f"Set or reset the {device_label} Web UI login.\nStored on the Teensy as a salted SHA-256 hash.",
        justify=tk.LEFT,
        fg="gray30",
    ).grid(row=0, column=0, columnspan=2, sticky=tk.W, pady=(0, 8))
    tk.Label(body, text="Username (1-23 chars):").grid(row=1, column=0, sticky=tk.E, padx=(0, 6), pady=3)
    u_ent = tk.Entry(body, textvariable=u_var, width=26)
    u_ent.grid(row=1, column=1, sticky=tk.W, pady=3)
    tk.Label(body, text="Password (6-32 chars):").grid(row=2, column=0, sticky=tk.E, padx=(0, 6), pady=3)
    tk.Entry(body, textvariable=p1_var, show="*", width=26).grid(row=2, column=1, sticky=tk.W, pady=3)
    tk.Label(body, text="Confirm password:").grid(row=3, column=0, sticky=tk.E, padx=(0, 6), pady=3)
    tk.Entry(body, textvariable=p2_var, show="*", width=26).grid(row=3, column=1, sticky=tk.W, pady=3)

    def submit():
        u = u_var.get().strip()
        p1 = p1_var.get()
        p2 = p2_var.get()
        if p1 != p2:
            messagebox.showerror("Mismatch", "Passwords do not match.", parent=dlg)
            return
        if not (1 <= len(u) <= 23) or any(ord(c) < 0x21 or ord(c) > 0x7E or c in ":," for c in u):
            messagebox.showerror(
                "Invalid Username",
                "Username must be 1-23 printable ASCII chars (no spaces, ':' or ',').",
                parent=dlg,
            )
            return
        if not (6 <= len(p1) <= 32) or any(ord(c) < 0x21 or ord(c) > 0x7E or c == "," for c in p1):
            messagebox.showerror(
                "Invalid Password",
                "Password must be 6-32 printable ASCII chars (no spaces or ',').",
                parent=dlg,
            )
            return
        dlg.destroy()
        on_submit(u, p1)

    bfrm = tk.Frame(body)
    bfrm.grid(row=4, column=0, columnspan=2, pady=(10, 0), sticky=tk.E)
    tk.Button(bfrm, text="Save Login", width=12, command=submit).pack(side=tk.LEFT, padx=(0, 6))
    tk.Button(bfrm, text="Cancel", width=9, command=dlg.destroy).pack(side=tk.LEFT)
    u_ent.focus_set()


def open_meter_features_dialog(parent, host, port):
    """Open the Wattmeter Network, OTRSP, TCI & USB Serial Features dialog."""
    win = tk.Toplevel(parent)
    win.title(f"Wattmeter Network, OTRSP & Serial Features ({host}:{port})")
    win.geometry("660x450")
    win.resizable(False, False)

    state = {"busy": False, "last": None}
    var_otrsp = tk.IntVar(value=1)
    var_web = tk.IntVar(value=1)
    var_tci = tk.IntVar(value=0)
    var_bcd_pri = tk.IntVar(value=1)
    var_otrsp_port = tk.StringVar(value=str(DEFAULT_OTRSP_PORT))
    var_tci_port = tk.StringVar(value=str(DEFAULT_TCI_PORT))
    status_var = tk.StringVar(value=f"Loading features from {host}:{port}...")
    pwd_var = tk.StringVar(value="Web auth: --")
    serials_var = tk.StringVar(value="Waiting for device...")

    hdr = tk.Frame(win, padx=14, pady=8)
    hdr.pack(fill=tk.X)
    tk.Label(hdr, text=f"Wattmeter Features ({host}:{port})", font=("Helvetica", 12, "bold")).pack(anchor=tk.W)
    tk.Label(hdr, textvariable=status_var, fg="navy", anchor=tk.W).pack(fill=tk.X, pady=(3, 0))

    frm = tk.LabelFrame(win, text="Feature Enables & Ports", padx=12, pady=8)
    frm.pack(fill=tk.X, padx=14, pady=4)

    tk.Checkbutton(frm, text="N1MM+ Network OTRSP (TCP + UDP)", variable=var_otrsp).grid(row=0, column=0, sticky=tk.W, pady=3)
    tk.Label(frm, text="Port:").grid(row=0, column=1, sticky=tk.E, padx=(12, 4))
    tk.Entry(frm, textvariable=var_otrsp_port, width=8).grid(row=0, column=2, sticky=tk.W)

    tk.Checkbutton(frm, text="Web Monitor UI (HTTP Port 80)", variable=var_web).grid(row=1, column=0, sticky=tk.W, pady=3)
    tk.Label(frm, textvariable=pwd_var, fg="gray35").grid(row=1, column=1, columnspan=2, sticky=tk.W, padx=(12, 0))

    tk.Checkbutton(frm, text="TCI 2.0+ Interface (Reserved / Planned)", variable=var_tci).grid(row=2, column=0, sticky=tk.W, pady=3)
    tk.Label(frm, text="Port:").grid(row=2, column=1, sticky=tk.E, padx=(12, 4))
    tk.Entry(frm, textvariable=var_tci_port, width=8).grid(row=2, column=2, sticky=tk.W)

    tk.Checkbutton(frm, text="BCD Band Decoder Priority (BCD edge rules; last-one-wins when steady)",
                   variable=var_bcd_pri).grid(row=3, column=0, columnspan=3, sticky=tk.W, pady=(6, 2))

    ser_box = tk.LabelFrame(win, text="Teensy 4.1 USB Triple Serial Ports (Reported by Firmware)", padx=12, pady=8)
    ser_box.pack(fill=tk.BOTH, expand=True, padx=14, pady=6)
    tk.Label(ser_box, textvariable=serials_var, justify=tk.LEFT, anchor=tk.NW,
             font=("Courier", 9)).pack(fill=tk.BOTH, expand=True)

    btns = tk.Frame(win, padx=14, pady=10)
    btns.pack(fill=tk.X)
    reload_btn = tk.Button(btns, text="Reload", width=9)
    apply_btn = tk.Button(btns, text="Apply Features", width=14)
    set_auth_btn = tk.Button(btns, text="Set Web Login...", width=15)
    reset_pwd_btn = tk.Button(btns, text="Lock Web UI", width=12)
    close_btn = tk.Button(btns, text="Close", width=8, command=win.destroy)
    reload_btn.pack(side=tk.LEFT, padx=(0, 6))
    apply_btn.pack(side=tk.LEFT, padx=(0, 6))
    set_auth_btn.pack(side=tk.LEFT, padx=(0, 6))
    reset_pwd_btn.pack(side=tk.LEFT, padx=(0, 6))
    close_btn.pack(side=tk.RIGHT)

    def set_busy(flag, msg=None):
        state["busy"] = flag
        st = tk.DISABLED if flag else tk.NORMAL
        reload_btn.config(state=st)
        apply_btn.config(state=st)
        set_auth_btn.config(state=st)
        reset_pwd_btn.config(state=st)
        if msg is not None:
            status_var.set(msg)

    def populate(data):
        state["last"] = data
        fl = data["flags"]
        var_otrsp.set(1 if (fl & FEAT_OTRSP_NET_ENABLE) else 0)
        var_web.set(1 if (fl & FEAT_WEB_ENABLE) else 0)
        var_tci.set(1 if (fl & FEAT_TCI_ENABLE) else 0)
        var_bcd_pri.set(1 if (fl & FEAT_BCD_PRIORITY) else 0)
        var_otrsp_port.set(str(data["otrsp"]))
        var_tci_port.set(str(data["tci"]))
        if data.get("pwd_changed"):
            user = data.get("web_user") or "configured"
            pwd_var.set(f"Login set (user: {user})")
        else:
            pwd_var.set("LOCKED (set via 'Set Web Login...')")
        serials_var.set("\n".join(data["serials"]) if data["serials"] else "(none reported)")
        tci_note = "TCI: enabled (port {} - firmware stub)".format(data["tci"]) if (fl & FEAT_TCI_ENABLE) else "TCI: off"
        set_busy(False, f"Loaded from {host}:{port} | {tci_note}")

    def run_async(work, busy_msg):
        set_busy(True, busy_msg)
        q = queue.Queue()
        def worker():
            try:
                q.put((work(), None))
            except (OSError, ValueError) as err:
                q.put((None, err))
        threading.Thread(target=worker, daemon=True).start()
        def poll():
            if not win.winfo_exists():
                return
            try:
                res, err = q.get_nowait()
            except queue.Empty:
                win.after(60, poll)
                return
            if err is not None:
                set_busy(False, f"Error: {err}")
                messagebox.showerror("Meter Features", str(err), parent=win)
            else:
                populate(res)
        win.after(60, poll)

    def do_reload():
        if not state["busy"]:
            run_async(lambda: get_features(host, port), f"Reading features from {host}:{port}...")

    def do_apply():
        if state["busy"]:
            return
        try:
            op = int(var_otrsp_port.get().strip(), 10)
            tp = int(var_tci_port.get().strip(), 10)
        except ValueError:
            messagebox.showerror("Invalid Port", "Ports must be integers (1024-65535).", parent=win)
            return
        rp = state["last"]["rotctld"] if state["last"] else DEFAULT_ROTCTLD_PORT
        fl = 0
        if var_web.get():
            fl |= FEAT_WEB_ENABLE
        if var_otrsp.get():
            fl |= FEAT_OTRSP_NET_ENABLE
        if var_tci.get():
            fl |= FEAT_TCI_ENABLE
        if var_bcd_pri.get():
            fl |= FEAT_BCD_PRIORITY
        run_async(lambda: set_features(host, port, fl, op, rp, tp), "Applying features...")

    def do_set_auth():
        if state["busy"]:
            return
        cur_user = (state["last"].get("web_user") if state["last"] else "") or ""
        prompt_set_web_auth(
            win,
            "Wattmeter",
            cur_user,
            lambda u, p: run_async(
                lambda: set_web_auth(host, port, u, p),
                "Saving web login (salted SHA-256)...",
            ),
        )

    def do_reset_pwd():
        if state["busy"]:
            return
        if not messagebox.askyesno(
            "Lock Web UI",
            f"Clear saved web login on {host} and lock the Web UI (403 Forbidden) until 'Set Web Login...' is run?",
            parent=win,
        ):
            return
        run_async(lambda: clear_web_auth(host, port), "Clearing web login and locking Web UI...")

    reload_btn.config(command=do_reload)
    apply_btn.config(command=do_apply)
    set_auth_btn.config(command=do_set_auth)
    reset_pwd_btn.config(command=do_reset_pwd)
    window_position.track_auxiliary_window(win, "pyRFPowerMeter_meter_features_window.json")
    do_reload()
    return win
