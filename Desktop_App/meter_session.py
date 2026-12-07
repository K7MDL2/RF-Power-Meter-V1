"""Thread-safe, queue-based per-meter session and telemetry state (no module globals)."""

import queue
import socket
import threading
import time

import meter_protocol

LEGACY_METER_LISTEN_PORT = 7940

_legacy_lock = threading.Lock()
_legacy_sessions = set()
_external_legacy_receiver = False


def set_external_legacy_receiver(active):
    """Mark whether the main app's UDP_Meter thread owns legacy port 7940."""
    global _external_legacy_receiver
    with _legacy_lock:
        _external_legacy_receiver = bool(active)


def dispatch_legacy_packet(sender_ip, text):
    """Fan out a pre-3.0 UDP telemetry packet received on port 7940 to matching MeterSessions."""
    if not text:
        return
    with _legacy_lock:
        targets = list(_legacy_sessions)
    for session in targets:
        if not session.host:
            session.state.feed_text(text)
        elif session.host == sender_ip:
            session._legacy_peer = True
            session.state.feed_text(text, source_matched=True)


def _to_float(text, default=0.0):
    try:
        return float(text)
    except (TypeError, ValueError):
        return default


class MeterTelemetryState:
    """Thread-safe parsed state for a single wattmeter/band-decoder instance."""

    def __init__(self, meter_id="101"):
        self.meter_id = str(meter_id)
        self._lock = threading.Lock()
        self._decoder_cond = threading.Condition(self._lock)
        self.connected = False
        self.last_rx_time = 0.0

        # Msg 170 (power)
        self.band = ""
        self.fwd_dbm = 0.0
        self.ref_dbm = 0.0
        self.fwd_w = 0.0
        self.ref_w = 0.0
        self.swr = 0.0

        # Msg 171 (sensors)
        self.hv = 0.0
        self.v14 = 0.0
        self.curr = 0.0
        self.temp = 0.0

        # Msg 172 (decoder)
        self.decoder_seq = 0
        self.decoder = {
            "dis_otrsp": 0, "inp_mode": 0, "port_a_mode": 0, "port_b_mode": 0, "port_c_mode": 0,
            "inp_pattern": "0", "port_a_pattern": "0", "port_b_pattern": "0", "port_c_pattern": "0",
            "ptt_in_pol": 0, "ptt_out_pol": 0, "cw_key_pol": 0,
            "port_a_ptt": 0, "port_b_ptt": 0, "port_c_ptt": 0,
        }

        # Msg 173 (PTT)
        self.tx_active = False

        # Msg 161/162/163 (cal/command progress)
        self.cal_seq = 0
        self.last_cal = None
        self.protocol_monitor = meter_protocol.MeterProtocol()

    def feed_text(self, text, source_matched=False):
        if not text:
            return
        self.protocol_monitor.feed(text)
        for raw_line in text.replace("\r\n", "\n").replace("\r", "\n").split("\n"):
            line = raw_line.strip()
            if not line or line.startswith(">"):
                continue
            self._parse_line(line, source_matched=source_matched)

    def _parse_line(self, line, source_matched=False):
        fields = line.split(",")
        if len(fields) < 3:
            return
        if fields[0] != self.meter_id:
            if not (source_matched and fields[0].isdigit() and fields[1] in ("170", "171", "172", "173")):
                return
            if getattr(self, "_logged_id_mismatch", None) != fields[0]:
                self._logged_id_mismatch = fields[0]
                print(
                    f"MeterSession: profile meter_id={self.meter_id} received telemetry with "
                    f"meter_id={fields[0]} from target host; accepting."
                )
        msg_type = fields[1]
        now = time.monotonic()
        with self._lock:
            self.connected = True
            self.last_rx_time = now
            if msg_type == "170" and len(fields) >= 8:
                self.band = fields[2]
                self.fwd_dbm = _to_float(fields[3])
                self.ref_dbm = _to_float(fields[4])
                self.fwd_w = _to_float(fields[5])
                self.ref_w = _to_float(fields[6])
                self.swr = _to_float(fields[7])
            elif msg_type == "171" and len(fields) >= 6:
                self.hv = _to_float(fields[2])
                self.v14 = _to_float(fields[3])
                self.curr = _to_float(fields[4])
                self.temp = _to_float(fields[5])
            elif msg_type == "172" and len(fields) >= 17:
                try:
                    ints = [int(fields[i]) for i in (2, 3, 4, 5, 6, 11, 12, 13, 14, 15, 16)]
                except ValueError:
                    return
                self.decoder = {
                    "dis_otrsp": ints[0], "inp_mode": ints[1],
                    "port_a_mode": ints[2], "port_b_mode": ints[3], "port_c_mode": ints[4],
                    "inp_pattern": fields[7], "port_a_pattern": fields[8],
                    "port_b_pattern": fields[9], "port_c_pattern": fields[10],
                    "ptt_in_pol": ints[5], "ptt_out_pol": ints[6], "cw_key_pol": ints[7],
                    "port_a_ptt": ints[8], "port_b_ptt": ints[9], "port_c_ptt": ints[10],
                }
                self.decoder_seq += 1
                self._decoder_cond.notify_all()
            elif msg_type == "173" and len(fields) >= 4:
                self.tx_active = fields[3] == "1"
            elif msg_type in ("161", "162", "163"):
                self.cal_seq += 1
                self.last_cal = (msg_type, tuple(fields[2:]))

    def snapshot(self):
        with self._lock:
            return {
                "meter_id": self.meter_id,
                "connected": self.connected,
                "band": self.band,
                "fwd_dbm": self.fwd_dbm,
                "ref_dbm": self.ref_dbm,
                "fwd_w": self.fwd_w,
                "ref_w": self.ref_w,
                "swr": self.swr,
                "hv": self.hv,
                "v14": self.v14,
                "curr": self.curr,
                "temp": self.temp,
                "tx_active": self.tx_active,
                "decoder_seq": self.decoder_seq,
                "decoder": dict(self.decoder),
            }

    def wait_for_decoder_update(self, previous_seq, timeout=0.6):
        deadline = time.monotonic() + timeout
        with self._decoder_cond:
            while self.decoder_seq <= previous_seq:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return False
                self._decoder_cond.wait(remaining)
            return True


class MeterSession:
    """Isolated UDP worker for a single meter with FIFO command queue."""

    def __init__(self, host, port=7941, meter_id="101", profile_name="", hide_power_info=0):
        self.host = host
        self.port = int(port)
        self.meter_id = str(meter_id)
        self.profile_name = profile_name or f"Meter {self.meter_id}"
        self.hide_power_info = int(hide_power_info)
        self.state = MeterTelemetryState(self.meter_id)
        self._tx_queue = queue.Queue()
        self._stop_event = threading.Event()
        self._thread = None
        self._sock = None
        self._legacy_sock = None
        self._legacy_peer = False

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setblocking(False)
        self._sock.bind(("", 0))
        legacy_port = self.port - 1 if self.port > 1 else LEGACY_METER_LISTEN_PORT
        with _legacy_lock:
            _legacy_sessions.add(self)
            use_fallback_legacy = (not _external_legacy_receiver) or (legacy_port != LEGACY_METER_LISTEN_PORT)
        if use_fallback_legacy:
            try:
                ls = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                ls.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                ls.bind(("", legacy_port))
                ls.setblocking(False)
                self._legacy_sock = ls
            except OSError:
                self._legacy_sock = None
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self, timeout=0.5):
        self._stop_event.set()
        with _legacy_lock:
            _legacy_sessions.discard(self)
        if self._thread is not None:
            self._thread.join(timeout=timeout)
            self._thread = None
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
        if self._legacy_sock is not None:
            try:
                self._legacy_sock.close()
            except OSError:
                pass
            self._legacy_sock = None

    def send_command(self, cmd_code, cmd_data=""):
        payload = f"{self.meter_id},120,{cmd_code},{cmd_data},\n".encode("ascii")
        self._tx_queue.put(payload)

    def request_decoder_values(self, timeout=0.6, retries=3):
        for _ in range(retries):
            prev_seq = self.state.snapshot()["decoder_seq"]
            self.send_command("60", "")
            if self.state.wait_for_decoder_update(prev_seq, timeout=timeout):
                return True
        return False

    def _run(self):
        # Give pre-3.0 meters (which stream unsolicited to port-1) a brief window
        # before sending v3.0+ RFPM_SUBSCRIBE, avoiding unnecessary packets to legacy peers.
        next_keepalive = time.monotonic() + (0.8 if self._legacy_sock is not None else 0.0)
        subscribed = False
        while not self._stop_event.is_set():
            now = time.monotonic()
            if now >= next_keepalive and not self._legacy_peer:
                try:
                    msg = b"RFPM_KEEPALIVE" if subscribed else b"RFPM_SUBSCRIBE"
                    self._sock.sendto(msg, (self.host, self.port))
                    if not subscribed:
                        ver = f"{self.meter_id},120,{meter_protocol.VERSION_COMMAND},,\n".encode("ascii")
                        self._sock.sendto(ver, (self.host, self.port))
                        subscribed = True
                except OSError:
                    pass
                next_keepalive = now + 2.0

            # Drain TX queue FIFO
            while True:
                try:
                    payload = self._tx_queue.get_nowait()
                except queue.Empty:
                    break
                try:
                    self._sock.sendto(payload, (self.host, self.port))
                except OSError:
                    pass

            # Drain RX socket non-blocking
            for _ in range(32):
                try:
                    data, sender = self._sock.recvfrom(4096)
                except (BlockingIOError, socket.timeout):
                    break
                except OSError:
                    break
                text = data.decode("utf-8", errors="ignore")
                if text:
                    self.state.feed_text(text, source_matched=(not self.host or sender[0] == self.host))

            # Drain fallback legacy port 7940 socket (when main UDP_Meter is not running)
            if self._legacy_sock is not None:
                for _ in range(32):
                    try:
                        data, sender = self._legacy_sock.recvfrom(4096)
                    except (BlockingIOError, socket.timeout):
                        break
                    except OSError:
                        break
                    if self.host and sender[0] != self.host:
                        continue
                    text = data.decode("utf-8", errors="ignore")
                    if text:
                        self._legacy_peer = True
                        self.state.feed_text(text, source_matched=True)

            self._stop_event.wait(0.01)
