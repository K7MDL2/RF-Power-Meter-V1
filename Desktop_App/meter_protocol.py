"""Meter protocol identification and best-effort legacy report capture."""

import math
import re
import threading

PROTOCOL_VERSION = 1
VERSION_COMMAND = "51"
VERSION_MESSAGE = "175"
LEGACY_ROWS = 21
MAX_BUFFER = 16384


class MeterProtocol:
    def __init__(self):
        self.lock = threading.Lock()
        self.capture_generation = 0
        self.reset("")

    def reset(self, meter_id):
        with self.lock:
            self.capture_generation += 1
            self.meter_id = meter_id
            self.buffer = ""
            self.state = "unknown"
            self.firmware = ""
            self.protocol = None
            self.seen = False
            self.capture = None
            self.capture_error = None

    def feed(self, text):
        with self.lock:
            self.buffer += text
            while "\n" in self.buffer:
                line, self.buffer = self.buffer.split("\n", 1)
                self._line(line.rstrip("\r"))
            if len(self.buffer) > MAX_BUFFER:
                self.buffer = ""
                self.state = "invalid"
                if self.capture is not None:
                    self.capture_error = "Incoming serial data exceeded the capture buffer"

    def _line(self, line):
        if len(line) > MAX_BUFFER:
            self.state = "invalid"
            if self.capture is not None:
                self.capture_error = "Incoming serial data exceeded the capture buffer"
            return
        fields = line.split(",")
        if len(fields) < 3 or fields[0] != self.meter_id:
            return
        message = fields[1]
        if message in ("150", "170", "171", "172", VERSION_MESSAGE):
            self.seen = True
        if message == VERSION_MESSAGE:
            if (len(fields) != 4 or not re.fullmatch(r"[0-9]{1,5}", fields[2]) or
                    not re.fullmatch(r"[0-9]+(?:\.[0-9]+){2}(?:[-+][A-Za-z0-9._-]+)?", fields[3])):
                self.state = "invalid"
                if self.capture is not None:
                    self.capture_error = "Invalid meter protocol response during legacy capture"
                return
            self.protocol = int(fields[2])
            self.firmware = fields[3]
            self.state = "compatible" if self.protocol == PROTOCOL_VERSION else "mismatch"
            if self.capture is not None:
                self.capture_error = "Meter identified itself during legacy capture; retry after checking its version"
        if self.capture is None or self.capture_error is not None:
            return
        if message == "150":
            if (len(fields) == 4 and fields[2] == "ERROR" and
                    re.fullmatch(r"[0-9]{1,2}", fields[3]) and int(fields[3]) < LEGACY_ROWS):
                self.capture_error = f"Meter rejected calibration table row {fields[3]}"
                return
            if len(fields) != 9 or not fields[2]:
                self.capture_error = "Malformed calibration table row"
                return
            try:
                values = [float(value) for value in fields[3:]]
            except ValueError:
                self.capture_error = "Invalid calibration table value"
                return
            if not all(math.isfinite(value) for value in values):
                self.capture_error = "Non-finite calibration table value"
                return
            self.capture["calibration_rows"].append(fields[2:])
            if len(self.capture["calibration_rows"]) > LEGACY_ROWS:
                self.capture_error = "Too many calibration table rows"
        elif message == "172":
            if len(self.capture["calibration_rows"]) != LEGACY_ROWS:
                self.capture_error = "Decoder report arrived before the complete calibration table"
                return
            if len(fields) != 17 or any(not re.fullmatch(r"[0-9]{1,3}", value) or int(value) > 255
                                        for value in fields[2:]):
                self.capture_error = "Malformed band decoder report"
                return
            if self.capture["decoder_report"] is not None:
                self.capture_error = "Multiple decoder reports received during capture"
                return
            self.capture["decoder_report"] = fields[2:]

    def status(self):
        with self.lock:
            return self.state, self.protocol, self.firmware, self.seen

    def begin_capture(self):
        with self.lock:
            if self.state != "unknown" or not self.seen or self.capture is not None:
                return False
            self.capture_generation += 1
            self.capture = {"calibration_rows": [], "decoder_report": None}
            self.capture_error = None
            return True

    def capture_result(self):
        with self.lock:
            if self.capture_error:
                raise ValueError(self.capture_error)
            if self.capture is None:
                raise ValueError("No legacy capture is active")
            if (len(self.capture["calibration_rows"]) != LEGACY_ROWS or
                    self.capture["decoder_report"] is None):
                return None
            return {"calibration_rows": [row[:] for row in self.capture["calibration_rows"]],
                    "decoder_report": self.capture["decoder_report"][:]}

    def end_capture(self):
        with self.lock:
            self.capture = None
            self.capture_error = None

    def is_capturing(self):
        with self.lock:
            return self.capture is not None

    def capture_token(self):
        with self.lock:
            return self.capture_generation

    def capture_is_active(self, token):
        with self.lock:
            return (self.capture is not None and self.capture_error is None and
                    self.capture_generation == token)

    def fail_capture(self, message):
        with self.lock:
            if self.capture is not None:
                self.capture_error = message
