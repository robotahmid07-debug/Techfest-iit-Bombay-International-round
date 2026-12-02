"""
serial_link.py - robust UART link between the Pi and the Arduino Nano.

- Background reader thread parses TEL telemetry into the latest Sectors + status.
- Sends D (drive), S (steer), H (heartbeat), E/R (estop/rearm) commands.
- Auto-reconnect if the USB serial drops.
- Thread-safe snapshot of the latest telemetry for the navigator.
"""

from __future__ import annotations
import threading
import time
from dataclasses import dataclass, field

try:
    import serial  # pyserial
except ImportError:  # allow import on a dev machine without pyserial
    serial = None


@dataclass
class Telemetry:
    t_ms: int = 0
    left: float = 999.0
    front: float = 999.0
    right: float = 999.0
    drive: int = 0
    steer: int = 0
    estop: bool = False
    armed: bool = False
    stamp: float = field(default_factory=time.time)


class SerialLink:
    def __init__(self, cfg: dict):
        s = cfg["serial"]
        self.port = s["port"]
        self.baud = s["baud"]
        self.read_timeout = s["read_timeout_s"]
        self.hb_period = 1.0 / max(1, s["heartbeat_hz"])
        self._ser = None
        self._lock = threading.Lock()
        self._tel = Telemetry()
        self._run = False
        self._reader = None
        self._last_hb = 0.0

    # ---- connection ------------------------------------------------------- #
    def open(self):
        if serial is None:
            raise RuntimeError("pyserial not installed (pip install pyserial)")
        self._ser = serial.Serial(self.port, self.baud, timeout=self.read_timeout)
        time.sleep(2.0)  # let the Nano reset after port open
        self._ser.reset_input_buffer()
        self._run = True
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()

    def close(self):
        self._run = False
        try:
            self.drive(0); self.steer(0); self.estop()
        except Exception:
            pass
        if self._ser:
            try:
                self._ser.close()
            except Exception:
                pass

    def _reconnect(self):
        while self._run:
            try:
                if self._ser:
                    self._ser.close()
            except Exception:
                pass
            try:
                self._ser = serial.Serial(self.port, self.baud,
                                          timeout=self.read_timeout)
                time.sleep(2.0)
                self._ser.reset_input_buffer()
                return
            except Exception:
                time.sleep(1.0)

    # ---- reader thread ---------------------------------------------------- #
    def _read_loop(self):
        buf = b""
        while self._run:
            try:
                data = self._ser.readline()
                if not data:
                    continue
                line = data.decode("ascii", "ignore").strip()
                if line.startswith("TEL,"):
                    self._parse_tel(line)
            except Exception:
                self._reconnect()

    def _parse_tel(self, line):
        p = line.split(",")
        if len(p) < 9:
            return
        try:
            tel = Telemetry(
                t_ms=int(p[1]),
                left=float(p[2]), front=float(p[3]), right=float(p[4]),
                drive=int(p[5]), steer=int(p[6]),
                estop=bool(int(p[7])), armed=bool(int(p[8])),
                stamp=time.time())
        except ValueError:
            return
        with self._lock:
            self._tel = tel

    def telemetry(self) -> Telemetry:
        with self._lock:
            return self._tel

    def link_alive(self, max_age_s=0.5) -> bool:
        return (time.time() - self.telemetry().stamp) < max_age_s

    # ---- writers ---------------------------------------------------------- #
    def _write(self, s: str):
        try:
            self._ser.write((s + "\n").encode("ascii"))
        except Exception:
            self._reconnect()

    def drive(self, pwm: int):
        self._write(f"D{int(pwm)}")

    def steer(self, deg: int):
        self._write(f"S{int(deg)}")

    def heartbeat(self):
        now = time.time()
        if now - self._last_hb >= self.hb_period:
            self._last_hb = now
            self._write("H")

    def estop(self):
        self._write("E")

    def rearm(self):
        self._write("R")

    def trim(self, deg: int):
        self._write(f"T{int(deg)}")
