"""
serial_link.py - robust UART link between the Pi and the Arduino Nano.

- Background reader thread parses TEL telemetry into the latest Sectors + status.
- Sends D (drive), S (steer), H (heartbeat), E/R (estop/rearm) commands.
- Auto-reconnect if the USB serial drops.
- Tolerant start-up: if the Nano is not plugged in (no /dev/ttyUSB0 or
  /dev/ttyACM0), open() does NOT crash the program - vision + the dashboard keep
  running and the link connects automatically once the Nano appears.
- Auto-detects the port: tries the configured port first, then scans
  /dev/ttyACM* and /dev/ttyUSB* (a Nano over USB is often ttyACM0).
- Thread-safe snapshot of the latest telemetry for the navigator.
"""

from __future__ import annotations
import glob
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
        self._last_try = 0.0          # throttle reconnect attempts
        self._retry_period = 1.0      # seconds between connect attempts
        self._warned_missing = False

    # ---- connection ------------------------------------------------------- #
    def _candidate_ports(self):
        """Configured port first, then any Nano-like USB serial devices."""
        seen = []
        for p in [self.port] + sorted(glob.glob("/dev/ttyACM*")) + \
                 sorted(glob.glob("/dev/ttyUSB*")):
            if p and p not in seen:
                seen.append(p)
        return seen

    def _try_connect(self) -> bool:
        """Attempt one connection. Returns True on success, False otherwise.
        Never raises - a missing/busy port just means 'not connected yet'."""
        if serial is None:
            return False
        for port in self._candidate_ports():
            try:
                ser = serial.Serial(port, self.baud, timeout=self.read_timeout)
            except Exception:
                continue
            # success
            try:
                time.sleep(2.0)          # let the Nano reset after port open
                ser.reset_input_buffer()
            except Exception:
                pass
            self._ser = ser
            if self.port != port:
                print(f"[serial] Nano found on {port} (config said {self.port})")
                self.port = port
            else:
                print(f"[serial] Nano connected on {port}")
            self._warned_missing = False
            return True
        return False

    def open(self):
        """Start the link. If pyserial is missing or the Nano is not plugged in,
        this logs a warning and keeps running WITHOUT crashing - the reader
        thread retries in the background and connects as soon as the Nano
        appears. The navigator already refuses to drive while link_alive() is
        False, so the car stays safe."""
        if serial is None:
            print("[serial] pyserial not installed (pip install pyserial); "
                  "running without motors")
        self._run = True
        # One quick attempt up front so the common 'everything plugged in' case
        # is connected before the first loop tick.
        if not self._try_connect():
            print("[serial] Nano not connected yet "
                  "(no /dev/ttyACM* or /dev/ttyUSB*); will keep trying. "
                  "Vision + dashboard run; motors stay off until it is plugged in.")
            self._warned_missing = True
        self._last_try = time.time()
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
        self._ser = None

    def _reconnect(self):
        """Non-blocking: at most one throttled connection attempt per call, so a
        missing Nano never freezes the control loop."""
        if not self._run:
            return
        try:
            if self._ser:
                self._ser.close()
        except Exception:
            pass
        self._ser = None
        now = time.time()
        if now - self._last_try < self._retry_period:
            return
        self._last_try = now
        self._try_connect()

    # ---- reader thread ---------------------------------------------------- #
    def _read_loop(self):
        while self._run:
            if self._ser is None:
                self._reconnect()
                if self._ser is None:
                    time.sleep(self._retry_period)
                continue
            try:
                data = self._ser.readline()
                if not data:
                    continue
                line = data.decode("ascii", "ignore").strip()
                if line.startswith("TEL,"):
                    self._parse_tel(line)
            except Exception:
                self._reconnect()
                if self._ser is None:
                    time.sleep(self._retry_period)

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
        if self._ser is None:
            return False
        return (time.time() - self.telemetry().stamp) < max_age_s

    # ---- writers ---------------------------------------------------------- #
    def _write(self, s: str):
        """Send a command. A no-op (never blocks, never raises) while the Nano
        is disconnected - the reader thread handles reconnection."""
        ser = self._ser
        if ser is None:
            return
        try:
            ser.write((s + "\n").encode("ascii"))
        except Exception:
            # Drop the link; the reader thread will reconnect (throttled).
            self._ser = None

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
