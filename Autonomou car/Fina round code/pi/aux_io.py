"""
aux_io.py - optional side inputs for the Pi: Wi-Fi UDP traffic-light broadcasts and an IMU.

UDP lights
  The organisers' traffic lights broadcast their state over Wi-Fi UDP. The exact payload is not
  fixed in the spec we have, so the parser is deliberately forgiving:
    JSON   {"id": 1, "state": "green"} / {"lights": {"1": "red", "2": 0}} / [{"id":1,"color":2}]
    text   "1:green", "id=2 red", "s3 yellow", "1:red;2:green"   (also 0/1/2 = red/yellow/green;
           change udp.int_map if their numbering differs)
  Unknown payloads are ignored (never crash). Everything is optional: the car works from vision
  alone; UDP adds (a) the START-light gate and (b) a backup for the intersection light.

IMU
  MPU6050 pitch via smbus2 (optional). Only used for ramp detection (pitch_deg).
"""

from __future__ import annotations

import json
import math
import re
import socket
import threading
import time
from typing import Dict, Optional, Tuple

_WORD = {"red": "red", "r": "red", "yellow": "yellow", "amber": "yellow", "y": "yellow",
         "orange": "yellow", "green": "green", "g": "green"}


def _norm_state(v, int_map: Dict[int, str]) -> Optional[str]:
    if isinstance(v, bool):
        return None
    if isinstance(v, (int, float)):
        return int_map.get(int(v))
    if isinstance(v, str):
        s = v.strip().lower()
        if s in _WORD:
            return _WORD[s]
        if s.lstrip("-").isdigit():
            return int_map.get(int(s))
        for w, c in (("red", "red"), ("yellow", "yellow"), ("amber", "yellow"), ("green", "green")):
            if w in s:
                return c
    return None


def parse_light_payload(data: bytes, int_map: Dict[int, str]) -> Dict[Optional[int], str]:
    """-> {light_id or None: 'red'|'yellow'|'green'}"""
    out: Dict[Optional[int], str] = {}
    try:
        txt = data.decode("utf-8", "ignore").strip()
    except Exception:
        return out
    if not txt:
        return out
    # JSON first
    try:
        obj = json.loads(txt)

        def walk(o, key=None):
            if isinstance(o, dict):
                st = None
                lid = None
                for k, v in o.items():
                    kl = str(k).lower()
                    if kl in ("state", "color", "colour", "status", "value", "light_state"):
                        st = _norm_state(v, int_map)
                    elif kl in ("id", "light", "name", "semaphore", "tl", "index"):
                        m = re.search(r"\d+", str(v))
                        lid = int(m.group()) if m else None
                if st is not None:
                    out[lid] = st
                for k, v in o.items():
                    if isinstance(v, (dict, list)):
                        walk(v)
                    elif st is None:
                        m = re.fullmatch(r"\D*(\d+)\D*", str(k))
                        s2 = _norm_state(v, int_map)
                        if m and s2:
                            out[int(m.group(1))] = s2
            elif isinstance(o, list):
                for it in o:
                    walk(it)

        walk(obj)
        if out:
            return out
    except Exception:
        pass
    # free text:  "<id><sep><state>"  segments
    for seg in re.split(r"[;,|\n\r]+", txt):
        seg = seg.strip()
        if not seg:
            continue
        m = re.search(r"(?:^|[^a-z0-9])(?:id|s|sem|semaphore|light|tl)?\s*[_#=:]?\s*(\d+)\s*[:=,\s_-]\s*"
                      r"(red|yellow|amber|green|[012])\b", seg.lower())
        if m:
            st = _norm_state(m.group(2), int_map)
            if st:
                out[int(m.group(1))] = st
                continue
        word = [w for w in ("red", "yellow", "amber", "green") if w in seg.lower()]
        if len(word) == 1:
            out[None] = _norm_state(word[0], int_map)
    return {k: v for k, v in out.items() if v}


class UdpLights:
    def __init__(self, cfg: dict):
        uc = self.uc = cfg["udp"]
        self.enabled = bool(uc["enable"])
        self.int_map = {int(k): v for k, v in uc["int_map"].items()}
        self.max_age = float(uc["max_age_s"])
        self._state: Dict[Optional[int], Tuple[str, float]] = {}
        self._lock = threading.Lock()
        self._run = False
        self._sock = None
        self.n_msgs = 0
        self.last_raw = ""

    def start(self):
        if not self.enabled:
            return
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            except Exception:
                pass
            s.bind((self.uc["bind"], int(self.uc["port"])))
            s.settimeout(0.5)
            self._sock = s
        except Exception as exc:
            print(f"[udp] disabled: {exc}")
            self.enabled = False
            return
        self._run = True
        threading.Thread(target=self._loop, daemon=True).start()
        print(f"[udp] listening on {self.uc['bind']}:{self.uc['port']}")

    def stop(self):
        self._run = False
        try:
            if self._sock:
                self._sock.close()
        except Exception:
            pass

    def _loop(self):
        while self._run:
            try:
                data, _ = self._sock.recvfrom(4096)
            except socket.timeout:
                continue
            except Exception:
                break
            self.n_msgs += 1
            self.last_raw = data[:80].decode("utf-8", "ignore")
            try:
                got = parse_light_payload(data, self.int_map)
            except Exception:
                got = {}
            if got:
                now = time.time()
                with self._lock:
                    for k, v in got.items():
                        self._state[k] = (v, now)

    def inject(self, payload: bytes):
        """For tests / the dashboard."""
        got = parse_light_payload(payload, self.int_map)
        now = time.time()
        with self._lock:
            for k, v in got.items():
                self._state[k] = (v, now)

    def color(self, light_id: Optional[int]) -> Optional[str]:
        """Fresh colour for one light id (None if unknown/stale). id None = 'any/only' light."""
        with self._lock:
            hit = self._state.get(light_id)
            if hit is None and light_id is not None:
                hit = None
            if hit is None and light_id is None and len(self._state) == 1:
                hit = next(iter(self._state.values()))
        if hit and (time.time() - hit[1]) <= self.max_age:
            return hit[0]
        return None

    def extras(self) -> dict:
        return {"udp_start": self.color(self.uc["start_id"]) if self.uc["start_id"] is not None else self.color(None),
                "udp_intersection": (self.color(self.uc["intersection_id"])
                                     if self.uc["intersection_id"] is not None else None),
                "udp_n": self.n_msgs}


class Imu:
    """MPU6050 pitch (deg, + = nose up). Complementary filter on accel+gyro. Optional."""

    def __init__(self, cfg: dict):
        ic = self.ic = cfg["imu"]
        self.enabled = bool(ic["enable"])
        self.pitch = 0.0
        self._ok = False
        self._run = False
        self.sign = -1.0 if ic.get("invert", False) else 1.0

    def start(self):
        if not self.enabled:
            return
        try:
            import smbus2
            self._bus = smbus2.SMBus(int(self.ic["bus"]))
            self._addr = int(self.ic["addr"])
            self._bus.write_byte_data(self._addr, 0x6B, 0)           # wake
            self._ok = True
        except Exception as exc:
            print(f"[imu] disabled: {exc}")
            self.enabled = False
            return
        self._run = True
        threading.Thread(target=self._loop, daemon=True).start()
        print("[imu] MPU6050 pitch running")

    def _rd(self, reg):
        h, l = self._bus.read_byte_data(self._addr, reg), self._bus.read_byte_data(self._addr, reg + 1)
        v = (h << 8) | l
        return v - 65536 if v > 32767 else v

    def _loop(self):
        t0 = time.time()
        while self._run:
            try:
                ax, ay, az = self._rd(0x3B) / 16384.0, self._rd(0x3D) / 16384.0, self._rd(0x3F) / 16384.0
                gy = self._rd(0x45) / 131.0
                acc = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
                now = time.time()
                dt = now - t0
                t0 = now
                self.pitch = 0.96 * (self.pitch + gy * dt) + 0.04 * acc
            except Exception:
                time.sleep(0.2)
            time.sleep(0.01)

    def stop(self):
        self._run = False

    def get(self) -> float:
        return self.sign * self.pitch if self._ok else 0.0
