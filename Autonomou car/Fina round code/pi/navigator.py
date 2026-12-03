"""
navigator.py (v2) - decision layer: pure-pursuit steering, speed profile and the
state machine for the whole UAMC track.

Input  : fused perception from vision.py + 3 ultrasonic ranges from the Nano.
Output : (drive_pwm, steer_deg, state_name)   steer: + = right, - = left.

Design in one paragraph
  Steering is PURE PURSUIT on the metric centre-line that vision produces: pick the point
  one look-ahead away (look-ahead grows with speed), steer = atan(2 L x / Ld^2).  That is
  smooth, has no oscillation on straights and automatically turns harder on tight curves.
  Output is rate-limited (a higher limit inside the roundabout so it can turn hard).
  Speed = min(zone cap, curvature limit sqrt(a_lat/k), steering-angle limit, sonar governor).
  Signs/lights are handled with a "pending event" model: when a sign is first seen we know
  its distance; we dead-reckon the remaining distance, so the car still stops at the right
  place after the sign has left the camera's view.  Every transient state has a hard timeout
  and every handled event a cooldown, so the machine cannot hang or ping-pong.

States
  START (wait for the start light)  LANE_FOLLOW  STOP_SIGN  TRAFFIC_LIGHT  CROSSWALK
  LANE_CHANGE (no-entry sign)  ROUNDABOUT  OBSTACLE  PARKING  RAMP (IMU pitch)  TURN (route action after an intersection)  ESTOP
  (ROUNDABOUT sub-phases: yield -> circulate -> exit;  OBSTACLE: wait -> out -> pass -> back;
   PARKING: search -> align -> reverse -> counter -> center -> done)
"""

from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import dataclass
from enum import Enum, auto
from typing import Dict, Optional


class St(Enum):
    START = auto()
    LANE_FOLLOW = auto()
    RAMP = auto()
    TURN = auto()
    LANE_CHANGE = auto()
    UTURN = auto()
    STOP_SIGN = auto()
    TRAFFIC_LIGHT = auto()
    CROSSWALK = auto()
    ROUNDABOUT = auto()
    OBSTACLE = auto()
    PARKING = auto()
    ESTOP = auto()


@dataclass
class Sectors:
    """Ultrasonic distances in cm from the Nano telemetry (999 = far/open)."""
    left: float = 999
    front: float = 999
    right: float = 999


def _clip(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


# --------------------------------------------------------------------------- #
class PurePursuit:
    """Pure-pursuit on the metric centre-line, with slew limiting."""

    def __init__(self, cfg):
        s = cfg["steering"]
        self.cfg = cfg
        self.max_deg = float(s["max_deg"])
        self.L = float(s["wheelbase_m"])
        self.cam_ahead = float(s["cam_ahead_m"])
        self.bev_d0 = 0.0                 # extra metres: calibrated BEV starts this far past the image bottom
        self.ld_min, self.ld_max, self.ld_gain = float(s["ld_min_m"]), float(s["ld_max_m"]), float(s["ld_gain_s"])
        self.gain = float(s["gain"])
        self.slew = float(s["slew_deg_per_tick"])
        self.deadband = float(s["deadband_deg"])
        self.kc, self.kh, self.ksoft = float(s["k_cross"]), float(s["k_heading"]), float(s["k_soft"])
        self._out = 0.0
        self.last_target = None

    def raw(self, lane, v_mps: float, lat_off_m: float = 0.0, ld_scale: float = 1.0) -> float:
        """Unlimited steering angle in degrees (+ right)."""
        pts = getattr(lane, "pts_m", None)
        if pts is not None and len(pts) >= 2:
            ld = _clip(self.ld_min + self.ld_gain * v_mps, self.ld_min, self.ld_max) * ld_scale
            ld = max(0.12, ld)
            xs = pts[:, 0] + lat_off_m
            ys = pts[:, 1] + self.cam_ahead + self.bev_d0
            d = np_hypot(xs, ys)
            idx = None
            for i in range(len(d)):
                if d[i] >= ld:
                    idx = i
                    break
            if idx is None:
                tx, ty = xs[-1], ys[-1]
            elif idx == 0:
                tx, ty = xs[0], ys[0]
            else:                                                # interpolate on the segment
                f = (ld - d[idx - 1]) / max(1e-6, d[idx] - d[idx - 1])
                tx = xs[idx - 1] + f * (xs[idx] - xs[idx - 1])
                ty = ys[idx - 1] + f * (ys[idx] - ys[idx - 1])
            self.last_target = (tx, ty)
            dist2 = max(1e-4, tx * tx + ty * ty)
            delta = math.atan2(2.0 * self.L * tx, dist2)         # = atan(2 L x / Ld^2) * ... (kept in rad)
            return math.degrees(delta) * self.gain
        # fallback: Stanley on offset/heading (older vision output)
        v = max(self.ksoft, v_mps)
        raw = self.kh * lane.heading + math.atan2(self.kc * (lane.offset + lat_off_m), v)
        return math.degrees(raw)

    def apply(self, deg: float, slew: Optional[float] = None) -> int:
        deg = _clip(deg, -self.max_deg, self.max_deg)
        if abs(deg) < self.deadband and abs(self._out) < self.deadband:
            deg = 0.0
        lim = self.slew if slew is None else slew
        deg = _clip(deg, self._out - lim, self._out + lim)
        self._out = deg
        return int(round(deg))

    def compute(self, lane, v_mps: float, lat_off_m: float = 0.0, slew=None, ld_scale: float = 1.0) -> int:
        return self.apply(self.raw(lane, v_mps, lat_off_m, ld_scale), slew)

    def reset(self):
        self._out = 0.0


def np_hypot(a, b):
    import numpy as np
    return np.hypot(a, b)


# --------------------------------------------------------------------------- #
class Navigator:
    SIGN_KINDS_PENDING = ("stop", "crosswalk", "roundabout", "parking", "noentry",
                          "highway_entry", "highway_exit", "highway_toggle")

    def __init__(self, cfg, clock=time.time):
        self.cfg = cfg
        self.clock = clock
        self.sp = cfg["speed"]
        self.nv = cfg["nav"]
        self.steer = PurePursuit(cfg)
        self.state = St.LANE_FOLLOW
        self._t_state = self.clock()
        self._t_last = self.clock()
        self._cool: Dict[str, float] = {}
        self._pending: Dict[str, dict] = {}
        self._estop = False
        self._last_drive = 0
        self._v_mps = 0.0
        self.highway = False
        self.park_requested = False
        self.sub = ""                       # sub-phase name (for logs/dashboard)
        self._obs_n = 0
        self._lat_off = 0.0
        self._lat_goal = 0.0
        self._side = 0                      # +1 shifted right, -1 shifted left
        self._rb: dict = {}
        self._ob: dict = {}
        self._pk: dict = {}
        self._lt: dict = {}
        self._last_steer_hold = 0.0
        self._lane_lost_t: Optional[float] = None
        self.info: dict = {}
        self._tn: dict = {}                 # TURN state
        self._st: dict = {}                 # START gate state
        self._ramp_t = None
        self._ped_until = 0.0               # inside this window an obstacle is treated as a pedestrian
        self._route_i = 0
        self._pk_done = False
        self._extras: dict = {}
        self._front_hist: deque = deque(maxlen=120)
        self._began = False
        self._pitch = 0.0
        self.reset()

    # ---- helpers --------------------------------------------------------- #
    def now(self):
        return self.clock()

    def _enter(self, st, sub=""):
        if st != self.state:
            self.state = st
            self._t_state = self.now()
        self.sub = sub

    def _in_state_s(self):
        return self.now() - self._t_state

    def _cool_ok(self, name):
        return self.now() >= self._cool.get(name, 0.0)

    def _arm(self, name, seconds):
        self._cool[name] = self.now() + seconds

    def _ramp_drive(self, target):
        lim = self.sp["accel_limit"]
        if target > self._last_drive + lim:
            target = self._last_drive + lim
        elif target < self._last_drive - lim * 2.0:             # brake a little harder than accel
            target = self._last_drive - lim * 2.0
        self._last_drive = target
        return target

    def set_estop(self, on: bool):
        self._estop = on
        if on:
            self._enter(St.ESTOP)
        else:
            self._enter(St.LANE_FOLLOW)
            self._pending.clear()

    def request_parking(self):
        if not self._pk_done:
            self.park_requested = True

    def reset(self):
        """Fresh run (called on every START): forget events, timers, route position, parking."""
        now = self.now()
        self.state = St.START if self.cfg["start"]["wait_for_green"] else St.LANE_FOLLOW
        self._t_state = now
        self._t_last = now
        self._cool.clear()
        self._pending.clear()
        self._last_drive = 0
        self._v_mps = 0.0
        self.highway = False
        self.park_requested = False
        self._pk_done = False
        self.sub = ""
        self._obs_n = 0
        self._lat_off = self._lat_goal = 0.0
        self._rb, self._ob, self._pk, self._lt, self._tn = {}, {}, {}, {}, {}
        self._st = {"saw_red": False, "last_red": 0.0, "t0": now}
        self._ramp_t = None
        self._ped_until = 0.0
        self._oneway_until = 0.0
        self._lc = {}
        self._ut = {}
        self._route_i = 0
        self._lane_lost_t = None
        self._front_hist.clear()
        self.steer.reset()

    # ---- speed ----------------------------------------------------------- #
    def _cruise(self):
        base = self.sp["highway_cruise"] if self.highway else self.sp["cruise"]
        return base

    def _speed_profile(self, lane, steer_deg, cap=None):
        sp = self.sp
        base = self._cruise()
        if cap is not None:
            base = min(base, cap)
        v = float(base)
        k = max(abs(getattr(lane, "curv_max", 0.0)), abs(lane.curve_signed) if hasattr(lane, "curve_signed") else 0.0)
        if k > 1e-3:
            v_curve = math.sqrt(self.nv["a_lat_max"] / k) / sp["mps_per_pwm"]
            v = min(v, max(sp["slow"], v_curve))
        v -= sp["curve_slow_gain"] * (abs(steer_deg) / self.steer.max_deg) * max(0.0, base - sp["slow"])
        if lane.found and lane.source == "memory":
            v = min(v, sp["slow"])
        if lane.found and lane.confidence < self.nv["low_conf"]:
            v = min(v, sp["slow"])
        return int(max(sp["min_moving"], min(base, v)))

    def _sonar_governor(self, speed, front):
        oc = self.cfg["obstacle"]
        if front >= oc["brake_distance"]:
            return speed
        if front <= oc["avoid_distance"]:
            return 0
        f = (front - oc["avoid_distance"]) / max(1.0, oc["brake_distance"] - oc["avoid_distance"])
        lo = self.sp["crawl"]
        return int(min(speed, lo + f * max(0, speed - lo)))

    # ---- pending events (sign / light dead-reckoning) -------------------- #
    def _front_offset(self):
        """metres from the bumper to the BEV bottom row (bumper->image bottom + calibrated d0)"""
        return self.cfg["camera"]["bumper_to_image_bottom_m"] + self.steer.bev_d0

    def _update_pending(self, sign, light, cross, dt):
        nv = self.nv
        v = self._v_mps
        for p in self._pending.values():
            p["rem"] -= v * dt
        seen = {}
        for d in getattr(sign, "all", []) or []:
            if d.kind in self.SIGN_KINDS_PENDING and d.conf >= nv["sign_min_conf"]:
                if d.kind not in seen or d.dist_m < seen[d.kind].dist_m:
                    seen[d.kind] = d
        now = self.now()
        if not seen and getattr(sign, "kind", "none") in self.SIGN_KINDS_PENDING and not getattr(sign, "all", None):
            # legacy SignResult with only .kind/.area: no distance info -> treat as "now"
            seen[sign.kind] = type("D", (), {"kind": sign.kind, "dist_m": nv["trigger_m"].get(sign.kind, 0.3),
                                              "conf": 1.0, "bbox": (0, 0, 0, 0)})()
        for d in getattr(sign, "all", []) or []:
            if d.kind == "oneway" and d.conf >= nv["sign_min_conf"]:
                self._oneway_until = now + self.cfg["oneway"]["hold_s"]   # informational: never reverse / no wrong-way
        for kind, d in seen.items():
            if not self._cool_ok(kind):
                continue
            if d.dist_m is None or d.dist_m > nv["notice_m"]:
                continue
            rem = d.dist_m - nv["trigger_m"].get(kind, 0.3)
            p = self._pending.get(kind)
            side = "R" if (d.bbox[0] + d.bbox[2] / 2.0) > 0.5 * self._extras.get("frame_w", 640) else "L"
            if p is None:
                self._pending[kind] = {"rem": rem, "seen": now, "first": now, "side": side}
            else:
                p["rem"] = 0.5 * p["rem"] + 0.5 * rem
                p["seen"] = now
        # traffic light
        lc = light.color
        if lc in ("red", "yellow") and light.dist_m is not None and self._cool_ok("light"):
            if light.dist_m <= nv["light_notice_m"]:
                rem = light.dist_m - self.cfg["traffic_light"]["stop_dist_m"]
                p = self._pending.get("light")
                if p is None:
                    self._pending["light"] = {"rem": rem, "seen": now, "first": now}
                else:
                    p["rem"] = 0.5 * p["rem"] + 0.5 * rem
                    p["seen"] = now
        elif lc == "green":
            self._pending.pop("light", None)
        # painted zebra crossing: creep to the first stripe (distance from the bird's-eye view)
        if getattr(cross, "present", False) and self._cool_ok("crosswalk"):
            cd = getattr(cross, "dist_m", None)
            rem = (self._front_offset() + cd - self.cfg["crosswalk"]["stop_margin_m"]) if cd is not None else 0.0
            p = self._pending.get("crosswalk")
            if p is None:
                self._pending["crosswalk"] = {"rem": rem, "seen": now, "first": now}
            else:
                p["rem"] = 0.5 * p["rem"] + 0.5 * rem
                p["seen"] = now
            self._ped_until = now + self.cfg["obstacle"]["ped_zone_s"]
        # a visible STOP LINE refines the stop position of a pending stop sign / red light
        if getattr(cross, "stopline", False) and getattr(cross, "stopline_m", None) is not None:
            rem_line = self._front_offset() + cross.stopline_m - nv["stopline_margin_m"]
            for k in ("stop", "light"):
                p = self._pending.get(k)
                if p is not None and rem_line < p["rem"] + 0.35:
                    p["rem"] = rem_line
                    p["seen"] = now
                    p["line"] = True
        # expiry (false positives never fire)
        for k in list(self._pending):
            p = self._pending[k]
            age = now - p["seen"]
            limit = _clip(1.5 * max(0.0, p["rem"]) / max(0.08, v), 1.2, nv["pending_max_s"])
            if age > limit and p["rem"] > 0.02:
                del self._pending[k]
            elif now - p["first"] > 12.0:
                del self._pending[k]

    def _fire(self, kind):
        """Event reached. Block re-creation of the same event until its handler re-arms a
        proper cooldown (prevents a still-visible sign from re-triggering during the hold)."""
        self._pending.pop(kind, None)
        self._arm(kind, 60.0)

    # ---- main tick ------------------------------------------------------- #
    def step(self, lane, light, sign, cross, blob, sectors: Sectors,
             pitch_deg=0.0, parking_requested=False, extras=None):
        """Return (drive_pwm, steer_deg, state_name).
        extras (optional dict): bay{R,L}, dark, d0_m, frame_w, udp_start, udp_intersection."""
        now = self.now()
        self._extras = extras or {}
        self.steer.bev_d0 = float(self._extras.get("d0_m", 0.0) or 0.0)
        self._pitch = pitch_deg
        dt = _clip(now - self._t_last, 0.0, 0.25)
        self._t_last = now
        if self._estop:
            self._last_drive = 0
            return 0, 0, "ESTOP"

        self._v_mps = self._last_drive * self.sp["mps_per_pwm"]
        if parking_requested and not self._pk_done:
            self.park_requested = True
        self._update_pending(sign, light, cross, dt)
        self._front_hist.append((now, sectors.front))

        # sonar debounce (single noisy readings must not trigger avoidance)
        oc = self.cfg["obstacle"]
        if sectors.front <= oc["detect_distance"]:
            self._obs_n += 1
        else:
            self._obs_n = 0

        if self.park_requested and self.state not in (St.PARKING, St.START):
            self._enter(St.PARKING, "search")
            self._pk = self._new_park(now, "R" if self.cfg["parking"]["bay_side"] != "left" else "L")

        handler = {
            St.START: self._s_start, St.UTURN: self._s_uturn, St.LANE_CHANGE: self._s_lane_change, St.RAMP: self._s_ramp, St.TURN: self._s_turn,
            St.LANE_FOLLOW: self._s_lane, St.STOP_SIGN: self._s_stop,
            St.TRAFFIC_LIGHT: self._s_light, St.CROSSWALK: self._s_cross,
            St.ROUNDABOUT: self._s_round, St.OBSTACLE: self._s_obstacle,
            St.PARKING: self._s_parking,
        }[self.state]
        drive, steer = handler(lane, light, sign, cross, blob, sectors, dt)
        if drive < 0 and self.state not in (St.PARKING, St.UTURN) and self.cfg["oneway"]["no_reverse"]:
            drive = 0                       # real-world rule: only the parking manoeuvre may reverse
        drive = self._ramp_drive(int(drive))
        self.info = {"sub": self.sub, "pending": {k: round(v["rem"], 2) for k, v in self._pending.items()},
                     "highway": self.highway, "lat_off": round(self._lat_off, 3),
                     "v_mps": round(self._v_mps, 2)}
        return int(drive), int(steer), self.state.name

    # ---- LANE_FOLLOW ------------------------------------------------------ #
    def _approach_cap(self):
        """Speed cap while an event is approaching."""
        cap = None
        for k, p in self._pending.items():
            c = self.sp["crawl"] if p["rem"] < 0.25 else self.sp["slow"]
            if k in ("highway_entry", "highway_exit", "highway_toggle"):
                continue
            cap = c if cap is None else min(cap, c)
        return cap

    def _s_lane(self, lane, light, sign, cross, blob, sectors, dt):
        nv = self.nv
        # highway toggles apply immediately when reached
        for k in ("highway_entry", "highway_exit", "highway_toggle"):
            p = self._pending.get(k)
            if p and p["rem"] <= 0:
                self._fire(k)
                self._arm(k, nv["cooldown_s"])
                self.highway = (k == "highway_entry") or (k == "highway_toggle" and not self.highway)
        # ramp (IMU pitch): only if an IMU is wired
        if self.cfg["ramp"]["use_imu"] and abs(self._pitch) >= self.cfg["ramp"]["pitch_up_deg"]:
            self._ramp_t = self.now()
            self._enter(St.RAMP, "up" if self._pitch > 0 else "down")
            return 0, self.steer._out
        # priority order of events
        p = self._pending
        if "light" in p and p["light"]["rem"] <= 0:
            self._fire("light")
            self._lt = {"t": self.now(), "lost": None}
            self._enter(St.TRAFFIC_LIGHT, "wait")
            return 0, self.steer._out
        if "stop" in p and p["stop"]["rem"] <= 0:
            self._fire("stop")
            self._enter(St.STOP_SIGN, "hold")
            return 0, self.steer._out
        if "noentry" in p and p["noentry"]["rem"] <= 0:
            self._fire("noentry")
            nc = self.cfg["noentry"]
            if nc["enable"]:
                self._lc = {"phase": "plan", "t": self.now(), "side": 0, "prog": 0.0}
                self._enter(St.LANE_CHANGE, "plan")
                return 0, self.steer._out
        if "roundabout" in p and p["roundabout"]["rem"] <= 0:
            self._fire("roundabout")
            self._rb = {"phase": "yield", "t": self.now(), "curved": False, "exits": 0,
                        "straight_t": None, "was_curved": False}
            self._enter(St.ROUNDABOUT, "yield")
            return 0, self.steer._out
        if "parking" in p and p["parking"]["rem"] <= 0:
            park_side = p["parking"].get("side", "R")
            self._fire("parking")
            if self.cfg["parking"]["enable"] and self.cfg["parking"]["auto_from_sign"] \
                    and not self._pk_done:
                side = park_side
                self.park_requested = True
                self._enter(St.PARKING, "search")
                bs = self.cfg["parking"]["bay_side"]
                self._pk = self._new_park(self.now(), side if bs == "auto" else ("R" if bs == "right" else "L"))
                return 0, self.steer._out
        if "crosswalk" in p and p["crosswalk"]["rem"] <= 0 or \
                (cross.present and self._cool_ok("crosswalk")):
            self._fire("crosswalk")
            self._ped_until = self.now() + self.cfg["obstacle"]["ped_zone_s"]
            self._enter(St.CROSSWALK, "hold")
            return 0, self.steer._out
        if self.cfg["obstacle"]["enable_avoidance"] and self._obs_n >= self.nv["obstacle_ticks"] \
                and self._cool_ok("obstacle"):
            self._ob = {"phase": "wait", "t": self.now(), "seen": False, "clear_t": None, "side": 0}
            self._enter(St.OBSTACLE, "wait")
            return 0, self.steer._out

        cap = self._approach_cap()
        if self._extras.get("dark"):                                   # tunnel / very dark
            tc_ = self.cfg["tunnel"]["speed"]
            cap = tc_ if cap is None else min(cap, tc_)
        v_est = max(0.15, self._v_mps)
        steer = self._follow(lane, v_est)
        speed = self._speed_profile(lane, steer, cap)
        if not lane.found:
            speed, steer = self._lane_lost(sectors, speed)
        else:
            self._lane_lost_t = None
        # vision-seen blob in our corridor slows us to crawl before the sonar sees it
        if blob.present and blob.sector == "C" and blob.near:
            speed = min(speed, self.sp["crawl"])
        speed = self._sonar_governor(speed, sectors.front)
        return speed, steer

    def _follow(self, lane, v_mps, lat_off=0.0, slew=None, ld_scale=1.0):
        if not lane.found:
            return int(round(self.steer._out))
        return self.steer.compute(lane, v_mps, lat_off, slew, ld_scale)

    def _lane_lost(self, s: Sectors, speed):
        """No line at all: hold the last angle briefly, then centre between walls, slowly."""
        now = self.now()
        if self._lane_lost_t is None:
            self._lane_lost_t = now
        lost = now - self._lane_lost_t
        speed = min(speed, self.sp["slow"])
        if s.left < 900 and s.right < 900:
            err = s.left - s.right
            deg = _clip(-0.4 * err, -self.steer.max_deg, self.steer.max_deg)
            return speed, self.steer.apply(deg)
        if lost > self.cfg["state_machine"]["lane_lost_fallback_s"]:
            speed = self.sp["crawl"]
            return speed, self.steer.apply(self.steer._out * 0.9)   # decay toward straight
        return speed, int(round(self.steer._out))

    # ---- LANE_CHANGE (no-entry sign: use the other lane, like real traffic) --- #
    def _s_lane_change(self, lane, light, sign, cross, blob, sectors, dt):
        """plan (pick a free side, stopped until one is) -> out (shift over a DISTANCE) ->
        hold (stay in the other lane past the sign) -> back. Never enters the blocked lane."""
        nc, oc = self.cfg["noentry"], self.cfg["obstacle"]
        lc = self._lc
        now = self.now()
        t = now - lc["t"]
        v = max(0.08, self._v_mps)
        step = nc["lane_shift_m"] * (v * dt) / max(0.15, nc["out_dist_m"])
        if lc["phase"] == "plan":
            self.sub = "plan"
            if not nc["multi_lane"]:                          # no same-direction lane to change into
                if t < 0.5:
                    return 0, self.steer._out                 # stop first, let the sonars settle
                return self._noentry_fallback(lane, sectors)
            if self.highway:
                side = 1 if sectors.right >= oc["side_clear"] else None      # separator on the left
            else:
                pref = -1 if nc["prefer_side"] == "left" else 1
                ok = {-1: sectors.left >= oc["side_clear"], 1: sectors.right >= oc["side_clear"]}
                side = pref if ok[pref] else (-pref if ok[-pref] else None)
            if side is None:                                  # boxed in: never enter the blocked lane
                if t < nc["plan_wait_s"]:
                    return 0, self.steer._out                 # a car beside us may leave
                return self._noentry_fallback(lane, sectors)
            lc.update(phase="out", side=side, t=now)
            self._lat_goal = side * nc["lane_shift_m"]
        if lc["phase"] == "out":
            self.sub = "out"
            self._lat_off += _clip(self._lat_goal - self._lat_off, -step, step)
            if abs(self._lat_goal - self._lat_off) < 0.01 or t > 6.0:
                lc.update(phase="hold", t=now, prog=0.0)
        elif lc["phase"] == "hold":
            self.sub = "hold"
            lc["prog"] += v * dt
            if lc["prog"] >= nc["hold_m"] or t > 12.0:
                lc.update(phase="back", t=now)
                self._lat_goal = 0.0
        else:
            self.sub = "back"
            self._lat_off += _clip(self._lat_goal - self._lat_off, -step, step)
            if abs(self._lat_off) < 0.01 or t > 8.0:
                self._lat_off = 0.0
                self._arm("noentry", 4.0)
                self._enter(St.LANE_FOLLOW)
                return self.sp["slow"], self._follow(lane, 0.2)
        if sectors.front <= oc["hard_stop_cm"] + 5:
            return 0, self.steer._out
        steer = self.steer.compute(lane, v, self._lat_off) if lane.found else int(round(self.steer._out * 0.95))
        return self._sonar_governor(self.sp["slow"], sectors.front), steer

    # ---- START (wait for the start traffic light) ------------------------ #
    def _s_start(self, lane, light, sign, cross, blob, sectors, dt):
        sc, st = self.cfg["start"], self._st
        now = self.now()
        color = self._extras.get("udp_start") or light.color
        if color in ("red", "yellow"):
            st["saw_red"], st["last_red"] = True, now
        held = now - st["t0"]
        go = False
        if color == "green":
            go = True
        elif st["saw_red"]:
            if now - st["last_red"] > self.cfg["traffic_light"]["lost_go_s"]:
                go = True                                   # light left the view: go
        elif held > sc["light_wait_s"]:
            go = True                                       # no start light seen at all: just go
        if held > sc["max_hold_s"]:
            go = True
        if go:
            self._enter(St.LANE_FOLLOW)
            return self.sp["slow"], self._follow(lane, 0.2)
        self.sub = "wait-light"
        return 0, 0

    # ---- RAMP (IMU) -------------------------------------------------------- #
    def _s_ramp(self, lane, light, sign, cross, blob, sectors, dt):
        rc = self.cfg["ramp"]
        if abs(self._pitch) >= rc["pitch_up_deg"] * 0.5:
            self._ramp_t = self.now()
        up = self._pitch > 0
        self.sub = "up" if up else "down"
        speed = rc["climb_speed"] if up else rc["descend_speed"]
        if self.now() - (self._ramp_t or 0) > 0.6:                     # levelled out
            self._arm("ramp", 2.0)
            self._enter(St.LANE_FOLLOW)
            return self.sp["slow"], self._follow(lane, 0.2)
        steer = int(self.steer.compute(lane, speed * self.sp["mps_per_pwm"]) * rc["straighten_bias"]) \
            if lane.found else int(self.steer._out)
        return self._sonar_governor(speed, sectors.front), steer

    # ---- TURN (route action through an intersection) ----------------------- #
    def _after_intersection(self, lane):
        """Called when a stop sign / light releases us. Follow the configured route."""
        rc = self.cfg["route"]
        acts = rc.get("intersections") or []
        act = acts[self._route_i] if self._route_i < len(acts) else "straight"
        self._route_i += 1
        if act == "left":
            p = rc["left"]; self._tn = {"steer": p["steer_deg"], "dist": p["dist_m"], "prog": 0.0, "act": act}
        elif act == "right":
            p = rc["right"]; self._tn = {"steer": p["steer_deg"], "dist": p["dist_m"], "prog": 0.0, "act": act}
        else:
            self._tn = {"steer": None, "dist": rc["cross_dist_m"], "prog": 0.0, "act": "straight"}
        self._enter(St.TURN, self._tn["act"])
        return self.sp["slow"], int(self.steer._out)

    def _s_turn(self, lane, light, sign, cross, blob, sectors, dt):
        tn = self._tn
        v = max(0.1, self._v_mps)
        tn["prog"] += v * dt
        if tn.get("detour") and (tn["prog"] >= tn["dist"] or self._in_state_s() > 12.0 or tn["phase"] == "verify"):
            fb = self.cfg["noentry"]["fallback"]
            if tn["phase"] == "turn":
                tn.update(phase="verify", t0=self.now(), ok_t=None)
            self.sub = "detour-verify"
            if lane.found and lane.confidence > 0.5:                 # a road really is here
                tn["ok_t"] = tn["ok_t"] or self.now()
                if self.now() - tn["ok_t"] >= 0.4:
                    self._arm("noentry", 8.0); self._arm("stop", 3.0); self._arm("light", 3.0)
                    self._enter(St.LANE_FOLLOW)
                    return self.sp["slow"], self._follow(lane, 0.2)
            else:
                tn["ok_t"] = None
            if self.now() - tn["t0"] > fb["verify_s"]:                 # nothing there: last resort
                self._lc = {"phase": "plan", "t": self.now(), "side": 0, "prog": 0.0, "detour_tried": True}
                return self._noentry_last_resort(lane, sectors)
            return self.sp["crawl"], self.steer.apply(0.0)
        if tn["prog"] >= tn["dist"] or self._in_state_s() > 12.0:
            self._arm("stop", 3.0); self._arm("light", 3.0); self._arm("crosswalk", 1.5)
            self._enter(St.LANE_FOLLOW)
            return self.sp["slow"], self._follow(lane, 0.2)
        speed = self.sp["slow"]
        if tn["steer"] is None:
            # straight: trust the lane only if it is clearly there, else hold the wheels straight
            if lane.found and lane.source == "lines" and lane.confidence > 0.6:
                steer = self.steer.compute(lane, v)
            else:
                steer = self.steer.apply(0.0)
        else:
            steer = self.steer.apply(tn["steer"], self.cfg["roundabout"]["slew_deg_per_tick"])
        return self._sonar_governor(speed, sectors.front), steer

    def _oneway_active(self):
        return self.now() < self._oneway_until

    def _noentry_fallback(self, lane, sectors):
        """No-entry ahead AND no free lane beside us. In order (each step toggleable in config):
        1. try another road: turn right/left onto a side road if that side is open (then verify
           a lane is really there),  2. U-turn (only if the road is NOT one-way, there is room
        and it's not the highway),  3. just drive on (crawl forward through),  4. stay stopped."""
        fb = self.cfg["noentry"]["fallback"]
        rc = self.cfg["route"]
        if fb["try_other_road"] and not self._lc.get("detour_tried"):
            self._lc["detour_tried"] = True
            for act in fb["detour_order"]:
                side_cm = sectors.right if act == "right" else sectors.left
                if self.highway and act == "left":
                    continue
                if side_cm >= fb["detour_side_cm"]:
                    p = rc[act]
                    self._tn = {"steer": p["steer_deg"], "dist": p["dist_m"], "prog": 0.0, "act": act,
                                "detour": True, "phase": "turn", "t0": self.now()}
                    self._enter(St.TURN, "detour-" + act)
                    return self.sp["slow"], int(self.steer._out)
        return self._noentry_last_resort(lane, sectors)

    def _noentry_last_resort(self, lane, sectors):
        fb, uc = self.cfg["noentry"]["fallback"], self.cfg["uturn"]
        mode = fb["mode"]
        if mode == "uturn":
            why = None
            if not uc["enable"]:
                why = "u-turn disabled"
            elif self._oneway_active() and not uc["allow_when_oneway"]:
                why = "one-way road"
            elif self.highway and not uc["on_highway"]:
                why = "highway"
            elif sectors.front < uc["need_front_cm"]:
                why = "no room"
            if why is None:
                self._ut = {"i": 0, "prog": 0.0, "t": self.now(), "arcs": self._uturn_arcs()}
                self._enter(St.UTURN, "arc1")
                return 0, self.steer._out
            self.info["uturn_refused"] = why
            mode = fb["after_refused"]                         # forward | stop
        if mode == "forward":
            self._arm("noentry", fb["forward_cooldown_s"])
            self._enter(St.LANE_FOLLOW, "crossing")
            return self.sp["crawl"], self._follow(lane, 0.15)
        return 0, self.steer._out                              # "stop": stay put, never enter

    def _uturn_arcs(self):
        """Three-point turn arc lengths from the car geometry: R = wheelbase / tan(steer);
        total rotation 180 deg = sum(arcs)/R, split forward/reverse/forward."""
        uc = self.cfg["uturn"]
        if uc["arcs_m"] != "auto":
            return [float(x) for x in uc["arcs_m"]]
        delta = math.radians(min(uc["steer_deg"], self.steer.max_deg))
        R = self.steer.L / max(1e-3, math.tan(delta))
        n = 3
        return [math.pi * R / n * uc["arc_scale"]] * n

    # ---- UTURN (three-point turn) ----------------------------------------- #
    def _s_uturn(self, lane, light, sign, cross, blob, sectors, dt):
        """fwd arc (steer into the turn) -> reverse arc (opposite lock) -> fwd arc; distances are
        dead-reckoned. Heading rotates the same way in all three because reversing flips the lock.
        There is no rear sensor: reverse distance is capped (uturn.max_reverse_m)."""
        uc = self.cfg["uturn"]
        ut = self._ut
        sgn = -1.0 if uc["direction"] == "left" else 1.0       # + steer = right
        i = ut["i"]
        arcs = ut["arcs"]
        spd = uc["speed"]
        if i >= len(arcs) or self._in_state_s() > uc["max_s"]:
            self._lat_off = 0.0
            self.steer.reset()
            self._arm("noentry", self.cfg["noentry"]["fallback"]["forward_cooldown_s"])
            self._pending.clear()
            self._enter(St.LANE_FOLLOW)
            return self.sp["slow"], 0
        rev = (i % 2 == 1)
        length = min(arcs[i], uc["max_reverse_m"]) if rev else arcs[i]
        ut["prog"] += abs(self._v_mps) * dt
        if ut["prog"] >= length:
            ut.update(i=i + 1, prog=0.0)
            return 0, self.steer._out
        lock = -sgn * uc["steer_deg"] if rev else sgn * uc["steer_deg"]
        self.sub = f"arc{i + 1}" + ("-rev" if rev else "")
        steer = self.steer.apply(lock, 60)
        if rev:
            return -uc["reverse_speed"], steer
        if sectors.front <= self.cfg["obstacle"]["avoid_distance"]:
            ut.update(i=i + 1, prog=0.0)                       # wall ahead: start the next (reverse) leg now
            return 0, steer
        return spd, steer

    # ---- STOP_SIGN ------------------------------------------------------ #
    def _s_stop(self, lane, light, sign, cross, blob, sectors, dt):
        hold = self.cfg["stop_sign"]["stop_hold_s"]
        if self._in_state_s() < hold:
            return 0, self.steer._out
        self._arm("stop", self.cfg["stop_sign"]["proceed_cooldown_s"] + 2.0)
        return self._after_intersection(lane)

    # ---- TRAFFIC_LIGHT ---------------------------------------------------- #
    def _s_light(self, lane, light, sign, cross, blob, sectors, dt):
        now = self.now()
        go = False
        ux = self._extras.get("udp_intersection")
        if ux in ("red", "yellow"):
            self._lt["lost"] = None                           # UDP says stop: stay, whatever vision sees
        elif light.color == "green" or ux == "green":
            go = True
        elif light.color == "none":
            if self._lt.get("lost") is None:
                self._lt["lost"] = now
            elif now - self._lt["lost"] > self.cfg["traffic_light"]["lost_go_s"]:
                go = True                                    # light left view and no red: go on
        else:
            self._lt["lost"] = None
        if self._in_state_s() > self.cfg["traffic_light"]["max_wait_s"]:
            go = True                                        # never freeze forever
        if go:
            self._arm("light", 4.0)
            return self._after_intersection(lane)
        return 0, self.steer._out

    # ---- CROSSWALK -------------------------------------------------------- #
    def _s_cross(self, lane, light, sign, cross, blob, sectors, dt):
        cc = self.cfg["crosswalk"]
        t = self._in_state_s()
        clear = sectors.front > self.cfg["ultrasonic"]["front_stop"]
        if t < cc["stop_hold_s"] or (not clear and t < cc["max_wait_s"]):
            return 0, self.steer._out
        self._arm("crosswalk", cc["cooldown_s"])
        self._enter(St.LANE_FOLLOW)
        return self.sp["slow"], self._follow(lane, 0.2)

    # ---- ROUNDABOUT ------------------------------------------------------- #
    def _s_round(self, lane, light, sign, cross, blob, sectors, dt):
        rc = self.cfg["roundabout"]
        rb = self._rb
        now = self.now()
        t = now - rb["t"]
        ring_dir = -1.0 if rc["direction"] == "ccw" else 1.0     # ccw (right-hand traffic) = turn left
        if rb["phase"] == "yield":
            self.sub = "yield"
            blocked = sectors.left < rc["yield_side_clear"] if rc["yield_to_left"] else False
            if blocked and t < rc["yield_max_wait_s"]:
                return 0, self.steer._out
            rb.update(phase="circulate", t=now, t0=now)
            self.sub = "circulate"
            t = 0.0
        if rb["phase"] == "circulate":
            self.sub = "circulate"
            tc = now - rb["t0"]
            k = lane.curve_signed if lane.found else 0.0
            curved = abs(k) >= rc["curved_k"] and (k * ring_dir) > 0
            # exit detection: the lane straightens again after we have been curving
            if curved:
                rb["was_curved"] = True
                rb["straight_t"] = None
            elif rb["was_curved"] and lane.found and abs(k) < rc["straight_k"]:
                if rb["straight_t"] is None:
                    rb["straight_t"] = now
                elif now - rb["straight_t"] >= rc["straight_hold_s"] and tc >= rc["min_circ_s"]:
                    rb["exits"] += 1
                    rb["was_curved"] = False
                    rb["straight_t"] = None
                    if rb["exits"] >= rc["exit_number"]:
                        rb.update(phase="exit", t=now)
            if tc > rc["max_circ_s"]:
                rb.update(phase="exit", t=now)
            # steering: pursuit with short look-ahead + hard-steer floor so we really turn
            v = rc["circulate_speed"] * self.sp["mps_per_pwm"]
            slew = rc["slew_deg_per_tick"]
            if lane.found and lane.source == "lines":
                raw = self.steer.raw(lane, v, 0.0, rc["ld_scale"])
                floor = rc["min_steer_deg"] if (k * ring_dir) > 0.3 or not rb["was_curved"] else 0.0
                if ring_dir * raw < floor and rb["was_curved"] is True and (k * ring_dir) > 0.3:
                    raw = ring_dir * floor
                steer = self.steer.apply(raw, slew)
            else:                                            # ring lines missing: constant-radius arc
                steer = self.steer.apply(ring_dir * rc["blind_steer_deg"], slew)
            speed = rc["circulate_speed"]
            if sectors.front <= self.cfg["obstacle"]["avoid_distance"]:
                speed = 0
            else:
                speed = self._sonar_governor(speed, sectors.front)
            return speed, steer
        # exit
        self.sub = "exit"
        if now - rb["t"] < rc["exit_s"]:
            steer = self._follow(lane, rc["enter_speed"] * self.sp["mps_per_pwm"],
                                 slew=rc["slew_deg_per_tick"])
            return rc["enter_speed"], steer
        self._arm("roundabout", self.nv["cooldown_s"] + 3.0)
        self._enter(St.LANE_FOLLOW)
        return self.sp["slow"], self._follow(lane, 0.2)

    # ---- OBSTACLE --------------------------------------------------------- #
    def _s_obstacle(self, lane, light, sign, cross, blob, sectors, dt):
        """wait (stopped, let moving things leave) -> out (shift into the other lane over a
        DISTANCE, not a time) -> pass (hold, sonar/dead-reckon until abeam+clear) -> back."""
        oc = self.cfg["obstacle"]
        ob = self._ob
        now = self.now()
        t = now - ob["t"]
        v = max(0.08, self._v_mps)
        dstep = oc["shift_m"] * (v * dt) / max(0.15, oc["out_dist_m"])     # offset change per tick
        if ob["phase"] == "wait":
            self.sub = "wait"
            if sectors.front >= oc["clear_distance"]:
                self._arm("obstacle", 1.0)
                self._enter(St.LANE_FOLLOW)
                return self.sp["slow"], self._follow(lane, 0.2)
            if now < self._ped_until:                        # crosswalk zone: it is a pedestrian, never pass
                if t > oc["ped_wait_max_s"]:
                    self._ped_until = 0.0
                return 0, self.steer._out
            if self.highway and not oc["highway_pass"]:      # separator on the left: no passing
                return 0, self.steer._out
            if t < oc["dynamic_wait_s"] or not oc["commit_pass"]:
                return 0, self.steer._out                    # moving thing: wait first
            rng = [f for (ts, f) in self._front_hist if ts >= ob["t"]]
            moving = bool(rng) and (max(rng) - min(rng)) > oc["static_range_cm"]
            if moving and not oc["overtake_enable"] and t < oc["ped_wait_max_s"]:
                return 0, self.steer._out                    # it is moving: keep waiting, never overtake
            ul = sectors.left >= oc["side_clear"]
            ur = sectors.right >= oc["side_clear"]
            pref = -1 if oc["prefer_side"] == "left" else 1
            side = None
            if (pref == -1 and ul) or (pref == 1 and ur):
                side = pref
            elif ul or ur:
                side = -1 if ul else 1
            if side is None:
                return 0, self.steer._out                    # boxed in: wait
            ob.update(phase="out", side=side, t=now)
            self._lat_goal = side * oc["shift_m"]
            self.sub = "out"
        hard = sectors.front <= oc["hard_stop_cm"]
        if ob["phase"] == "out":
            self.sub = "out"
            self._lat_off += _clip(self._lat_goal - self._lat_off, -dstep, dstep)
            if abs(self._lat_goal - self._lat_off) < 0.01 or t > 6.0:
                ob.update(phase="pass", t=now, seen=False, clear_t=None)
        elif ob["phase"] == "pass":
            self.sub = "pass"
            opp = sectors.right if ob["side"] == -1 else sectors.left      # side facing the obstacle
            if opp <= oc["side_seen"]:
                ob["seen"] = True
                ob["clear_t"] = None
            front_ok = sectors.front >= oc["clear_distance"]
            if front_ok and (not ob["seen"] or opp > oc["side_clear"]):
                ob["clear_t"] = ob["clear_t"] or now
            elif not front_ok:
                ob["clear_t"] = None
            need = oc["pass_clear_s"] if ob["seen"] else oc["pass_blind_s"]
            if (ob["clear_t"] and now - ob["clear_t"] >= need) or t > oc["pass_max_s"]:
                ob.update(phase="back", t=now)
                self._lat_goal = 0.0
        else:  # back
            self.sub = "back"
            self._lat_off += _clip(self._lat_goal - self._lat_off, -dstep, dstep)
            if abs(self._lat_off) < 0.01 or t > 8.0:
                self._lat_off = 0.0
                self._arm("obstacle", oc["cooldown_s"])
                self._enter(St.LANE_FOLLOW)
                return self.sp["slow"], self._follow(lane, 0.2)
        if hard:
            return 0, self.steer._out
        speed = self.sp["crawl"]
        if lane.found:
            steer = self.steer.compute(lane, v, self._lat_off)
        else:
            steer = int(round(self.steer._out * 0.95))
        return speed, steer

    # ---- PARKING ---------------------------------------------------------- #
    def _new_park(self, now, side):
        return {"phase": "search", "t": now, "t0": now, "bay_t": None, "side": side, "line_t": None}

    def _s_parking(self, lane, light, sign, cross, blob, sectors, dt):
        pc = self.cfg["parking"]
        pk = self._pk
        now = self.now()
        ph = pk["phase"]
        t = now - pk["t"]
        self.sub = ph
        right = pk.get("side", "R") == "R"
        sgn = 1.0 if right else -1.0
        side = sectors.right if right else sectors.left
        if ph == "search":
            v = pc["search_speed"]
            steer = self._follow(lane, v * self.sp["mps_per_pwm"])
            # painted bay delimiter bars beside the lane (bird's-eye) = bay found, even if sonar is unsure
            bars = (self._extras.get("bay") or {}).get("R" if right else "L") or []
            if bars and pk["line_t"] is None:
                pk["line_t"] = now
            elif not bars:
                pk["line_t"] = None
            if pk["line_t"] is not None and now - pk["line_t"] >= pc["bay_detect_s"] and side > pc["bay_open_cm"] * 0.6:
                pk.update(phase="align", t=now)
            # the sign at the END of the parking zone: stop searching, park where we are
            if (pc["zone_end_ends_search"] and now - pk["t0"] > 2.5
                    and getattr(sign, "kind", None) == "parking" and getattr(sign, "conf", 0) >= self.nv["sign_min_conf"]):
                pk.update(phase="align", t=now)
            if side > pc["bay_open_cm"]:
                pk["bay_t"] = pk["bay_t"] or now
                if now - pk["bay_t"] >= pc["bay_detect_s"]:
                    pk.update(phase="align", t=now)
            else:
                pk["bay_t"] = None
            if now - pk["t0"] > pc["search_timeout_s"]:
                pk.update(phase="align", t=now)              # never search forever
            return self._sonar_governor(v, sectors.front), steer
        if ph == "align":                                    # creep so the rear axle passes the bay start
            if t < pc["align_s"]:
                return pc["search_speed"], self._follow(lane, 0.2)
            pk.update(phase="settle", t=now)
            return 0, self.steer._out
        if ph == "settle":
            if t < 0.35:
                return 0, self.steer._out
            pk.update(phase="reverse", t=now)
            return 0, self.steer.apply(sgn * pc["p1_steer_deg"], 60)
        if ph == "reverse":
            if t < pc["p1_reverse_s"]:
                return -pc["park_speed"], self.steer.apply(sgn * pc["p1_steer_deg"], 60)
            pk.update(phase="counter", t=now)
            return 0, self.steer._out
        if ph == "counter":
            if t < pc["p2_counter_s"]:
                return -pc["park_speed"], self.steer.apply(sgn * pc["p2_steer_deg"], 60)
            pk.update(phase="center", t=now)
            return 0, self.steer._out
        if ph == "center":
            if t < pc["p3_center_s"] and sectors.front > self.cfg["obstacle"]["avoid_distance"]:
                return pc["park_speed"], self.steer.apply(0.0, 60)
            pk.update(phase="done", t=now)
            self._pk_done = True
            self.park_requested = False
            self._arm("parking_done", 1e6)
            return 0, 0
        self.sub = "done"                                    # parked: hold still
        return 0, 0
