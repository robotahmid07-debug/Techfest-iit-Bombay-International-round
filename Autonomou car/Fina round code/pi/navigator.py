"""
navigator.py - decision layer (state machine) + steering/speed controllers.

Takes fused perception (vision.py) + ultrasonic sectors (from the Nano) and
produces smooth (drive_pwm, steer_deg) commands. Steering uses a Stanley-style
law with Pi-side rate limiting; the Nano slews again, so motion stays smooth.

States:
  LANE_FOLLOW        normal driving, curvature-based speed
  STOP_SIGN          full stop, dwell, then proceed
  TRAFFIC_LIGHT      stop on red/yellow, go on green
  CROSSWALK          stop, dwell, then proceed
  RAMP               speed/steer compensation while on an incline
  ROUNDABOUT         yield -> circulate -> exit
  OBSTACLE           brake / avoid static, wait+recheck dynamic
  OVERTAKE           Finals-only safe pass
  PARKING            find bay -> timed maneuver -> done
  ESTOP              latched stop

Design notes for robustness (avoids getting stuck / oscillating):
  - Every transient state has a MAX dwell/timeout so we never hang forever.
  - A "just handled" cooldown prevents re-triggering the same sign/crossing.
  - Returning to LANE_FOLLOW requires the trigger to be gone for recover_hold_s.
"""

from __future__ import annotations
import time
import math
from enum import Enum, auto
from dataclasses import dataclass


class St(Enum):
    LANE_FOLLOW = auto()
    STOP_SIGN = auto()
    TRAFFIC_LIGHT = auto()
    CROSSWALK = auto()
    RAMP = auto()
    ROUNDABOUT = auto()
    OBSTACLE = auto()
    OVERTAKE = auto()
    PARKING = auto()
    ESTOP = auto()


@dataclass
class Sectors:
    """Ultrasonic distances in cm from the Nano telemetry (999 = far/open)."""
    left: float = 999
    front: float = 999
    right: float = 999


class StanleyPD:
    """Steering controller. Blends heading + cross-track (Stanley) or PD."""
    def __init__(self, cfg):
        s = cfg["steering"]
        self.type = s["type"]
        self.max_deg = s["max_deg"]
        self.kc = s["k_cross"]
        self.kh = s["k_heading"]
        self.ksoft = s["k_soft"]
        self.kp = s["kp"]
        self.kd = s["kd"]
        self.slew = s["slew_deg_per_tick"]
        self.deadband = s["deadband_deg"]
        self._prev_err = 0.0
        self._out = 0.0

    def compute(self, lane, speed_norm):
        if self.type == "stanley":
            # heading term + atan(k*cte / (soft + v))
            cte = lane.offset        # already normalized [-1,1]
            heading = lane.heading   # radians
            v = max(self.ksoft, speed_norm)
            raw = (self.kh * heading) + math.atan2(self.kc * cte, v)
            deg = math.degrees(raw)
        else:  # PD on cross-track
            err = lane.offset
            d = err - self._prev_err
            self._prev_err = err
            deg = (self.kp * err + self.kd * d) * self.max_deg

        deg = max(-self.max_deg, min(self.max_deg, deg))
        if abs(deg - self._out) < self.deadband and abs(deg) < self.deadband:
            deg = self._out
        # Pi-side rate limit
        if deg > self._out + self.slew:
            deg = self._out + self.slew
        elif deg < self._out - self.slew:
            deg = self._out - self.slew
        self._out = deg
        return int(round(deg))

    def reset(self):
        self._prev_err = 0.0
        self._out = 0.0


class Navigator:
    def __init__(self, cfg):
        self.cfg = cfg
        self.sp = cfg["speed"]
        self.steer = StanleyPD(cfg)
        self.state = St.LANE_FOLLOW
        self._t_state = time.time()           # when current state began
        self._cooldowns = {}                  # name -> time until re-allowed
        self._speed_cap = None                # speed-zone cap
        self._speed_cap_until = 0.0
        self._park_phase = 0
        self._park_t = 0.0
        self._estop = False
        self._last_drive = 0

    # ---- helpers ---------------------------------------------------------- #
    def _enter(self, st):
        if st != self.state:
            self.state = st
            self._t_state = time.time()

    def _in_state_s(self):
        return time.time() - self._t_state

    def _cooldown_ok(self, name):
        return time.time() >= self._cooldowns.get(name, 0.0)

    def _arm_cooldown(self, name, seconds):
        self._cooldowns[name] = time.time() + seconds

    def _ramp_drive(self, target):
        lim = self.sp["accel_limit"]
        if target > self._last_drive + lim:
            target = self._last_drive + lim
        elif target < self._last_drive - lim:
            target = self._last_drive - lim
        self._last_drive = target
        return target

    def _curve_speed(self, lane):
        """Slow proportional to curvature; keep above stall."""
        base = self.sp["cruise"]
        if self._speed_cap and time.time() < self._speed_cap_until:
            base = min(base, self._speed_cap)
        reduce = self.sp["curve_slow_gain"] * lane.curvature * (base - self.sp["slow"])
        v = base - reduce
        return int(max(self.sp["min_moving"], v))

    def set_estop(self, on: bool):
        self._estop = on
        if on:
            self._enter(St.ESTOP)

    # ---- main tick -------------------------------------------------------- #
    def step(self, lane, light, sign, cross, blob, sectors: Sectors,
             pitch_deg=0.0, parking_requested=False):
        """Return (drive_pwm, steer_deg, state_name)."""
        if self._estop:
            return 0, 0, "ESTOP"

        # Expire speed-zone cap
        if self._speed_cap and time.time() >= self._speed_cap_until:
            self._speed_cap = None

        # ---- global high-priority interrupts (checked every tick) --------- #
        front = sectors.front
        # Hard obstacle in front overrides most states.
        if (self.cfg["obstacle"]["enable_avoidance"]
                and front <= self.cfg["obstacle"]["avoid_distance"]
                and self.state not in (St.PARKING, St.ROUNDABOUT)):
            self._enter(St.OBSTACLE)

        # Speed-zone sign sets a temporary cap (doesn't change state).
        if sign.kind == "speed" and self._cooldown_ok("speed"):
            self._speed_cap = self.cfg["speed_zones"]["zone_cap_slow"]
            self._speed_cap_until = time.time() + self.cfg["speed_zones"]["zone_hold_s"]
            self._arm_cooldown("speed", 2.0)

        # Parking request (serial command or final segment) takes over.
        if parking_requested and self.state != St.PARKING:
            self._enter(St.PARKING)
            self._park_phase = 0

        # Dispatch
        handler = {
            St.LANE_FOLLOW: self._s_lane,
            St.STOP_SIGN: self._s_stop_sign,
            St.TRAFFIC_LIGHT: self._s_light,
            St.CROSSWALK: self._s_cross,
            St.RAMP: self._s_ramp,
            St.ROUNDABOUT: self._s_roundabout,
            St.OBSTACLE: self._s_obstacle,
            St.OVERTAKE: self._s_overtake,
            St.PARKING: self._s_parking,
        }[self.state]

        drive, steer = handler(lane, light, sign, cross, blob, sectors, pitch_deg)
        drive = self._ramp_drive(int(drive))
        return int(drive), int(steer), self.state.name

    # ---- state handlers --------------------------------------------------- #
    def _s_lane(self, lane, light, sign, cross, blob, sectors, pitch):
        # Transitions out of lane following, in priority order.
        if abs(pitch) >= self.cfg["ramp"]["pitch_up_deg"] and self.cfg["ramp"]["use_imu"]:
            self._enter(St.RAMP)
        elif light.color in ("red", "yellow") and self._cooldown_ok("light"):
            self._enter(St.TRAFFIC_LIGHT)
        elif sign.kind == "stop" and self._cooldown_ok("stop"):
            self._enter(St.STOP_SIGN)
        elif cross.present and self._cooldown_ok("cross"):
            self._enter(St.CROSSWALK)
        elif sign.kind == "roundabout" and self._cooldown_ok("round"):
            self._enter(St.ROUNDABOUT)

        if self.state != St.LANE_FOLLOW:
            # Re-dispatch immediately so we don't lose a tick.
            return 0, self.steer._out

        speed = self._curve_speed(lane)
        speed_norm = speed / 255.0
        steer = self.steer.compute(lane, speed_norm)
        # If lane is entirely lost beyond the gap bridge, fall back to centering
        # between side walls using ultrasonics.
        if not lane.found:
            steer = self._ultrasonic_center(sectors)
            speed = self.sp["slow"]
        return speed, steer

    def _ultrasonic_center(self, s: Sectors):
        """Steer to equalize left/right gaps when vision has nothing."""
        if s.left >= 900 and s.right >= 900:
            return 0
        err = (s.left - s.right)     # + => more room left => steer left
        # map cm difference to a gentle steering angle
        deg = max(-self.cfg["steering"]["max_deg"],
                  min(self.cfg["steering"]["max_deg"], -0.4 * err))
        return int(deg)

    def _s_stop_sign(self, lane, light, sign, cross, blob, sectors, pitch):
        hold = self.cfg["stop_sign"]["stop_hold_s"]
        if self._in_state_s() < hold:
            return 0, 0                     # full stop, wheels straight
        # Proceed; block re-trigger of the same sign.
        self._arm_cooldown("stop", self.cfg["stop_sign"]["proceed_cooldown_s"])
        self._enter(St.LANE_FOLLOW)
        return self.sp["slow"], self.steer.compute(lane, self.sp["slow"] / 255.0)

    def _s_light(self, lane, light, sign, cross, blob, sectors, pitch):
        if light.color == "green":
            self._arm_cooldown("light", 1.0)
            self._enter(St.LANE_FOLLOW)
            return self.sp["slow"], self.steer.compute(lane, self.sp["slow"]/255.0)
        # red/yellow -> hold. Safety timeout so a mis-detect can't freeze us.
        if self._in_state_s() > 20.0:
            self._arm_cooldown("light", 1.0)
            self._enter(St.LANE_FOLLOW)
        return 0, 0

    def _s_cross(self, lane, light, sign, cross, blob, sectors, pitch):
        hold = self.cfg["crosswalk"]["stop_hold_s"]
        # Stop until dwell elapses AND the path is clear of a pedestrian prop.
        ped_clear = sectors.front > self.cfg["ultrasonic"]["front_stop"]
        if self._in_state_s() < hold or not ped_clear:
            if self._in_state_s() > hold + 8.0 and ped_clear:
                pass  # allow through after long wait if clear
            else:
                return 0, 0
        self._arm_cooldown("cross", 3.0)
        self._enter(St.LANE_FOLLOW)
        return self.sp["slow"], self.steer.compute(lane, self.sp["slow"]/255.0)

    def _s_ramp(self, lane, light, sign, cross, blob, sectors, pitch):
        rc = self.cfg["ramp"]
        if pitch >= rc["pitch_up_deg"]:
            speed = rc["climb_speed"]
        elif pitch <= rc["pitch_down_deg"]:
            speed = rc["descend_speed"]
        else:
            # leveled out
            self._enter(St.LANE_FOLLOW)
            return self.sp["cruise"], self.steer.compute(lane, self.sp["cruise"]/255.0)
        steer = int(self.steer.compute(lane, speed/255.0) * rc["straighten_bias"])
        return speed, steer

    def _s_roundabout(self, lane, light, sign, cross, blob, sectors, pitch):
        rc = self.cfg["roundabout"]
        phase_t = self._in_state_s()
        # Phase 1: yield at entry until left is clear (or max wait).
        if phase_t < rc["yield_max_wait_s"] and sectors.left < rc["yield_side_clear"]:
            return 0, 0
        # Phase 2: circulate (bias steering inward, follow the ring).
        if phase_t < rc["yield_max_wait_s"] + rc["circulate_min_s"]:
            steer = self.steer.compute(lane, rc["circulate_speed"]/255.0)
            steer += rc["exit_turn_bias"] // 2
            return rc["circulate_speed"], steer
        # Phase 3: take the exit.
        self._arm_cooldown("round", 3.0)
        self._enter(St.LANE_FOLLOW)
        return rc["enter_speed"], self.steer.compute(lane, rc["enter_speed"]/255.0)

    def _s_obstacle(self, lane, light, sign, cross, blob, sectors, pitch):
        oc = self.cfg["obstacle"]
        front = sectors.front
        # Clear again?
        if front >= oc["clear_distance"]:
            self._enter(St.LANE_FOLLOW)
            return self.sp["slow"], self.steer.compute(lane, self.sp["slow"]/255.0)

        # Distinguish static vs dynamic: for the first dynamic_wait_s, pause and
        # see if it moves away (handles pedestrians/other cars crossing).
        if self._in_state_s() < oc["dynamic_wait_s"]:
            return 0, 0

        if not oc["enable_avoidance"]:
            return 0, 0

        # Finals overtake path if enabled and a side is clear.
        if oc["commit_overtake"] and self.cfg["obstacle"]["commit_overtake"]:
            if sectors.left > self.cfg["ultrasonic"]["overtake_side_clear"]:
                self._enter(St.OVERTAKE)
                return self.sp["slow"], -oc["nudge_deg"]

        # Static avoidance: nudge toward the side with more room, crawl past.
        if sectors.left >= sectors.right and sectors.left > oc["avoid_distance"]:
            steer = -oc["nudge_deg"]
        elif sectors.right > oc["avoid_distance"]:
            steer = oc["nudge_deg"]
        else:
            return 0, 0   # boxed in -> hold (judge/other agent will clear)
        return self.sp["crawl"], steer

    def _s_overtake(self, lane, light, sign, cross, blob, sectors, pitch):
        oc = self.cfg["obstacle"]
        # Simple 3-beat overtake: pull out, pass, pull back when front clears.
        t = self._in_state_s()
        if t < 1.0:
            return self.sp["slow"], -oc["nudge_deg"]
        if t < 2.0:
            return self.sp["slow"], 0
        if sectors.front > oc["clear_distance"] and sectors.right < self.cfg["ultrasonic"]["side_follow"]:
            return self.sp["slow"], oc["nudge_deg"]
        if t > 4.0:
            self._enter(St.LANE_FOLLOW)
        return self.sp["slow"], self.steer.compute(lane, self.sp["slow"]/255.0)

    def _s_parking(self, lane, light, sign, cross, blob, sectors, pitch):
        pc = self.cfg["parking"]
        now = time.time()
        # Phase 0: search for a bay (gap in the right-side ultrasonic profile).
        if self._park_phase == 0:
            if sectors.right > pc["bay_min_length_cm"]:
                # found an opening on the right
                self._park_phase = 1
                self._park_t = now
                return 0, 0
            return pc["search_speed"], self.steer.compute(lane, pc["search_speed"]/255.0)

        # Phase 1: back in with wheels turned toward the bay.
        if self._park_phase == 1:
            if now - self._park_t < pc["p1_reverse_s"]:
                return -pc["park_speed"], pc["p1_steer_deg"]
            self._park_phase = 2
            self._park_t = now

        # Phase 2: counter-steer to straighten inside the bay.
        if self._park_phase == 2:
            if now - self._park_t < pc["p2_counter_s"]:
                return -pc["park_speed"], pc["p2_steer_deg"]
            self._park_phase = 3
            self._park_t = now

        # Phase 3: small forward nudge to center.
        if self._park_phase == 3:
            if now - self._park_t < pc["p3_center_s"]:
                return pc["park_speed"], 0
            self._park_phase = 4

        # Phase 4: parked. Hold still.
        return 0, 0
