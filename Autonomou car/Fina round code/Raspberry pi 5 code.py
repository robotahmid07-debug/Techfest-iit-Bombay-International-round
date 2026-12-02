#!/usr/bin/env python3
"""
TechFest autonomous driving - Raspberry Pi 5 brain (classical vision, no deep learning).
  python3 techfest_drive.py --show                  # normal run with debug windows
  python3 techfest_drive.py --show --no-drive       # perception test, wheels never get a speed
  python3 techfest_drive.py --mission route.json    # load the mission from JSON (surprise detours)
Keys in --show: q = quit, p = pause/resume.
"""
import argparse, glob, json, math, socket, sys, threading, time
from collections import Counter, deque
from types import SimpleNamespace as NS
import cv2
import numpy as np
import serial

# =====================================================================
# CONFIG
# =====================================================================
CAM_INDEX = 0
CAM_W, CAM_H, CAM_FPS = 640, 480, 30
HFOV_DEG = 60.0          # Logitech C270 ~60, C920 ~78: used only for distance estimates
CAM_EXPOSURE = None      # e.g. 150 -> manual exposure (lamps keep their colour instead of washing out)
BAUD = 115200
LOOP_HZ = 30

# ---- real-world sizes from the competition docs (cm) ----
LAMP_D_CM = 4.5          # traffic-light lamp diameter
SIGN_CM = 6.0            # sign face (6 x 6 cm)

# ---- lane vision ----
PROC_W = 320
ROI_TOP = 0.50
N_SCAN = 10
NEAR_ROWS = 5
TOPHAT_FRAC = 0.08
MIN_THRESH = 40
BAR_FRAC = 0.45
MAX_LINE_FRAC = 0.14
CAM_OFFSET_PX = 0
DEF_W_BOTTOM, DEF_W_TOP = 0.60, 0.30
MIN_VALID = 2
CALIB_S = 2.0

# ---- steering ----
KP, KF, KD = 1.1, 0.8, 0.12
STEER_STEP = 30
LOST_STOP_S = 1.5
LOST_SPEED = 20

# ---- speeds (percent) per mode ----
MODES = {
    "LANE":       dict(speed=40, follow="CENTER", obs=True,  stop_cm=12, ot=True),
    "CROSSWALK":  dict(speed=25, follow="CENTER", obs=True,  stop_cm=12, ot=False),
    "ROUNDABOUT": dict(speed=30, follow="RIGHT",  obs=True,  stop_cm=12, ot=False),
    "HIGHWAY":    dict(speed=55, follow="CENTER", obs=True,  stop_cm=15, ot=False),
    "RAMP":       dict(speed=45, follow="CENTER", obs=False, stop_cm=4,  ot=False),
    "TUNNEL":     dict(speed=30, follow="CENTER", obs=True,  stop_cm=10, ot=False),
    "CAUTION":    dict(speed=25, follow="CENTER", obs=True,  stop_cm=12, ot=False),
}
MIN_SPEED = 22
CURVE_SLOW = 0.40

# ---- junction maneuvers ----
TURN_SPEED = 26
BAR_STOP_S = 1.0         # pause at a stop line
STOP_HOLD_S = 2.0        # full stop at a stop sign (rulebook: full stop, then proceed)
TURNS = {
    "STRAIGHT": dict(pre=1.3, steer=0,   tmin=0.0, tmax=0.0),
    "LEFT":     dict(pre=0.6, steer=-85, tmin=0.9, tmax=2.4),
    "RIGHT":    dict(pre=0.3, steer=85,  tmin=0.6, tmax=1.7),
}

# ---- perception ----
VOTE_N = 7
# HSV ranges (OpenCV: H 0-179).  TUNE with --show if lighting differs.
RED1, RED2 = ((0, 120, 110), (10, 255, 255)), ((168, 120, 110), (179, 255, 255))
YEL = ((18, 110, 150), (35, 255, 255))
GRN = ((40, 70, 120), (90, 255, 255))
LIGHT_ROI_BOTTOM = 0.75   # lamps are searched in the upper 75 % of the image
LAMP_MIN_AREA, LAMP_MAX_AREA = 30, 30000
LAMP_MIN_CIRC, LAMP_MIN_FILL = 0.70, 0.62
SIGN_MIN_AREA = 250
STOP_SIGN_D = 30          # cm: stop when the sign face is this close (stop line also triggers)
SIGN_SLOW_D, SIGN_SPEED = 70, 25
CLASSIFY_MAX_CM = 110     # only classify what is in front when the sonar sees something
FG_SAT, FG_MIN_V, FG_DV = 70, 60, 70   # "not road" thresholds
FG_MIN_AREA = 250
PED_ASPECT = 1.25         # blob height / width >= this -> pedestrian (tall & narrow)

# ---- obstacles / pedestrians ----
SLOW_START = 90
STOP_D = 28
PED_STOP_D = 35
PED_NO_OT_S = 6.0
BLOCK_S = 2.0
BLOCK_VAR = 4
ALLOW_OVERTAKE = True
BAR_NO_OT_S = 6.0
OT_COOLDOWN = 8.0
REVERSE_FIRST = True
OT_REV_T, OT_REV_SPEED = 0.5, 28
OT_STEER, OT_SPEED = 90, 28
OT_OUT_MIN, OT_OUT_MAX, OT_CLEAR_CM = 0.5, 1.6, 55
OT_PASS_MIN, OT_PASS_MAX, OT_SEEN_CM, OT_CLEAR_HOLD = 1.8, 3.5, 45, 0.6

# ---- traffic light logic ----
LIGHT_UNKNOWN_GO_S = 6.0   # no readable light for this long -> go (avoid deadlock)
LIGHT_MAX_WAIT = 60.0

# =====================================================================
# MISSION  (template - replace with the real route order, or use --mission file.json)
#   FOLLOW    mode=<MODES key>, until = "BAR" | "SIGN" | seconds   (optional: hold=<s>)
#             "BAR"  = stop at the stop line / crosswalk bar, pause BAR_STOP_S
#             "SIGN" = stop at a stop sign (or its line), hold STOP_HOLD_S, then continue
#   TURN      dir = LEFT | RIGHT | STRAIGHT   (put it right after a BAR/SIGN step)
#   BLIND     speed, until=<seconds>: straight, no lane logic (start / over the chessboard)
#   WAIT_LIGHT / STOP
# =====================================================================
MISSION = [
    dict(do="WAIT_LIGHT"),                                  # light at the start point
    dict(do="BLIND",  speed=30, until=2.5),
    dict(do="FOLLOW", mode="LANE", until="SIGN"),           # stop-sign intersection
    dict(do="TURN",   dir="RIGHT"),
    dict(do="FOLLOW", mode="CROSSWALK", until=6.0),         # pedestrian crossing
    dict(do="FOLLOW", mode="LANE", until="BAR"),            # traffic-light intersection
    dict(do="WAIT_LIGHT"),
    dict(do="TURN",   dir="STRAIGHT"),
    dict(do="FOLLOW", mode="ROUNDABOUT", until=9.0),
    dict(do="FOLLOW", mode="LANE", until="BAR"),
    dict(do="TURN",   dir="LEFT"),
    dict(do="FOLLOW", mode="RAMP", until=2.0),
    dict(do="FOLLOW", mode="HIGHWAY", until=15.0),
    dict(do="FOLLOW", mode="TUNNEL", until=6.0),
    dict(do="FOLLOW", mode="LANE", until=999),
]
MISSION_LOOP = False


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


# =====================================================================
# SERIAL LINK TO THE NANO
# =====================================================================
class NanoLink:
    def __init__(self, port=None, baud=BAUD):
        self.port, self.baud = port, baud
        self.ser = None
        self.front = self.left = self.right = 400
        self.pct = 0
        self.flags = 0
        self.t_rx = 0.0
        self.lock = threading.Lock()
        self.running = True
        threading.Thread(target=self._rx_loop, daemon=True).start()

    def _find_port(self):
        if self.port:
            return self.port
        c = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
        return c[0] if c else None

    def _open(self):
        p = self._find_port()
        if not p:
            return False
        try:
            s = serial.Serial(p, self.baud, timeout=0.05, write_timeout=0.1)
            time.sleep(2.0)                      # Nano resets when the port opens
            s.reset_input_buffer()
            self.ser = s
            print(f"[nano] connected on {p}")
            return True
        except (serial.SerialException, OSError) as e:
            print(f"[nano] open failed: {e}")
            return False

    def _close(self):
        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        self.ser = None

    def _rx_loop(self):
        while self.running:
            if self.ser is None:
                if not self._open():
                    time.sleep(1.0)
                    continue
            try:
                line = self.ser.readline().decode("ascii", errors="ignore").strip()
            except (serial.SerialException, OSError, AttributeError):
                self._close()
                continue
            if line.startswith("S,"):
                try:
                    f, l, r, pct, fl = (int(x) for x in line.split(",")[1:6])
                    with self.lock:
                        self.front, self.left, self.right = f, l, r
                        self.pct, self.flags = pct, fl
                        self.t_rx = time.monotonic()
                except (ValueError, IndexError):
                    pass

    def send(self, steer, speed, stop_cm):
        ser = self.ser
        if ser is None:
            return
        try:
            ser.write(f"D,{int(steer)},{int(speed)},{int(stop_cm)}\n".encode())
        except (serial.SerialException, OSError):
            self._close()

    def dist(self):
        with self.lock:
            return self.front, self.left, self.right, time.monotonic() - self.t_rx

    def close(self):
        for _ in range(3):
            self.send(0, 0, 12)
            time.sleep(0.03)
        self.running = False
        self._close()


# =====================================================================
# CAMERA
# =====================================================================
class Camera:
    def __init__(self):
        self.frame, self.t = None, 0.0
        self.lock = threading.Lock()
        self.running = True
        threading.Thread(target=self._run, daemon=True).start()

    def _open(self):
        cap = cv2.VideoCapture(CAM_INDEX, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAM_W)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAM_H)
        cap.set(cv2.CAP_PROP_FPS, CAM_FPS)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if CAM_EXPOSURE is not None:
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)      # 1 = manual on V4L2
            cap.set(cv2.CAP_PROP_EXPOSURE, CAM_EXPOSURE)
        return cap

    def _run(self):
        cap = self._open()
        while self.running:
            ok, f = cap.read() if cap.isOpened() else (False, None)
            if not ok:
                cap.release()
                time.sleep(0.5)
                cap = self._open()
                continue
            with self.lock:
                self.frame, self.t = f, time.monotonic()

    def get(self):
        with self.lock:
            if self.frame is None:
                return None, 999.0
            return self.frame, time.monotonic() - self.t


# =====================================================================
# TRAFFIC LIGHT UDP LISTENER (verify the message format with the organisers!)
# =====================================================================
class LightMonitor:
    def __init__(self, port):
        self.state, self.t = "UNKNOWN", 0.0
        if port:
            threading.Thread(target=self._run, args=(port,), daemon=True).start()

    def _run(self, port):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(("", port))
        s.settimeout(1.0)
        while True:
            try:
                data, _ = s.recvfrom(1024)
            except socket.timeout:
                continue
            txt = data.decode(errors="ignore").lower()
            if "red" in txt:
                self.state = "RED"
            elif "green" in txt:
                self.state = "GREEN"
            elif "yellow" in txt:
                self.state = "YELLOW"
            self.t = time.monotonic()

    def get(self):
        return self.state, (time.monotonic() - self.t if self.t else 999.0)


# =====================================================================
# PERCEPTION: traffic light, stop sign, pedestrian vs obstacle (shape/colour rules)
# =====================================================================
class Perception:
    def __init__(self):
        self.k3 = np.ones((3, 3), np.uint8)
        self.k5 = np.ones((5, 5), np.uint8)
        self.k7 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        self.lh = deque(maxlen=VOTE_N)     # light states
        self.sh = deque(maxlen=3)          # stop-sign distances
        self.ph = deque(maxlen=VOTE_N)     # front classification

    @staticmethod
    def _rng(hsv, r):
        return cv2.inRange(hsv, np.array(r[0], np.uint8), np.array(r[1], np.uint8))

    @staticmethod
    def _overlap(a, b):
        ax, ay, aw, ah = a
        bx, by, bw, bh = b
        return not (ax + aw < bx or bx + bw < ax or ay + ah < by or by + bh < ay)

    # ---- stop sign: red, ~square, octagon-ish fill, white lettering across the middle ----
    def _signs(self, hsv, red, f):
        m = cv2.morphologyEx(red, cv2.MORPH_CLOSE, self.k5)
        out = []
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in cnts:
            a = cv2.contourArea(c)
            if a < SIGN_MIN_AREA:
                continue
            x, y, bw, bh = cv2.boundingRect(c)
            if not 0.75 <= bw / float(bh) <= 1.33 or a / float(bw * bh) < 0.60:
                continue
            filled = np.zeros((bh, bw), np.uint8)
            cv2.drawContours(filled, [c - np.array([[x, y]])], -1, 255, -1)
            sub = hsv[y:y + bh, x:x + bw]
            white = (sub[..., 1] < 80) & (sub[..., 2] > 150) & (filled > 0)
            frac = white.sum() / float(max(1, (filled > 0).sum()))
            if frac < 0.05:
                continue
            ys, xs = np.where(white)
            if (xs.max() - xs.min() + 1) / float(bw) < 0.45:      # lettering must span the face
                continue
            d = f * SIGN_CM / ((bw + bh) / 2.0)
            out.append((d, (x, y, bw, bh)))
        return out

    # ---- traffic light lamp: bright, saturated, circular, about 4.5 cm ----
    def _lights(self, hsv, red, sign_boxes, f, w, h):
        masks = {"RED": red, "YELLOW": self._rng(hsv, YEL), "GREEN": self._rng(hsv, GRN)}
        limit = int(h * LIGHT_ROI_BOTTOM)
        best = None
        for name, m in masks.items():
            m = m.copy()
            m[limit:] = 0
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, self.k3)
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, self.k5)
            cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in cnts:
                a = cv2.contourArea(c)
                if not LAMP_MIN_AREA <= a <= LAMP_MAX_AREA:
                    continue
                x, y, bw, bh = cv2.boundingRect(c)
                if not 0.7 <= bw / float(bh) <= 1.4 or a / float(bw * bh) < LAMP_MIN_FILL:
                    continue
                per = cv2.arcLength(c, True)
                if 4 * math.pi * a / (per * per + 1e-6) < LAMP_MIN_CIRC:
                    continue
                if name == "RED" and any(self._overlap((x, y, bw, bh), sb) for sb in sign_boxes):
                    continue
                cx = x + bw / 2.0
                score = a * (1.0 - 0.5 * abs(cx - w / 2.0) / (w / 2.0))   # big + central wins
                if best is None or score > best[0]:
                    best = (score, name, f * LAMP_D_CM / ((bw + bh) / 2.0), (x, y, bw, bh))
        return best

    # ---- what is in front? tall & narrow -> pedestrian, otherwise obstacle ----
    def _front(self, frame, front_cm, w):
        if front_cm > CLASSIFY_MAX_CM:
            return None, None
        sm = cv2.resize(frame, (320, 240))
        hsv = cv2.cvtColor(sm, cv2.COLOR_BGR2HSV)
        y0, y1, x0, x1 = int(240 * 0.40), int(240 * 0.88), int(320 * 0.22), int(320 * 0.78)
        roi = hsv[y0:y1, x0:x1]
        S, V = roi[..., 1].astype(np.int16), roi[..., 2].astype(np.int16)
        road_v = np.percentile(V, 25)
        fg = (((S > FG_SAT) & (V > FG_MIN_V)) | (V > road_v + FG_DV)).astype(np.uint8) * 255
        fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, self.k7)    # removes thin lane lines
        cnts, _ = cv2.findContours(fg, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not cnts:
            return "NONE", None
        c = max(cnts, key=cv2.contourArea)
        if cv2.contourArea(c) < FG_MIN_AREA:
            return "NONE", None
        x, y, bw, bh = cv2.boundingRect(c)
        kind = "PEDESTRIAN" if bh >= PED_ASPECT * bw else "OBSTACLE"
        s = w / 320.0
        return kind, (int((x + x0) * s), int((y + y0) * s), int(bw * s), int(bh * s))

    def run(self, frame, front_cm):
        h, w = frame.shape[:2]
        f = (CAM_W / 2.0) / math.tan(math.radians(HFOV_DEG / 2.0)) * (w / float(CAM_W))
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
        red = cv2.bitwise_or(self._rng(hsv, RED1), self._rng(hsv, RED2))
        dbg = []

        signs = self._signs(hsv, red, f)
        self.sh.append(min(s[0] for s in signs) if signs else None)
        seen = [d for d in self.sh if d is not None]
        sign_d = min(seen) if len(seen) >= 2 else None
        for d, b in signs:
            dbg.append((f"STOP {d:.0f}cm", b, (0, 0, 255)))

        lamp = self._lights(hsv, red, [b for _, b in signs], f, w, h)
        self.lh.append(lamp[1] if lamp else None)
        votes = Counter(s for s in self.lh if s)
        light_state, light_d = "UNKNOWN", None
        if votes:
            st, n = votes.most_common(1)[0]
            if n >= 3:
                light_state = st
                light_d = lamp[2] if lamp and lamp[1] == st else None
        if lamp:
            dbg.append((f"{lamp[1]} {lamp[2]:.0f}cm", lamp[3], (0, 255, 255)))

        kind, box = self._front(frame, front_cm, w)
        self.ph.append(kind)
        pv = Counter(k for k in self.ph if k)
        fkind = None
        if pv:
            k, n = pv.most_common(1)[0]
            if n >= 3 and k != "NONE":
                fkind = k
        if box:
            dbg.append((kind, box, (0, 255, 0)))
        return NS(light_state=light_state, light_d=light_d, sign_d=sign_d, kind=fkind, dbg=dbg)


EMPTY_P = NS(light_state="UNKNOWN", light_d=None, sign_d=None, kind=None, dbg=[])


# =====================================================================
# LANE DETECTOR
# =====================================================================
def runs(row):
    d = np.diff(np.concatenate(([0], row.astype(np.int8), [0])))
    return list(zip(np.where(d == 1)[0], np.where(d == -1)[0]))


class LaneDetector:
    def __init__(self):
        self.W = PROC_W
        self.H = int(PROC_W * CAM_H / CAM_W)
        self.y0 = int(self.H * ROI_TOP)
        self.rows = np.linspace(self.H - 4, self.y0 + 4, N_SCAN).astype(int)
        k = int(self.W * TOPHAT_FRAC) | 1
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
        self.k3 = np.ones((3, 3), np.uint8)
        self.ref = self.W / 2 + CAM_OFFSET_PX
        self.width = [None] * NEAR_ROWS
        self.samples = [[] for _ in range(NEAR_ROWS)]
        self.learning = False
        self.debug = False

    def default_w(self, y):
        frac = (y - self.y0) / float(self.H - self.y0)
        return self.W * (DEF_W_TOP + (DEF_W_BOTTOM - DEF_W_TOP) * frac)

    def exp_w(self, i):
        y = self.rows[i]
        if i < NEAR_ROWS and self.width[i] is not None:
            return self.width[i]
        b = NEAR_ROWS - 1
        if self.width[b] is not None:
            return self.width[b] * self.default_w(y) / self.default_w(self.rows[b])
        return self.default_w(y)

    def finish_learning(self):
        n = 0
        for i in range(NEAR_ROWS):
            if len(self.samples[i]) >= 8:
                self.width[i] = float(np.median(self.samples[i]))
                n += 1
        self.learning = False
        return n

    def process(self, frame, follow="CENTER"):
        W, H, y0, ref = self.W, self.H, self.y0, self.ref
        small = cv2.resize(frame, (W, H), interpolation=cv2.INTER_AREA)
        gray = cv2.GaussianBlur(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY), (5, 5), 0)
        roi = gray[y0:, :]
        th = cv2.morphologyEx(roi, cv2.MORPH_TOPHAT, self.kernel)
        otsu, _ = cv2.threshold(th, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        _, bw = cv2.threshold(th, max(otsu, MIN_THRESH), 255, cv2.THRESH_BINARY)
        bw = cv2.morphologyEx(bw, cv2.MORPH_OPEN, self.k3)

        pts, bars = [], []
        for i, y in enumerate(self.rows):
            ry = y - y0
            row = bw[max(ry - 1, 0):ry + 2, :].max(axis=0) > 0
            cents, isbar = [], False
            for s, e in runs(row):
                w = e - s
                if w >= BAR_FRAC * W:
                    isbar = True
                elif 2 <= w <= MAX_LINE_FRAC * W:
                    cents.append((s + e) / 2.0)
            bars.append(isbar)
            if isbar:
                continue
            exp = self.exp_w(i)
            left = [c for c in cents if c < ref]
            right = [c for c in cents if c >= ref]
            lx = max(left) if left else None
            rx = min(right) if right else None
            xc, q = None, 0
            if lx is not None and rx is not None:
                wpx = rx - lx
                if self.learning and i < NEAR_ROWS and 0.15 * W < wpx < 0.95 * W:
                    self.samples[i].append(wpx)
                    xc, q = (lx + rx) / 2.0, 2
                elif 0.7 * exp <= wpx <= 1.4 * exp:
                    q = 2
                    xc = rx - exp / 2.0 if follow == "RIGHT" else (lx + rx) / 2.0
                    if i < NEAR_ROWS and self.width[i] is not None:
                        self.width[i] = 0.98 * self.width[i] + 0.02 * wpx
                else:
                    xc = lx + exp / 2.0 if (ref - lx) < (rx - ref) else rx - exp / 2.0
                    q = 1
            elif lx is not None and (ref - lx) <= exp:
                xc, q = lx + exp / 2.0, 1
            elif rx is not None and (rx - ref) <= exp:
                xc, q = rx - exp / 2.0, 1
            if xc is not None:
                pts.append((i, y, xc, q))

        near = [p[2] for p in pts if p[0] < NEAR_ROWS]
        far = [p[2] for p in pts if p[0] >= NEAR_ROWS]
        half = W / 2.0
        res = NS(
            en=(np.mean(near) - ref) / half if near else None,
            ef=(np.mean(far) - ref) / half if far else None,
            nvalid=len(pts), conf=len(pts) / float(N_SCAN),
            both=sum(1 for p in pts if p[3] == 2),
            bar_close=sum(bars[:4]) >= 2, bar_any=any(bars), dbg=None)
        if self.debug:
            d = small.copy()
            cv2.line(d, (0, y0), (W, y0), (255, 0, 0), 1)
            cv2.line(d, (int(ref), y0), (int(ref), H), (0, 255, 255), 1)
            for i, y, xc, q in pts:
                cv2.circle(d, (int(xc), int(y)), 3, (0, 255, 0) if q == 2 else (0, 165, 255), -1)
            for i, y in enumerate(self.rows):
                if bars[i]:
                    cv2.line(d, (0, int(y)), (W, int(y)), (0, 0, 255), 1)
            d[y0:, :, 1] = np.maximum(d[y0:, :, 1], bw)
            res.dbg = d
        return res


# =====================================================================
# DRIVER: mission state machine + modes + obstacle / pedestrian / light logic
# =====================================================================
class Driver:
    def __init__(self, link, lights, mission):
        self.link, self.lights, self.mission = link, lights, mission
        self.idx = 0
        self.state = "FOLLOW"
        self.t_step = self.t_state = time.monotonic()
        self.steer, self.prev_e, self.prev_t = 0.0, None, time.monotonic()
        self.lost_since = None
        self.ignore_bar_until, self.last_bar_t, self.bar_frames = 0.0, -99.0, 0
        self.block_t0, self.bmin, self.bmax = None, 0, 0
        self.ot_cool, self.ot_t, self.ped_t = 0.0, 0.0, -99.0
        self.seen, self.clear_t = False, None
        self.last_now = time.monotonic()
        self.hold, self.unk_since = BAR_STOP_S, None
        self.label = ""

    def cur(self):
        return self.mission[self.idx] if self.idx < len(self.mission) else None

    def follow_mode(self):
        s = self.cur()
        if s and s["do"] == "FOLLOW":
            return MODES[s.get("mode", "LANE")]["follow"]
        return "CENTER"

    def next_step(self, now):
        self.idx += 1
        if self.idx >= len(self.mission) and MISSION_LOOP:
            self.idx = 0
        self.t_step = now
        self._go("FOLLOW", now)
        self.prev_e = None
        self.unk_since = None

    def _go(self, state, now):
        self.state, self.t_state = state, now

    def _out(self, steer, speed, stop_cm, label):
        self.label = label
        return int(clamp(steer, -100, 100)), int(clamp(speed, -100, 100)), int(stop_cm), label

    def _lane_steer(self, L, now):
        dt = max(now - self.prev_t, 1e-3)
        self.prev_t = now
        if L.nvalid >= MIN_VALID:
            en = L.en if L.en is not None else L.ef
            ef = L.ef if L.ef is not None else en
            d = 0.0 if self.prev_e is None else clamp((en - self.prev_e) / dt, -3, 3)
            self.prev_e = en
            raw = clamp(100 * (KP * en + KF * ef + KD * d), -100, 100)
            target = 0.55 * raw + 0.45 * self.steer
            self.steer += clamp(target - self.steer, -STEER_STEP, STEER_STEP)
            self.lost_since = None
            return self.steer, "OK"
        if self.lost_since is None:
            self.lost_since = now
        self.steer *= 0.98
        return self.steer, ("HOLD" if now - self.lost_since < LOST_STOP_S else "LOST")

    def light_state(self, P):
        s, age = self.lights.get()          # UDP broadcast wins when it is alive
        if s != "UNKNOWN" and age < 2.0:
            return s
        return P.light_state

    # ---------- main entry ----------
    def step(self, L, P, now):
        f, lft, rgt, age = self.link.dist()
        dt = now - self.last_now
        self.last_now = now
        step = self.cur()
        if step is None or step["do"] == "STOP":
            return self._out(0, 0, 12, "DONE")
        if age > 0.6:
            return self._out(0, 0, 12, "NO_NANO")
        if self.state.startswith("OT_"):
            return self._overtake(L, now, f, lft, rgt)
        do = step["do"]
        if do == "BLIND":
            if now - self.t_step >= step["until"]:
                self.next_step(now)
            return self._out(0, 0 if f < STOP_D else step.get("speed", 30), 10, "BLIND")
        if do == "WAIT_LIGHT":
            if self.state != "LIGHT":
                self._go("LIGHT", now)
                self.unk_since = None
            s = self.light_state(P)
            waited = now - self.t_state
            if s == "UNKNOWN":
                if self.unk_since is None:
                    self.unk_since = now
            else:
                self.unk_since = None
            if (s == "GREEN" or waited > LIGHT_MAX_WAIT
                    or (self.unk_since is not None and now - self.unk_since > LIGHT_UNKNOWN_GO_S)):
                self.next_step(now)
            return self._out(0, 0, 12, "LIGHT_" + s)
        if do == "TURN":
            return self._turn(L, now, f, dt, step)
        return self._follow(L, P, now, f, step, MODES[step.get("mode", "LANE")])

    # ---------- FOLLOW ----------
    def _follow(self, L, P, now, f, step, mode):
        if self.state == "BAR_STOP":
            if now - self.t_state >= self.hold:
                self.next_step(now)
            return self._out(0, 0, mode["stop_cm"], "STOP_HOLD")

        until = step.get("until")
        self.bar_frames = self.bar_frames + 1 if (L.bar_close and abs(self.steer) < 50) else 0
        bar_hit = self.bar_frames >= 2 and now >= self.ignore_bar_until
        sign_hit = until == "SIGN" and P.sign_d is not None and P.sign_d <= STOP_SIGN_D
        if bar_hit:
            self.last_bar_t = now
        if until in ("BAR", "SIGN") and (bar_hit or sign_hit):
            self.hold = step.get("hold", STOP_HOLD_S if until == "SIGN" else BAR_STOP_S)
            self._go("BAR_STOP", now)
            return self._out(0, 0, mode["stop_cm"], "STOP_HOLD")
        if bar_hit:
            self.ignore_bar_until = now + 1.0

        steer, status = self._lane_steer(L, now)
        speed = max(mode["speed"] * (1 - CURVE_SLOW * abs(steer) / 100.0), MIN_SPEED)
        label = step.get("mode", "LANE") + ("/CURVE" if abs(steer) > 55 else "")
        if L.bar_any:
            speed = min(speed, 28)
        if P.sign_d is not None and P.sign_d < SIGN_SLOW_D:
            speed = min(speed, SIGN_SPEED)
            label = "SIGN_APPROACH"
        if status == "HOLD":
            speed = min(speed, LOST_SPEED)
        elif status == "LOST":
            speed, label = 0, "LOST"

        if mode["obs"]:
            speed, action = self._obstacle(f, P, speed, now, mode, step)
            if action == "OVERTAKE":
                self._go("OT_REV" if REVERSE_FIRST else "OT_OUT", now)
                self.seen, self.clear_t = False, None
                return self._out(0, 0, 0, "OT_START")
            if action == "WAIT":
                label = "WAIT_PED" if P.kind == "PEDESTRIAN" else "WAIT_OBS"

        if isinstance(until, (int, float)) and now - self.t_step >= until:
            self.next_step(now)
        return self._out(steer, speed, mode["stop_cm"], label)

    def _obstacle(self, f, P, speed, now, mode, step):
        ped = P.kind == "PEDESTRIAN"
        if ped:
            self.ped_t = now
        stop_d = PED_STOP_D if ped else STOP_D
        slow = max(SLOW_START, stop_d + 30)
        if f >= slow:
            self.block_t0 = None
            return speed, None
        if f > stop_d:
            self.block_t0 = None
            return max(MIN_SPEED, speed * (f - stop_d) / float(slow - stop_d)), None
        if self.block_t0 is None:
            self.block_t0, self.bmin, self.bmax = now, f, f
        else:
            self.bmin, self.bmax = min(self.bmin, f), max(self.bmax, f)
        if self.bmax - self.bmin > BLOCK_VAR:            # it moved -> keep waiting, reset timer
            self.block_t0, self.bmin, self.bmax = now, f, f
        can_ot = (ALLOW_OVERTAKE and mode["ot"] and step.get("overtake", True) and not ped
                  and now > self.ot_cool and now - self.last_bar_t > BAR_NO_OT_S
                  and now - self.ped_t > PED_NO_OT_S)
        if can_ot and now - self.block_t0 >= BLOCK_S:
            return 0, "OVERTAKE"
        return 0, "WAIT"

    # ---------- TURN ----------
    def _turn(self, L, now, f, dt, step):
        cfg = TURNS[step["dir"]]
        if self.state != "TURN":
            self._go("TURN", now)
        if f < STOP_D:
            self.t_state += dt
            return self._out(0, 0, 10, "TURN_WAIT")
        t = now - self.t_state
        if t < cfg["pre"]:
            return self._out(0, TURN_SPEED, 10, "TURN_PRE")
        tt = t - cfg["pre"]
        if cfg["tmax"] <= 0:
            done = True
        else:
            done = (tt >= cfg["tmin"] and L.conf >= 0.5 and L.both >= 3) or tt >= cfg["tmax"]
        if done:
            self.ignore_bar_until = now + 2.0
            self.steer = 0.0
            self.next_step(now)
            return self._out(0, TURN_SPEED, 10, "TURN_END")
        return self._out(cfg["steer"], TURN_SPEED, 10, "TURNING_" + step["dir"])

    # ---------- OVERTAKE ----------
    def _overtake(self, L, now, f, lft, rgt):
        st, t, S = self.state, now - self.t_state, OT_STEER
        if st == "OT_REV":
            if t >= OT_REV_T:
                self._go("OT_OUT", now)
            return self._out(0, -OT_REV_SPEED, 0, "OT_REV")
        if st == "OT_OUT":
            if (t >= OT_OUT_MIN and f > OT_CLEAR_CM) or t >= OT_OUT_MAX:
                self.ot_t = t
                self._go("OT_STR", now)
            return self._out(-S, OT_SPEED, 6, "OT_OUT")
        if st == "OT_STR":
            if t >= self.ot_t:
                self._go("OT_PASS", now)
            return self._out(S, OT_SPEED, 6, "OT_STR")
        if st == "OT_PASS":
            if rgt < OT_SEEN_CM:
                self.seen, self.clear_t = True, None
            elif self.seen and self.clear_t is None:
                self.clear_t = now
            done = ((self.seen and self.clear_t is not None and now - self.clear_t >= OT_CLEAR_HOLD)
                    or t >= OT_PASS_MAX or (not self.seen and t >= OT_PASS_MIN))
            if done:
                self._go("OT_BACK", now)
            steer = self._lane_steer(L, now)[0] if L.conf >= 0.5 else 0
            return self._out(steer, OT_SPEED, 8, "OT_PASS")
        if st == "OT_BACK":
            if t >= self.ot_t:
                self._go("OT_ALIGN", now)
            return self._out(S, OT_SPEED, 8, "OT_BACK")
        if st == "OT_ALIGN":
            if t >= self.ot_t:
                self.ot_cool = now + OT_COOLDOWN
                self.ignore_bar_until = now + 1.0
                self.steer, self.prev_e = 0.0, None
                self._go("FOLLOW", now)
            return self._out(-S, OT_SPEED, 8, "OT_ALIGN")
        self._go("FOLLOW", now)
        return self._out(0, 0, 12, "OT_ERR")


# =====================================================================
# MAIN
# =====================================================================
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--show", action="store_true")
    ap.add_argument("--no-drive", action="store_true", help="never send a non-zero speed")
    ap.add_argument("--no-calib", action="store_true")
    ap.add_argument("--udp-port", type=int, default=0, help="traffic-light UDP port (0 = off)")
    ap.add_argument("--mission", help="JSON file with the mission list (same keys as MISSION)")
    args = ap.parse_args()

    mission = MISSION
    if args.mission:
        with open(args.mission) as fh:
            mission = json.load(fh)
        print(f"[mission] loaded {len(mission)} steps from {args.mission}")

    link, cam = NanoLink(args.port), Camera()
    lane, perc, lights = LaneDetector(), Perception(), LightMonitor(args.udp_port)
    lane.debug = args.show
    drv = Driver(link, lights, mission)

    t0 = time.monotonic()
    while cam.get()[0] is None:
        if time.monotonic() - t0 > 10:
            sys.exit("No camera frames - check CAM_INDEX / USB.")
        time.sleep(0.1)
    t0 = time.monotonic()
    while link.dist()[3] > 0.5:
        if time.monotonic() - t0 > 15:
            print("[warn] no telemetry from the Nano yet - car stays stopped until it arrives")
            break
        time.sleep(0.1)

    input("Put the car in its lane on the start rectangle, then press ENTER ... ")
    if not args.no_calib:
        lane.learning = True
        t0 = time.monotonic()
        while time.monotonic() - t0 < CALIB_S:
            fr, _ = cam.get()
            lane.process(fr, "CENTER")
            time.sleep(0.03)
        n = lane.finish_learning()
        print(f"[lane] learned lane width on {n}/{NEAR_ROWS} near scanlines"
              + ("" if n else "  (using defaults - check the camera sees both lines)"))
    print("GO in 1 s ...")
    time.sleep(1.0)
    drv.t_step = drv.t_state = time.monotonic()

    period, paused = 1.0 / LOOP_HZ, False
    try:
        while True:
            tl = time.monotonic()
            fr, age = cam.get()
            f_cm = link.dist()[0]
            if fr is None or age > 0.5:
                steer, speed, stop_cm, label = 0, 0, 12, "NO_CAM"
                dbg, P = None, EMPTY_P
            else:
                L = lane.process(fr, drv.follow_mode())
                P = perc.run(fr, f_cm)
                steer, speed, stop_cm, label = drv.step(L, P, tl)
                dbg = L.dbg
            if args.no_drive or paused:
                speed = 0
            link.send(steer, speed, stop_cm)

            if args.show and dbg is not None:
                f, l, r, _ = link.dist()
                cv2.putText(dbg, f"{label} st={steer} sp={speed}", (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
                cv2.putText(dbg, f"F{f} L{l} R{r}", (4, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
                cv2.imshow("lane", dbg)
                pv = fr.copy()
                for text, (x, y, w, h), col in P.dbg:
                    cv2.rectangle(pv, (x, y), (x + w, y + h), col, 2)
                    cv2.putText(pv, text, (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)
                cv2.putText(pv, f"light={P.light_state} sign={P.sign_d} front={P.kind}", (6, 16),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
                cv2.imshow("perception", pv)
                k = cv2.waitKey(1) & 0xFF
                if k == ord("q"):
                    break
                if k == ord("p"):
                    paused = not paused
            dt = time.monotonic() - tl
            if dt < period:
                time.sleep(period - dt)
    except KeyboardInterrupt:
        pass
    finally:
        link.close()
        cam.running = False
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
