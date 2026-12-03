"""Shared simulation helpers: synthetic bird's-eye renderer + kinematic car."""
import math, os, sys
import numpy as np, cv2, yaml
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from vision import Vision, LaneResult, LightResult, SignResult, CrosswalkResult, BlobResult  # noqa
from navigator import Navigator, Sectors  # noqa

def load_cfg():
    p = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config.yaml")
    return yaml.safe_load(open(p))

class Clock:
    def __init__(self): self.t = 1000.0
    def __call__(self): return self.t
    def tick(self, dt): self.t += dt

BEV_W, BEV_H = 320, 240

def render_bev(cfg, pts_left, pts_right, pose, dash_right=False, gap=None, noise=0.0, bright=1.0,
               glare=False, rng=None, extra=None, line_px=None, more=()):
    """Draw lane lines (world polylines, metres) as seen from the camera at `pose`.
    pose = (x, y, th) of the REAR AXLE. Returns BGR image (BEV_H x BEV_W)."""
    mpp = cfg["lane"]["lane_width_m"] / cfg["lane"]["lane_width_px"]
    x, y, th = pose
    ca = cfg["steering"]["cam_ahead_m"]
    cx, cy = x + ca * math.cos(th), y + ca * math.sin(th)
    fx, fy = math.cos(th), math.sin(th)
    rx, ry = math.sin(th), -math.cos(th)
    img = np.full((BEV_H, BEV_W, 3), int(95 * bright), np.uint8)
    lp = line_px or max(3, int(round(0.02 / mpp)))
    def to_px(P):
        d = P - np.array([cx, cy])
        fwd = d[:, 0] * fx + d[:, 1] * fy
        rgt = d[:, 0] * rx + d[:, 1] * ry
        u = BEV_W / 2.0 + rgt / mpp
        v = (BEV_H - 1) - fwd / mpp
        return np.stack([u, v], 1)
    col = (int(min(255, 235 * bright)),) * 3
    for P, dashed in ((pts_left, False), (pts_right, dash_right)) + tuple((m, False) for m in more):
        if P is None: continue
        px = to_px(P)
        if not dashed:
            seg = px
            ok = np.isfinite(seg).all(axis=1)
            cv2.polylines(img, [seg[ok].astype(np.int32).reshape(-1, 1, 2)], False, col, lp, cv2.LINE_AA)
        else:
            step = max(1, int(0.045 / (np.linalg.norm(np.diff(P, axis=0), axis=1).mean() or 1e-3)))
            for i in range(0, len(px) - step, 2 * step):
                seg = px[i:i + step + 1].astype(np.int32).reshape(-1, 1, 2)
                cv2.polylines(img, [seg], False, col, lp, cv2.LINE_AA)
    if gap is not None:                                  # erase a window (missing markings)
        v0, v1 = gap
        img[v0:v1, :, :] = int(95 * bright)
    if glare:
        yy, xx = np.mgrid[0:BEV_H, 0:BEV_W]
        g = np.exp(-(((xx - 220) ** 2 + (yy - 90) ** 2) / (2 * 40.0 ** 2))) * 90
        img = np.clip(img.astype(np.float32) + g[..., None], 0, 255).astype(np.uint8)
    if extra is not None:
        img = extra(img)
    if noise > 0:
        rng = rng or np.random.default_rng(0)
        img = np.clip(img.astype(np.float32) + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)
    return img

def lane_from_bev(vision, bev):
    hsv = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV)
    rc, frac = vision.seg.segment(hsv)
    return vision.lane.detect(hsv, rc, frac)

# ---------- track geometry (lane CENTRE path, metres) -------------------------------
def arc(cx, cy, r, a0, a1, n=200):
    a = np.linspace(a0, a1, n)
    return np.stack([cx + r * np.cos(a), cy + r * np.sin(a)], 1)

def line(p0, p1, n=100):
    return np.stack([np.linspace(p0[0], p1[0], n), np.linspace(p0[1], p1[1], n)], 1)

def join(*parts):
    out = [parts[0]]
    for p in parts[1:]:
        out.append(p[1:])
    return np.vstack(out)

def oval(L=2.0, R=0.55):
    # counter-clockwise: bottom straight (east), right U-turn, top straight (west), left U-turn
    b = line((0, 0), (L, 0), 160)
    r = arc(L, R, R, -math.pi / 2, math.pi / 2, 160)
    t = line((L, 2 * R), (0, 2 * R), 160)
    l = arc(0, R, R, math.pi / 2, 3 * math.pi / 2, 160)
    return join(b, r, t, l)

def s_curve():
    a = line((0, 0), (0.8, 0), 60)
    b = arc(0.8, 0.6, 0.6, -math.pi / 2, 0, 80)
    c = arc(0.8 + 1.2, 0.6, 0.6, math.pi, math.pi / 2, 80)[::-1]
    c = arc(2.0, 0.6, 0.6, math.pi, math.pi / 2, 80)
    # S: left turn then right turn
    p = join(line((0, 0), (0.8, 0), 60), arc(0.8, 0.6, 0.6, -math.pi / 2, 0.0, 80))
    q = arc(1.4 + 0.6, 0.6, 0.6, math.pi, math.pi / 2, 80)
    return join(p, line(p[-1], p[-1] + (0, 0.3), 20), line(p[-1] + (0, 0.3), (1.4, 1.5), 20), arc(2.0, 1.5, 0.6, math.pi, math.pi / 2, 80), line((2.0, 2.1), (3.0, 2.1), 60))

def roundabout_track(Rr=0.45):
    """Straight in, 180 deg ccw ring (radius Rr) tangent to the approach, exit west from the top."""
    ap = line((-1.2, 0), (0, 0), 90)
    ring = arc(0, Rr, Rr, -math.pi / 2, math.pi / 2, 300)     # bottom -> right -> top
    ex = line((0, 2 * Rr), (-1.2, 2 * Rr), 90)
    return join(ap, ring, ex), len(ap) - 1, len(ap) + len(ring) - 1

def path_len(P, i, j):
    return float(np.sum(np.linalg.norm(np.diff(P[i:j + 1], axis=0), axis=1)))

def offset_path(P, d):
    """Parallel path d metres to the LEFT of the travel direction."""
    t = np.gradient(P, axis=0)
    t /= np.linalg.norm(t, axis=1, keepdims=True) + 1e-9
    n = np.stack([-t[:, 1], t[:, 0]], 1)
    return P + d * n

# ---------- closed loop ------------------------------------------------------------
class Car:
    def __init__(self, cfg, pose):
        self.cfg = cfg
        self.L = cfg["steering"]["wheelbase_m"]
        self.x, self.y, self.th = pose
        self.delta = 0.0                    # actual wheel angle deg
        self.v = 0.0
        self.mps = cfg["speed"]["mps_per_pwm"]

    def step(self, drive, steer_deg, dt, servo_rate=240.0, motor_tau=0.25):
        d = steer_deg - self.delta
        d = max(-servo_rate * dt, min(servo_rate * dt, d))
        self.delta += d
        vt = drive * self.mps
        self.v += (vt - self.v) * min(1.0, dt / motor_tau)
        self.th -= self.v * math.tan(math.radians(self.delta)) / self.L * dt   # + steer = right
        self.x += self.v * math.cos(self.th) * dt
        self.y += self.v * math.sin(self.th) * dt
    @property
    def pose(self): return (self.x, self.y, self.th)

def cross_track(P, car, hint=None, win=60):
    d = np.hypot(P[:, 0] - car.x, P[:, 1] - car.y)
    if hint is not None:
        lo, hi = max(0, hint - 5), min(len(P), hint + win)
        i = lo + int(np.argmin(d[lo:hi]))
    else:
        i = int(np.argmin(d))
    j = min(i + 1, len(P) - 1); k = max(i - 1, 0)
    t = P[j] - P[k]; t = t / (np.linalg.norm(t) + 1e-9)
    n = np.array([-t[1], t[0]])
    return float(np.dot(np.array([car.x, car.y]) - P[i], n)), i   # + = left of path

def drive_track(cfg, P, lane_w=0.35, seconds=60, dt=1/30, start_off=0.0, start_head=0.0,
                dash_right=True, noise=4.0, bright=1.0, glare=False, gaps=None, hooks=None, opposite=False,
                stop_idx=None, vision=None, nav=None, seed=1, left_missing=False, on_tick=None):
    """Drive navigator+lane detector over centre path P. Returns metrics dict."""
    rng = np.random.default_rng(seed)
    vision = vision or Vision(cfg)
    clk = Clock()
    nav = nav or Navigator(cfg, clock=clk)
    nav.clock = clk
    t0 = P[0]; t1 = P[min(5, len(P) - 1)]
    th0 = math.atan2(t1[1] - t0[1], t1[0] - t0[0]) + start_head
    n0 = np.array([-math.sin(th0), math.cos(th0)])
    car = Car(cfg, (t0[0] + start_off * n0[0], t0[1] + start_off * n0[1], th0))
    L_edge = offset_path(P, lane_w / 2)       # left line of our lane
    R_edge = offset_path(P, -lane_w / 2)      # right line
    max_ct, sum_ct, n, lost = 0.0, 0.0, 0, 0
    max_steer_rate, last_steer = 0.0, 0.0
    steers, trace = [], []
    sect = Sectors()
    idx_max = 0
    for k in range(int(seconds / dt)):
        gap = None
        if gaps:
            for (i0, i1) in gaps:
                _, ci = cross_track(P, car, idx_max)
                if i0 <= ci <= i1:
                    gap = (0, 140)
        bev = render_bev(cfg, None if left_missing else L_edge, R_edge, car.pose, dash_right=dash_right,
                         more=((offset_path(P, lane_w * 1.5),) if opposite else ()), gap=gap, noise=noise, bright=bright, glare=glare, rng=rng)
        vision.set_lane_shift(nav._lat_off)
        lane = lane_from_bev(vision, bev)
        sig, lt, cr, bl = SignResult(), LightResult(), CrosswalkResult(), BlobResult()
        if on_tick:
            ov = on_tick(k, car, lane)
            if ov: sig, lt, cr, bl, sect = ov
        drive, steer, st = nav.step(lane, lt, sig, cr, bl, sect)
        car.step(drive, steer, dt)
        clk.tick(dt)
        ct, i = cross_track(P, car, idx_max)
        idx_max = max(idx_max, i)
        max_ct = max(max_ct, abs(ct)); sum_ct += abs(ct); n += 1
        lost += 0 if lane.found else 1
        max_steer_rate = max(max_steer_rate, abs(steer - last_steer)); last_steer = steer
        steers.append(steer)
        trace.append((car.x, car.y, ct, drive, steer, st, nav.sub))
        if i >= len(P) - 4:
            break
    return dict(done=idx_max >= len(P) - 6, max_ct=max_ct, mean_ct=sum_ct / max(1, n), lost_frac=lost / max(1, n),
                t=k * dt, steer_rate=max_steer_rate, trace=trace, progress=idx_max / (len(P) - 1),
                steers=np.array(steers), nav=nav, car=car)
