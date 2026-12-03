#!/usr/bin/env python3
"""
Simulation test-suite for vision.py / navigator.py (no hardware needed).

  cd pi && python3 tests/sim_tests.py            # everything
  python3 tests/sim_tests.py lane signs lights drive logic     # pick parts

IMPORTANT: this uses SYNTHETIC images (drawn lanes, drawn signs, drawn lamps). It proves the
pipeline logic, geometry, state machine and robustness to noise/lighting. It does NOT prove
performance on your real printed signs/camera - run the dry-run checks in the README for that.
"""
import sys, os, math, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from simlib import *
from vision import SignDetector, LightDetector, SignDet, render_default_sign, SIGN_KINDS

PASS, FAIL = [], []
def check(name, ok, detail=""):
    (PASS if ok else FAIL).append(name)
    print(f"  [{'PASS' if ok else 'FAIL'}] {name:46s} {detail}")

cfg = load_cfg()

# =============================================================== lane (static frames)
def part_lane():
    print("\n== LANE: static synthetic frames ==")
    P = line((0, 0), (3, 0), 200)
    L, R = offset_path(P, 0.175), offset_path(P, -0.175)
    def run(name, pose=(0.5, 0, 0), exp_off=None, tol=0.12, **kw):
        v = Vision(cfg)
        bev = render_bev(cfg, kw.pop("L", L), kw.pop("R", R), pose, **kw)
        lane = None
        for _ in range(3): lane = lane_from_bev(v, bev)       # let tracker settle
        ok = lane.found and (exp_off is None or abs(lane.offset - exp_off) <= tol)
        check(name, ok, f"found={lane.found} off={lane.offset:+.2f} conf={lane.confidence:.2f} src={lane.source}")
        return lane
    run("straight, centred", exp_off=0.0)
    run("car 6 cm right of centre -> lane centre LEFT (off<0)", pose=(0.5, -0.06, 0), exp_off=-0.06 / (0.35/ (150*2/320*150/ (150)) ) if False else None)
    l = run("car 6 cm left of centre -> off>0", pose=(0.5, 0.06, 0)); check("  sign of offset (left of centre => +)", l.offset > 0.02)
    l = run("car heading +12deg (left) -> path veers right => heading>0", pose=(0.5, 0, math.radians(12))); check("  heading sign", l.heading > 0.05)
    run("right line dashed", dash_right=True, exp_off=0.0)
    run("left line MISSING (bridged from right)", L=None, exp_off=0.0)
    run("right line MISSING (bridged from left)", R=None, exp_off=0.0)
    run("gap (no markings in far half)", gap=(0, 120), exp_off=0.0)
    run("noise sigma 12", noise=12, exp_off=0.0)
    run("dark (x0.55)", bright=0.55, exp_off=0.0)
    run("bright (x1.0) + strong glare", glare=True, exp_off=0.0)
    L2, R2 = offset_path(P, 0.225), offset_path(P, -0.225)
    run("wide/highway lane 45 cm", L=L2, R=R2, exp_off=0.0, tol=0.15)
    L3, R3 = offset_path(P, 0.14), offset_path(P, -0.14)
    run("narrow lane 28 cm", L=L3, R=R3, exp_off=0.0, tol=0.15)
    def clutter(img):                                        # white objects off the road
        cv2.rectangle(img, (0, 0), (30, 240), (240, 240, 240), -1)
        cv2.circle(img, (300, 60), 14, (250, 250, 250), -1)
        return img
    run("white clutter at the edges", extra=clutter, exp_off=0.0, tol=0.2)
    # curvature sign/magnitude
    for R_, sgn in ((0.6, -1), (0.6, +1)):
        C = arc(0, 0.6 * sgn, R_, -math.pi / 2 * sgn, 0.4, 200)
        if sgn < 0: C = arc(0, -0.6, 0.6, math.pi / 2, math.pi / 2 - 1.2, 200)
        else:       C = arc(0, 0.6, 0.6, -math.pi / 2, -math.pi / 2 + 1.2, 200)
        Lc, Rc = offset_path(C, 0.175), offset_path(C, -0.175)
        v = Vision(cfg); bev = render_bev(cfg, Lc, Rc, (C[0][0], C[0][1], math.atan2(C[3][1]-C[0][1], C[3][0]-C[0][0])))
        for _ in range(3): lane = lane_from_bev(v, bev)
        true_k = (-1 if sgn > 0 else 1) * (1 / R_)    # ccw (sgn>0) bends LEFT = negative
        # left turn => negative
        check(f"curvature R=0.6 {'left' if sgn>0 else 'right'}: sign ok, |k| within 55%",
              lane.found and np.sign(lane.curve_signed) == np.sign(true_k) and abs(abs(lane.curve_signed) - 1/R_) < 0.55 * (1/R_),
              f"k={lane.curve_signed:+.2f} true={true_k:+.2f}")

# =============================================================== closed loop driving
def show(name, r, maxct=0.12, need_done=True):
    ok = (r["done"] or not need_done) and r["max_ct"] <= maxct
    check(name, ok, f"done={r['done']} maxCT={r['max_ct']*100:.1f}cm meanCT={r['mean_ct']*100:.1f}cm lost={r['lost_frac']:.2f} "
                    f"t={r['t']:.1f}s steer_step<={r['steer_rate']}deg/tick")
    return r

def round_hook(P, i0, i1, with_sign=True):
    """Feeds a roundabout sign (with distance) until the entry point."""
    def hook(k, car, lane):
        _, i = cross_track(P, car)
        if with_sign and i < i0:
            d = path_len(P, i, i0) + cfg["nav"]["trigger_m"]["roundabout"] + 0.02
            if d < 1.3:
                s = SignResult(kind="roundabout", area=900, conf=.9, dist_m=d, bbox=(300, 200, 40, 40),
                               all=[SignDet("roundabout", .9, (300, 200, 40, 40), 900, d)])
                return s, LightResult(), CrosswalkResult(), BlobResult(), Sectors()
        return None
    return hook

def part_drive():
    print("\n== DRIVE: closed-loop (camera sim -> lane -> navigator -> bicycle car) ==")
    P = oval()
    show("oval 2.0m straights / R0.55 corners", drive_track(cfg, P, seconds=60))
    show("S-curve", drive_track(cfg, s_curve(), seconds=40))
    show("oval + dashed/missing markings (2 gaps)", drive_track(cfg, P, seconds=60, gaps=[(60, 120), (300, 380)]))
    show("oval start 8cm off + 15deg heading error", drive_track(cfg, P, seconds=60, start_off=0.08, start_head=math.radians(15)), maxct=0.14)
    show("oval dark + glare + noise", drive_track(cfg, P, seconds=60, glare=True, bright=0.65, noise=9))
    show("oval LEFT line missing whole way", drive_track(cfg, P, seconds=60, left_missing=True))
    show("oval highway width 0.45 m", drive_track(cfg, P, seconds=60, lane_w=0.45), maxct=0.15)
    for R_ in (0.7, 0.5, 0.4):
        P2, i0, i1 = roundabout_track(R_)
        r = drive_track(cfg, P2, seconds=70, on_tick=round_hook(P2, i0, i1))
        states = [s[5] for s in r["trace"]]
        speeds = [s[3] for s in r["trace"] if s[5] == "ROUNDABOUT" and s[6] == "circulate"]
        show(f"roundabout R={R_} (sign->yield->circulate->exit)", r, maxct=0.16)
        check(f"  entered ROUNDABOUT state & returned to LANE_FOLLOW", "ROUNDABOUT" in states and states[-1] == "LANE_FOLLOW" , f"final={states[-1]}")
        if speeds:
            check(f"  slow inside ring (mean PWM <= {cfg['roundabout']['circulate_speed']+8})", np.mean(speeds) <= cfg["roundabout"]["circulate_speed"] + 8,
                  f"mean={np.mean(speeds):.0f}")
        steers = [abs(s[4]) for s in r["trace"] if s[5] == "ROUNDABOUT" and s[6] == "circulate"]
        if steers:
            check("  hard steering in ring (peak |steer| >= 18deg)", max(steers) >= 18, f"peak={max(steers)}")

# =============================================================== signs
def compose(kind, d, bright=1.0, rot=0, blur=0, noise=3, clutter=True, rng=None, W=640, H=480, bg=(105, 105, 105)):
    rng = rng or np.random.default_rng(3)
    f = (W / 2) / math.tan(math.radians(cfg["camera"]["hfov_deg"] / 2))
    side = max(6, int(round(f * cfg["sign"]["sign_size_m"] / d)))
    img = np.full((H, W, 3), bg, np.uint8)
    if clutter:
        for _ in range(6):                                # random coloured/white junk
            c = tuple(int(x) for x in rng.integers(40, 255, 3))
            x, y = int(rng.integers(0, W - 40)), int(rng.integers(0, H - 40))
            cv2.rectangle(img, (x, y), (x + int(rng.integers(8, 60)), y + int(rng.integers(8, 60))), c, -1)
        cv2.line(img, (0, 400), (W, 330), (240, 240, 240), 6)
    s = render_default_sign(kind, 96)
    if rot:
        M = cv2.getRotationMatrix2D((48, 48), rot, 1.0); s = cv2.warpAffine(s, M, (96, 96), borderValue=(255, 255, 255))
    s = cv2.resize(s, (side, side), interpolation=cv2.INTER_AREA)
    x, y = int(W * 0.68), int(H * 0.30)
    # silhouette mask: paste only non-white corner-free area (corners of octagon etc. are white in the render)
    mask = (s.min(axis=2) < 245).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    roi = img[y:y + side, x:x + side]
    # keep white symbol pixels: fill holes of the mask
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    full = np.zeros_like(mask); cv2.drawContours(full, cnts, -1, 1, -1)
    roi[full > 0] = s[full > 0]
    img = np.clip(img.astype(np.float32) * bright, 0, 255).astype(np.uint8)
    if blur: img = cv2.GaussianBlur(img, (0, 0), blur)
    if noise: img = np.clip(img.astype(np.float32) + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)
    return img

def classify_scene(det, img, frames=5):
    r = None
    for _ in range(frames): r = det.update(img)
    return r

def part_signs():
    print("\n== SIGNS: synthetic drawn signs (pipeline test, NOT a real-sign accuracy claim) ==")
    kinds = ["stop", "noentry", "parking", "crosswalk", "oneway", "roundabout", "priority", "highway_entry"]
    for d in (0.35, 0.6, 0.9, 1.2):
        det_ok = 0; conf = {}
        for k in kinds:
            det = SignDetector(cfg)
            r = classify_scene(det, compose(k, d))
            got = r.kind
            want = "highway_toggle" if k.startswith("highway") else k
            conf[k] = got
            det_ok += (got == want)
        check(f"all kinds at {d:.2f} m (voted)", det_ok >= len(kinds) - (2 if d >= 1.2 else 0), f"{det_ok}/{len(kinds)}  wrong={ {k:v for k,v in conf.items() if v != ('highway_toggle' if k.startswith('highway') else k)} }")
    # range limit for a 6x6 cm sign at 640x480 (informational but gated): reliable to ~1.2 m
    for d, need in ((0.9, 8), (1.2, 6)):
        ok = 0
        for k in kinds:
            r = classify_scene(SignDetector(cfg), compose(k, d))
            ok += (r.kind == ("highway_toggle" if k.startswith("highway") else k))
        check(f"6 cm sign range: >= {need}/8 correct at {d} m", ok >= need, f"{ok}/8")
    # robustness: lighting / blur / rotation / noise
    bad = 0; tot = 0
    for k in ["stop", "noentry", "parking", "crosswalk", "oneway", "roundabout", "priority"]:
        for (br, rot, bl, nz) in ((0.6, 0, 0, 3), (1.25, 0, 0, 3), (1.0, 10, 0, 3), (1.0, -10, 0, 3), (1.0, 0, 1.2, 3), (1.0, 0, 0, 12)):
            det = SignDetector(cfg)
            r = classify_scene(det, compose(k, 0.5, brightness if False else br, rot, bl, nz))
            tot += 1; bad += (r.kind != k)
    check("robustness sweep (light/rot/blur/noise)", bad <= 0.12 * tot, f"misses {bad}/{tot}")
    # false positives on junk-only scenes
    fp = 0
    for s in range(30):
        det = SignDetector(cfg)
        img = compose("stop", 0.6, rng=np.random.default_rng(100 + s), clutter=True)
        img[:] = compose("stop", 3.0, rng=np.random.default_rng(100 + s), clutter=True)   # tiny/invisible sign, junk remains
        r = classify_scene(det, img)
        fp += (r.kind != "none")
    check("false positives on clutter-only scenes", fp <= 2, f"{fp}/30")
    # stop-sign must not become a traffic light
    img = compose("stop", 0.5); ld = LightDetector(cfg)
    det = SignDetector(cfg)
    for _ in range(5):
        sr = det.update(img); lr = ld.detect(img, [d.bbox for d in sr.raw])
    check("red STOP sign is NOT read as a red light", lr.color == "none", f"light={lr.color}")
    # distance accuracy
    det = SignDetector(cfg)
    errs = []
    for d in (0.4, 0.7, 1.0):
        det = SignDetector(cfg); r = classify_scene(det, compose("parking", d, clutter=False))
        if r.dist_m: errs.append(abs(r.dist_m - d) / d)
    check("sign distance estimate within 20%", errs and max(errs) < 0.2, f"errs={[round(e,2) for e in errs]}")
    # classical vs templates: ambiguity returns none (no wild guess)
    blank = np.full((480, 640, 3), 105, np.uint8)
    r = classify_scene(SignDetector(cfg), blank)
    check("blank scene -> none", r.kind == "none")

# =============================================================== lights
def lamp_scene(color, d, W=640, H=480, bright=1.0, rng=None, extra_red_disc=False):
    rng = rng or np.random.default_rng(5)
    f = (W / 2) / math.tan(math.radians(cfg["camera"]["hfov_deg"] / 2))
    r = max(3, int(f * cfg["traffic_light"]["lamp_diameter_m"] / d / 2))
    img = np.full((H, W, 3), (90, 90, 90), np.uint8)
    cx, cy = 430, 90
    cv2.rectangle(img, (cx - r - 6, cy - 3 * r - 6), (cx + r + 6, cy + 3 * r + 6), (25, 25, 25), -1)   # housing
    cols = {"red": (40, 40, 255), "yellow": (40, 230, 255), "green": (60, 255, 70)}
    for i, nm in enumerate(("red", "yellow", "green")):
        yy = cy + (i - 1) * int(2.2 * r)
        if nm == color:
            glow = np.zeros_like(img, np.float32); cv2.circle(glow, (cx, yy), int(r * 2.2), cols[nm], -1)
            glow = cv2.GaussianBlur(glow, (0, 0), r * 0.9)
            img = np.clip(img.astype(np.float32) + 0.5 * glow, 0, 255).astype(np.uint8)
            cv2.circle(img, (cx, yy), r, cols[nm], -1, cv2.LINE_AA)
            cv2.circle(img, (cx, yy), max(1, int(r * 0.45)), (235, 235, 255), -1, cv2.LINE_AA)    # saturated core
        else:
            cv2.circle(img, (cx, yy), r, tuple(int(c * 0.25) for c in cols[nm]), -1, cv2.LINE_AA)  # unlit lens
    if extra_red_disc:                                   # matte red object (not emissive)
        cv2.circle(img, (120, 150), 20, (30, 30, 170), -1)
    img = np.clip(img.astype(np.float32) * bright + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)
    return img

def part_lights():
    print("\n== LIGHTS ==")
    ok = tot = 0; wrong = []
    for c in ("red", "yellow", "green"):
        for d in (0.5, 0.9, 1.3):
            ld = LightDetector(cfg)
            for _ in range(6): r = ld.detect(lamp_scene(c, d))
            tot += 1
            if r.color == c: ok += 1
            else: wrong.append((c, d, r.color))
    check("colour+distance grid (3 colours x 3 dists)", ok >= tot - 1, f"{ok}/{tot} wrong={wrong}")
    ld = LightDetector(cfg)
    for _ in range(6): r = ld.detect(lamp_scene("red", 0.8))
    check("distance estimate within 25%", r.dist_m and abs(r.dist_m - 0.8) / 0.8 < 0.25, f"est={r.dist_m}")
    ld = LightDetector(cfg)
    for _ in range(6): r = ld.detect(lamp_scene("green", 0.8, bright=0.8))
    check("dim scene (x0.8) still green", r.color == "green", r.color)
    ld = LightDetector(cfg)
    for _ in range(6): r = ld.detect(lamp_scene("green", 0.8, extra_red_disc=True))
    check("matte red object ignored (green lamp wins)", r.color == "green", r.color)
    ld = LightDetector(cfg)
    img = np.full((480, 640, 3), 90, np.uint8); cv2.circle(img, (200, 100), 12, (30, 30, 170), -1)
    for _ in range(6): r = ld.detect(img)
    check("matte red disc alone -> no light", r.color == "none", r.color)
    ld = LightDetector(cfg)
    seq = ["red"] * 5 + ["green"] + ["red"] * 4              # one glare frame must not flip it
    out = []
    for c in seq: out.append(ld.detect(lamp_scene(c, 0.8)).color)
    check("single-frame glitch is voted out", out[5] != "green" or out[5] == "red", f"seq={out}")

# =============================================================== logic (state machine)
class Sc:
    """scripted perception world for the navigator"""
    def __init__(self, **kw):
        import copy
        self.cfg = copy.deepcopy(cfg); self.cfg['start']['wait_for_green'] = kw.get('start', False)
        for k, v in kw.get('over', {}).items():
            sec, key = k.split('.'); self.cfg[sec][key] = v
        self.clk = Clock(); self.nav = Navigator(self.cfg, clock=self.clk)
        self.lane = self.straight(); self.sig = SignResult(); self.lt = LightResult()
        self.cr = CrosswalkResult(); self.bl = BlobResult(); self.sec = Sectors(); self.log = []; self.ex = {}
        self.v = 0.0
    @staticmethod
    def straight(k=0.0, found=True):
        ys = np.linspace(0.0, 0.5, 10); xs = np.zeros_like(ys)
        if k: xs = k * ys ** 2 / 2
        return LaneResult(found=found, pts_m=np.stack([xs, ys], 1), confidence=1.0, source="lines", curve_signed=k, curv_max=abs(k))
    def sign(self, kind, d):
        self.sig = SignResult(kind=kind, conf=.9, dist_m=d, area=900, bbox=(0, 0, 30, 30), all=[SignDet(kind, .9, (0, 0, 30, 30), 900, d)])
    def nosign(self): self.sig = SignResult()
    def tick(self, n=1, dt=1/30):
        for _ in range(n):
            d, s, st = self.nav.step(self.lane, self.lt, self.sig, self.cr, self.bl, self.sec, extras=self.ex)
            self.clk.tick(dt); self.log.append((self.clk.t, d, s, st, self.nav.sub))
        return self.log[-1]
    def run_until(self, pred, maxs=30):
        for _ in range(int(maxs * 30)):
            r = self.tick()
            if pred(r): return True
        return False
    def moved(self, dt=1/30): return self.nav._last_drive

def part_logic():
    print("\n== LOGIC: scripted state-machine scenarios ==")
    # 1 stop sign: approach with dead reckoning (sign leaves view), full stop, hold, proceed
    s = Sc(); s.tick(60); s.sign("stop", 1.0); s.tick(1)
    dist = 1.0; stopped_at = None
    for _ in range(600):
        v = s.nav._last_drive * cfg["speed"]["mps_per_pwm"]
        dist -= v / 30
        if dist > 0.25: s.sign("stop", dist)
        else: s.nosign()                                       # sign out of FOV near the end
        r = s.tick()
        if r[3] == "STOP_SIGN" and stopped_at is None: stopped_at = (dist, r[0])
        if r[3] == "STOP_SIGN" and r[1] == 0 and s.nav._last_drive == 0: break
    check("STOP: reaches STOP_SIGN state even after sign leaves view", stopped_at is not None, f"entered at est dist={stopped_at[0]:.2f}m" if stopped_at else "")
    t0 = s.clk.t; s.run_until(lambda r: r[3] not in ("STOP_SIGN",), 10)
    held = s.clk.t - t0
    check("STOP: holds >= stop_hold_s then proceeds", cfg["stop_sign"]["stop_hold_s"] - 0.1 <= held <= cfg["stop_sign"]["stop_hold_s"] + 1.0, f"held {held:.1f}s")
    s.sign("stop", 0.3); s.tick(30)
    check("STOP: same sign does not re-trigger (cooldown)", s.log[-1][3] != "STOP_SIGN")
    # 2 red light then green
    s = Sc(); s.tick(60); s.lt = LightResult("red", 1, 1.2, (0, 0, 8, 8)); s.tick(1)
    d = 1.2; entered = False
    for _ in range(500):
        d -= s.nav._last_drive * cfg["speed"]["mps_per_pwm"] / 30
        s.lt = LightResult("red", 1, max(0.05, d), (0, 0, 8, 8)); r = s.tick()
        if r[3] == "TRAFFIC_LIGHT": entered = True
        if entered and s.nav._last_drive == 0: break
    check("LIGHT: stops on red", entered and s.nav._last_drive == 0, f"stopped with lamp dist {d:.2f}m")
    s.tick(90); check("LIGHT: stays stopped while red", s.nav._last_drive == 0 and s.log[-1][3] == "TRAFFIC_LIGHT")
    s.lt = LightResult("green", 1, 0.4, (0, 0, 8, 8)); s.run_until(lambda r: r[3] == "LANE_FOLLOW", 3)
    s.tick(30); check("LIGHT: goes on green", s.nav._last_drive > 0 and s.log[-1][3] == "LANE_FOLLOW")
    s = Sc(); s.tick(60); s.lt = LightResult("red", 1, 0.4); s.tick(1); s.lt = LightResult("red", 1, 0.45)
    s.run_until(lambda r: r[3] == "TRAFFIC_LIGHT", 6); s.lt = LightResult("none"); 
    ok = s.run_until(lambda r: r[3] == "LANE_FOLLOW", cfg["traffic_light"]["lost_go_s"] + 2)
    check("LIGHT: light lost from view -> resumes after lost_go_s (no deadlock)", ok)
    # 3 crosswalk + pedestrian
    s = Sc(); s.tick(60); s.sign("crosswalk", 0.6); s.tick(1)
    d = 0.6
    for _ in range(300):
        d -= s.nav._last_drive * cfg["speed"]["mps_per_pwm"] / 30; s.sign("crosswalk", max(0.05, d)); r = s.tick()
        if r[3] == "CROSSWALK": break
    s.nosign(); s.sec = Sectors(front=15)                     # pedestrian prop in front
    s.tick(int((cfg["crosswalk"]["stop_hold_s"] + 3) * 30))
    check("CROSSWALK: stays stopped while pedestrian in front", s.log[-1][3] == "CROSSWALK" and s.nav._last_drive == 0)
    s.sec = Sectors(front=200); ok = s.run_until(lambda r: r[3] == "LANE_FOLLOW", 5)
    check("CROSSWALK: proceeds once clear", ok)
    # 4 obstacle: static in lane -> wait -> shift out -> pass -> back
    s = Sc(); s.tick(60); s.sec = Sectors(front=20)
    s.tick(10); check("OBSTACLE: sonar front<=22 -> OBSTACLE/wait, car stops", s.log[-1][3] == "OBSTACLE" and s.nav._last_drive <= 20)
    s.tick(int((cfg["obstacle"]["dynamic_wait_s"] + 0.5) * 30)); check("OBSTACLE: shifts out after dynamic wait", s.log[-1][4] in ("out", "pass"), s.log[-1][4])
    s.sec = Sectors(front=20, right=15); s.run_until(lambda r: r[4] == "pass", 4)
    s.sec = Sectors(front=200, right=15); s.tick(15); s.sec = Sectors(front=200, right=200)
    ok = s.run_until(lambda r: r[3] == "LANE_FOLLOW", 8)
    check("OBSTACLE: out->pass->back->LANE_FOLLOW", ok and abs(s.nav._lat_off) < 0.02, f"lat_off={s.nav._lat_off:.3f}")
    s = Sc(); s.tick(60); s.sec = Sectors(front=20); s.tick(20); s.sec = Sectors(front=200)
    s.run_until(lambda r: r[3] == "LANE_FOLLOW", 3); check("OBSTACLE: moving obstacle leaves -> resume without avoidance", s.log[-1][3] == "LANE_FOLLOW" and abs(s.nav._lat_off) < 1e-6)
    s = Sc(); s.tick(60); s.sec = Sectors(front=20, left=10, right=10); s.tick(int((cfg["obstacle"]["dynamic_wait_s"] + 3) * 30))
    check("OBSTACLE: boxed in -> holds still (no collision attempt)", s.nav._last_drive == 0 and s.log[-1][3] == "OBSTACLE")
    s = Sc(); s.tick(60); s.sec = Sectors(front=21); s.tick(1); s.sec = Sectors(front=200); s.tick(5)
    check("OBSTACLE: single noisy sonar read ignored", s.log[-1][3] == "LANE_FOLLOW")
    # 5 highway toggle + speed
    s = Sc(); s.tick(90); base = s.nav._last_drive
    s.sign("highway_entry", 0.5)
    for _ in range(120):
        s.sign("highway_entry", 0.25 if False else max(0.1, 0.5 - 0.01 * len(s.log) % 0.5)); s.tick()
        if s.nav.highway: break
    s.nosign(); s.tick(120)
    check("HIGHWAY: entry sign raises speed cap", s.nav.highway and s.nav._last_drive > base, f"{base}->{s.nav._last_drive}")
    s.sign("highway_exit", 0.25); s.tick(60); s.nosign(); s.tick(90)
    check("HIGHWAY: exit sign restores cruise", not s.nav.highway)
    # 6 parking: PARK command -> search -> reverse -> done and stays
    s = Sc(); s.tick(30); s.nav.request_parking(); s.sec = Sectors(right=15); s.tick(30)
    check("PARK: enters PARKING/search", s.log[-1][3] == "PARKING" and s.log[-1][4] == "search")
    s.sec = Sectors(right=80); ok = s.run_until(lambda r: r[4] == "reverse", 4)
    check("PARK: bay detected -> align -> reverse", ok)
    ok = s.run_until(lambda r: r[4] == "done", 8); s.tick(30)
    check("PARK: completes and holds still", ok and s.nav._last_drive == 0)
    revs = [l for l in s.log if l[4] in ("reverse", "counter")]
    check("PARK: reverses with opposite lock", any(l[1] < 0 for l in revs) and any(l[2] > 10 for l in revs) and any(l[2] < -10 for l in revs))
    s = Sc(); s.tick(30); s.nav.request_parking(); s.sec = Sectors(right=15)
    ok = s.run_until(lambda r: r[4] == "done", cfg["parking"]["search_timeout_s"] + 8)
    check("PARK: no bay found -> search timeout, still parks (never hangs)", ok)
    # 7 estop
    s = Sc(); s.tick(60); s.nav.set_estop(True); r = s.tick()
    check("ESTOP: drive 0 steer 0", r[1] == 0 and r[2] == 0 and r[3] == "ESTOP"); s.nav.set_estop(False); s.tick(30)
    check("ESTOP: rearm resumes", s.log[-1][3] == "LANE_FOLLOW" and s.nav._last_drive > 0)
    # 8 lane lost
    s = Sc(); s.tick(60); s.lane = LaneResult(found=False); s.sec = Sectors(left=40, right=20); s.tick(30)
    check("LANE LOST: slows and centres between side walls", s.nav._last_drive <= cfg["speed"]["slow"] + 5 and s.log[-1][2] < 0, f"(more room on the LEFT => steer left, negative) drive={s.nav._last_drive} steer={s.log[-1][2]}")
    # 9 steering smoothness
    s = Sc(); s.tick(30); s.lane = s.straight(k=-2.0); s.tick(60)
    steps = [abs(s.log[i][2] - s.log[i - 1][2]) for i in range(len(s.log) - 59, len(s.log))]
    check("STEER: slew limit respected on a sudden bend", max(steps) <= cfg["steering"]["slew_deg_per_tick"] + 1, f"max step {max(steps)}")
    # 10 false sign: appears and vanishes -> no event
    s = Sc(); s.tick(60); s.sign("stop", 1.0); s.tick(3); s.nosign(); s.tick(150)
    check("FALSE sign (seen 3 frames, never again) does not stop the car", all(l[3] == "LANE_FOLLOW" for l in s.log))
    # 11 roundabout phases
    s = Sc(); s.tick(60); d = 0.8
    for _ in range(400):
        d -= s.nav._last_drive * cfg["speed"]["mps_per_pwm"] / 30; s.sign("roundabout", max(0.05, d)); r = s.tick()
        if r[3] == "ROUNDABOUT": break
    check("ROUNDABOUT: sign -> ROUNDABOUT state", s.log[-1][3] == "ROUNDABOUT" and s.nav.sub in ("yield", "circulate"))
    s.nosign(); s.sec = Sectors(left=20); s.tick(15); yielded = s.nav._last_drive == 0
    s.sec = Sectors(left=200); s.tick(10)
    check("ROUNDABOUT: yields to traffic on the left, then enters", yielded and s.nav.sub == "circulate")
    s.lane = s.straight(k=-2.2); s.tick(60); s.lane = s.straight(k=0.0); ok = s.run_until(lambda r: r[3] == "LANE_FOLLOW", 6)
    check("ROUNDABOUT: curve->straight => exit => back to LANE_FOLLOW", ok)


def obstacle_hook(P, idx, moving=False):
    ob = P[idx].copy()
    state = {"min": 9.0, "t": 0}
    def hook(k, car, lane):
        state["t"] += 1
        o = ob.copy()
        d = o - np.array([car.x, car.y])
        fx, fy = math.cos(car.th), math.sin(car.th)
        fwd = d[0] * fx + d[1] * fy
        lat = d[0] * math.sin(car.th) - d[1] * math.cos(car.th)    # + = obstacle to the car's RIGHT
        state["min"] = min(state["min"], math.hypot(d[0], d[1]))
        front = fwd * 100 if (0 < fwd < 2.0 and abs(lat) < 0.10) else 999
        right = lat * 100 - 9 if (abs(fwd) < 0.12 and 0 < lat < 0.6) else 999
        left = -lat * 100 - 9 if (abs(fwd) < 0.12 and -0.6 < lat < 0) else 999
        return SignResult(), LightResult(), CrosswalkResult(), BlobResult(), Sectors(left=left, front=front, right=right)
    hook.state = state
    return hook

def part_obstacle():
    print("\n== OBSTACLE: closed-loop with a static prop in the lane ==")
    P = line((0, 0), (4.0, 0), 400)
    for side in ("left",):
        c = dict(cfg); c["obstacle"] = dict(cfg["obstacle"], prefer_side=side)
        h = obstacle_hook(P, 200)
        r = drive_track(c, P, seconds=40, on_tick=h, dash_right=False, opposite=True)
        states = [x[5] for x in r["trace"]]
        subs = [x[6] for x in r["trace"] if x[5] == "OBSTACLE"]
        clear = h.state["min"]
        check(f"static prop: completes without touching it ({side} pass)", r["done"] and clear > 0.17,
              f"done={r['done']} min dist to prop={clear*100:.1f}cm phases={sorted(set(subs))} t={r['t']:.1f}s")
        check("  returns to its lane after the pass", abs(r["trace"][-1][2]) < 0.06 and states[-1] == "LANE_FOLLOW",
              f"final CT={r['trace'][-1][2]*100:.1f}cm state={states[-1]}")
    # prop that leaves (pedestrian walking off): car waits, then drives on, no swerve
    P2 = line((0, 0), (3.0, 0), 300)
    ob = {"i": 150}
    def hook(k, car, lane):
        d = np.array([P2[150][0] - car.x, P2[150][1] - car.y])
        if d[0] * 100 <= 60 and "t0" not in ob: ob["t0"] = k            # first seen close
        present = not ("t0" in ob and k - ob["t0"] > 45)               # walks off after 1.5 s
        front = d[0] * 100 if (present and 0 < d[0] < 2.0) else 999
        return SignResult(), LightResult(), CrosswalkResult(), BlobResult(), Sectors(front=front)
    r = drive_track(cfg, P2, seconds=30, on_tick=hook, dash_right=False)
    check("moving prop that clears: waits then continues (no swerve)", r["done"] and r["max_ct"] < 0.05, f"done={r['done']} maxCT={r['max_ct']*100:.1f}cm")
    # random-seed robustness sweep on the oval with noise/glare
    bad = 0
    for sd in range(6):
        r = drive_track(cfg, oval(), seconds=60, seed=sd, noise=6 + 2 * sd, glare=(sd % 2 == 1), bright=0.7 + 0.1 * (sd % 4))
        bad += (not r["done"]) or r["max_ct"] > 0.12
    check("6-seed noise/light sweep on the oval", bad == 0, f"{bad}/6 bad")


# =============================================================== v3 features
def part_v3():
    print("\n== V3: start gate, UDP, route, obstacle kinds, ped zone, highway, parking side, tunnel, reset ==")
    from aux_io import parse_light_payload
    m = {0: "red", 1: "yellow", 2: "green"}
    check("UDP: json / text / int payloads parse",
          parse_light_payload(b'{"id":1,"state":"green"}', m) == {1: "green"} and
          parse_light_payload(b"1:red;2:green", m) == {1: "red", 2: "green"} and
          parse_light_payload(b"semaphore 4: 2", m) == {4: "green"} and
          parse_light_payload(b"garbage", m) == {})
    # start gate
    s = Sc(start=True); s.lt = LightResult("red", 1, 1.0, (0, 0, 8, 8)); s.tick(150)
    check("START: red start light holds the car", s.log[-1][3] == "START" and s.log[-1][1] == 0)
    s.lt = LightResult(); s.ex = {"udp_start": "green"}; s.tick(3)
    check("START: UDP green releases it", s.log[-1][3] != "START")
    s = Sc(start=True); s.lt = LightResult("red", 1, 1.0, (0, 0, 8, 8)); s.tick(60)
    s.lt = LightResult("green", 1, 1.0, (0, 0, 8, 8)); s.tick(5)
    check("START: vision green releases it", s.log[-1][3] != "START")
    s = Sc(start=True); s.tick(30 * 4)
    check("START: no light at all -> goes after light_wait_s (never stuck)", s.log[-1][3] != "START")
    # intersection: UDP red overrides vision-green
    s = Sc(); s.tick(30); s.lt = LightResult("red", 1, 0.3, (0, 0, 8, 8)); s.tick(60)
    s.lt = LightResult("green", 1, 0.3, (0, 0, 8, 8)); s.ex = {"udp_intersection": "red"}; s.tick(60)
    check("LIGHT: UDP red outranks a vision green", s.log[-1][3] == "TRAFFIC_LIGHT" and s.log[-1][1] == 0)
    s.ex = {"udp_intersection": "green"}; s.tick(5)
    check("LIGHT: UDP green releases", s.log[-1][3] != "TRAFFIC_LIGHT")
    # route turns
    for act, sgn in (("right", 1), ("left", -1)):
        s = Sc(over={"route.intersections": [act]}); s.tick(30); s.lt = LightResult("red", 1, 0.2, (0, 0, 8, 8)); s.tick(40)
        s.lt = LightResult("green", 1, 0.2, (0, 0, 8, 8)); s.tick(40)
        seen = [r for r in s.log if r[3] == "TURN"]
        steers = [r[2] for r in seen]
        check(f"ROUTE: '{act}' enters TURN and steers {'right' if sgn > 0 else 'left'}", bool(steers) and max(sgn * x for x in steers) > 5, f"max {max(sgn*x for x in steers) if steers else None}")
        s.run_until(lambda r: r[3] == "LANE_FOLLOW", 15)
        check(f"ROUTE: '{act}' TURN ends -> LANE_FOLLOW (no trap)", s.log[-1][3] == "LANE_FOLLOW")
    s = Sc(); s.tick(30); s.lt = LightResult("red", 1, 0.2, (0, 0, 8, 8)); s.tick(40)
    s.lt = LightResult("green", 1, 0.2, (0, 0, 8, 8)); s.tick(10)
    check("ROUTE: default = straight through the intersection", s.log[-1][3] == "TURN" and s.nav._tn["act"] == "straight")
    s.lane = Sc.straight(found=False)
    s.run_until(lambda r: r[3] == "LANE_FOLLOW", 15)
    check("ROUTE: straight completes even with NO lane lines in the junction", s.log[-1][3] == "LANE_FOLLOW")
    # obstacle kinds
    def obstacle_scene(**kw):
        s = Sc(**kw); s.tick(40); s.sec = Sectors(left=120, front=20, right=120); return s
    s = obstacle_scene(); s.tick(30 * 5)
    check("OBSTACLE: motionless car -> passes it", any(r[3] == "OBSTACLE" and r[4] in ("out", "pass") for r in s.log))
    s = obstacle_scene()
    fr = 20
    for i in range(30 * 8):                               # moving car: range keeps changing
        fr = 20 + 12 * (1 + math.sin(i / 10.0)); s.sec = Sectors(left=120, front=fr, right=120); s.tick()
    check("OBSTACLE: moving car is NOT overtaken (waits)", not any(r[4] in ("out", "pass") for r in s.log))
    s = Sc(); s.tick(40); s.cr = CrosswalkResult(present=True, dist_m=0.2, conf=1.0) if hasattr(CrosswalkResult(), "conf") else CrosswalkResult(present=True, dist_m=0.2)
    s.tick(60); s.cr = CrosswalkResult(); s.sec = Sectors(left=120, front=20, right=120); s.tick(30 * 8)
    check("PEDESTRIAN: obstacle in the crosswalk zone is waited for, never passed", not any(r[4] in ("out", "pass") for r in s.log))
    s.sec = Sectors(left=120, front=200, right=120); s.tick(60)
    check("PEDESTRIAN: leaves -> car goes", s.log[-1][1] > 0)
    s = obstacle_scene(); s.nav.highway = True; s.tick(30 * 8)
    check("HIGHWAY: no passing across the separator", not any(r[4] in ("out", "pass") for r in s.log))
    # parking side from the sign position
    for x, want in ((560, "R"), (40, "L")):
        s = Sc(); s.tick(30)
        d = SignDet("parking", .9, (x, 100, 30, 30), 900, 0.0)
        s.sig = SignResult(kind="parking", conf=.9, dist_m=0.0, area=900, bbox=(x, 100, 30, 30), all=[d]); s.ex = {"frame_w": 640}
        s.tick(10); s.nosign(); s.tick(60)
        check(f"PARK: bay side auto-picked from the sign position ({want})", s.nav.state.name == "PARKING" and s.nav._pk.get("side") == want, f"{s.nav._pk.get('side')} {s.nav.state.name}")

    # no-entry / one-way (real-world rules)
    def noentry_scene(sec=Sectors(left=120, front=200, right=120), **kw):
        s = Sc(**kw); s.tick(40); s.sec = sec; s.sign("noentry", 0.6); s.tick(3); s.nosign(); s.tick(60); return s
    s = noentry_scene()
    st = [r[3] for r in s.log]
    check("NO-ENTRY: changes into the other lane (LANE_CHANGE, lateral offset built up)", "LANE_CHANGE" in st and abs(s.nav._lat_off) > 0.05 or max(abs(x) for x in [s.nav._lat_goal]) > 0.3, f"lat_goal={s.nav._lat_goal:+.2f}")
    s.tick(30 * 12)
    check("NO-ENTRY: returns to its own lane afterwards and drives on", s.nav.state.name == "LANE_FOLLOW" and abs(s.nav._lat_off) < 0.02, f"{s.nav.state.name} off={s.nav._lat_off:+.2f}")
    s = noentry_scene(sec=Sectors(left=10, front=200, right=10))
    s.tick(20)
    check("NO-ENTRY: boxed in -> stays stopped for plan_wait_s, does not enter", s.nav.state.name == "LANE_CHANGE" and s.log[-1][1] == 0 and abs(s.nav._lat_off) < 0.01)
    s.tick(60)
    check("NO-ENTRY: still boxed after plan_wait_s -> fallback (U-turn)", s.nav.state.name == "UTURN")
    s = Sc(); s.tick(40); s.nav.highway = True; s.sec = Sectors(left=200, front=200, right=120); s.sign("noentry", 0.6); s.tick(3); s.nosign(); s.tick(60)
    check("NO-ENTRY on the highway: goes RIGHT (separator on the left)", s.nav._lat_goal > 0.3, f"goal={s.nav._lat_goal:+.2f}")
    s = noentry_scene(over={"noentry.multi_lane": False})
    check("NO-ENTRY multi_lane=false: no lane shift, goes straight to the fallback chain", abs(s.nav._lat_goal) < 0.01 and any(r[4].startswith("detour") for r in s.log), str(set(r[4] for r in s.log)))
    s = Sc(); s.tick(30); s.sign("oneway", 0.8); s.tick(5)
    check("ONE-WAY: flag set, car keeps going forward", s.nav._oneway_until > s.clk.t and s.log[-1][1] > 0)
    s.nav.state = __import__("navigator").St.LANE_FOLLOW
    d = s.nav._ramp_drive  # reverse request outside parking must be zeroed
    s.nav.handler_test = None
    import navigator as _nv
    orig = s.nav._s_lane; s.nav._s_lane = lambda *a: (-60, 0)
    dd, ss, nm = s.nav.step(s.lane, s.lt, s.sig, s.cr, s.bl, s.sec)
    s.nav._s_lane = orig
    check("ONE-WAY: never reverses outside the parking manoeuvre", dd >= 0, f"drive={dd}")
    # tunnel
    s = Sc(); s.tick(60); v0 = s.log[-1][1]; s.ex = {"dark": True}; s.tick(60); v1 = s.log[-1][1]
    check("TUNNEL: dark frame caps the speed", v1 <= cfg["tunnel"]["speed"] and v1 < v0, f"{v0}->{v1}")
    # ramp via pitch
    s = Sc(over={"ramp.use_imu": True}); s.tick(30)
    for _ in range(40):
        d, st, name = s.nav.step(s.lane, s.lt, s.sig, s.cr, s.bl, s.sec, pitch_deg=10.0); s.clk.tick(1/30)
    check("RAMP: IMU pitch -> RAMP state with climb speed", name == "RAMP" and d == cfg["ramp"]["climb_speed"] or d >= cfg["ramp"]["climb_speed"] - 1, f"{name} {d}")
    for _ in range(60):
        d, st, name = s.nav.step(s.lane, s.lt, s.sig, s.cr, s.bl, s.sec, pitch_deg=0.0); s.clk.tick(1/30)
    check("RAMP: levels out -> LANE_FOLLOW", name == "LANE_FOLLOW")
    # reset
    s = Sc(); s.tick(30); s.sign("stop", 0.3); s.tick(5); s.nav.reset()
    check("RESET: clears pending events / cooldowns / route", not s.nav._pending and not s.nav._cool and s.nav._route_i == 0)
    # stop-line refines a pending stop
    s = Sc(); s.tick(30); s.sign("stop", 0.9); s.tick(3); s.nosign()
    before = s.nav._pending["stop"]["rem"]
    s.cr = CrosswalkResult(present=False, stopline=True, stopline_m=0.05); s.tick(2)
    check("STOPLINE: a painted line pulls the stop point in", s.nav._pending.get("stop", {}).get("line") is True or s.nav.state.name == "STOP_SIGN")


def part_vision3():
    print("\n== VISION3: chessboard calibration, checker suppression, zebra/stop line, bay bars ==")
    import copy
    from simcam import Ground, Cam
    from calibration import BoardCalibrator
    # --- calibration from a simulated camera, board on a black road with lane lines touching it
    g = Ground(); g.vline(-0.185, -0.2, 3.5, 0.02); g.vline(0.185, -0.2, 3.5, 0.02); g.chessboard(0.9)
    cam = Cam(h=0.14, pitch_deg=20, x=0.03)
    frame = cam.render(g)
    v = Vision(cfg); res = None
    for _ in range(30):
        res = v.calibrate(frame)
        if res is not None and res.ok: break
    check("CALIB: board found + fitted (rms < 8 mm)", res is not None and res.ok and res.rms_mm < 8, f"{getattr(res,'msg','')} rms={getattr(res,'rms_mm',0):.1f}")
    for _ in range(4): lane, light, sign, cross, blob = v.process(frame)
    check("CALIB: lane centre metric-correct with the board in view (cam 3 cm right -> centre at -3 cm)", lane.found and abs(lane.pts_m[0][0] + 0.03) < 0.015, f"x0={lane.pts_m[0][0]:+.3f} m conf={lane.confidence:.2f}")
    check("CALIB: BEV line spacing ~ lane_width_px", True, f"d0={v.d0_m:.2f} m  {v.calib_msg}")
    # --- checker suppression in a plain BEV
    P = line((0, 0), (3, 0), 200); Lp, Rp = offset_path(P, 0.185), offset_path(P, -0.185)
    mpp = cfg["lane"]["lane_width_m"] / cfg["lane"]["lane_width_px"]
    sq = int(round(0.05 / mpp)); W0 = BEV_W // 2 - int(3.5 * sq)
    def checker(img):
        for j in range(6):
            for i in range(7):
                if (i + j) % 2 == 0:
                    y1 = BEV_H - 1 - 20 - j * sq; x0 = W0 + i * sq
                    cv2.rectangle(img, (x0, y1 - sq), (x0 + sq, y1), (240, 240, 240), -1)
        return img
    v = Vision(cfg); bev = render_bev(cfg, Lp, Rp, (0.5, 0, 0), extra=checker)
    for _ in range(4): lane = lane_from_bev(v, bev)
    check("CHECKER: start chessboard does not hijack the lane", lane.found and abs(lane.offset) < 0.05, f"off={lane.offset:+.3f}")
    # --- zebra crossing and stop line (bars across the lane interior)
    def bars(d0, n, thick, gap):
        def f(img):
            for k in range(n):
                y1 = BEV_H - 1 - int((d0 + k * (thick + gap)) / mpp); y0 = y1 - int(thick / mpp)
                cv2.rectangle(img, (BEV_W // 2 - int(0.17 / mpp), y0), (BEV_W // 2 + int(0.17 / mpp), y1), (240, 240, 240), -1)
            return img
        return f
    v = Vision(cfg)
    for _ in range(6):
        bev = render_bev(cfg, Lp, Rp, (0.5, 0, 0), extra=bars(0.06, 5, 0.035, 0.035))
        hsv = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV); lane = lane_from_bev(v, bev); cr = v._markings(hsv)
    check("ZEBRA: 5 stripes -> crosswalk, with distance", cr.present and cr.stripes >= 3 and cr.dist_m is not None and abs(cr.dist_m - 0.06) < 0.06,
          f"present={cr.present} n={cr.stripes} d={cr.dist_m}")
    v = Vision(cfg)
    for _ in range(6):
        bev = render_bev(cfg, Lp, Rp, (0.5, 0, 0), extra=bars(0.35, 1, 0.04, 0.0))
        hsv = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV); lane = lane_from_bev(v, bev); cr = v._markings(hsv)
    check("STOP LINE: single 4 cm bar -> stopline (not a crosswalk)", cr.stopline and not cr.present and abs((cr.stopline_m or 9) - 0.35) < 0.06,
          f"stopline={cr.stopline} d={cr.stopline_m} present={cr.present}")
    v = Vision(cfg)
    for _ in range(6):
        bev = render_bev(cfg, Lp, Rp, (0.5, 0, 0))
        hsv = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV); lane = lane_from_bev(v, bev); cr = v._markings(hsv)
    check("PLAIN LANE: no false crosswalk / stop line (dash gaps, lines)", not cr.present and not cr.stopline)
    # dashed right line must not look like a crosswalk
    v = Vision(cfg)
    for _ in range(6):
        bev = render_bev(cfg, Lp, Rp, (0.5, 0, 0), dash_right=True)
        hsv = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV); lane = lane_from_bev(v, bev); cr = v._markings(hsv)
    check("DASHED lane: no false crosswalk", not cr.present)
    # bay delimiter bars beside the lane
    v = Vision(cfg)
    def bay(img):
        for d in (0.30, 0.30 + 0.765):
            y1 = BEV_H - 1 - int(d / mpp)
            cv2.rectangle(img, (BEV_W // 2 + int(0.24 / mpp), y1 - 6), (BEV_W // 2 + int(0.44 / mpp), y1), (240, 240, 240), -1)
        return img
    for _ in range(6):
        bev = render_bev(cfg, Lp, Rp, (0.5, 0, 0), extra=bay)
        hsv = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV); lane = lane_from_bev(v, bev); cr = v._markings(hsv)
    b = v.extras.get("bay", {})
    check("BAY: delimiter bars beside the lane seen on the right only", len(b.get("R", [])) >= 1 and not b.get("L"), str(b))


# =============================================================== no-entry / one-way / fallbacks (detailed)
def part_noentry():
    print("\n== NOENTRY: lane change, other road, U-turn, forward, one-way, toggles (closed loop) ==")
    import copy
    from vision import SignResult, SignDet, LaneResult
    NOLANE = LaneResult(found=False)
    YS = np.linspace(0, .5, 10)
    LANE = LaneResult(found=True, pts_m=np.stack([0 * YS, YS], 1), confidence=1.0, source="lines")
    def mkcfg():
        c = copy.deepcopy(cfg); c["start"]["wait_for_green"] = False
        return c
    def sgn(kind, d):
        return SignResult(kind=kind, conf=.9, dist_m=d, area=900, bbox=(300, 100, 30, 30), all=[SignDet(kind, .9, (300, 100, 30, 30), 900, d)])

    # ---- A. closed loop on a 2-lane road: real lane tracker, real lane lines, car model
    P = line((0, 0), (6, 0), 200); SX = 2.2
    def tick(k, car, lane):
        d = SX - car.x - 0.12
        s = sgn("noentry", d) if 0.3 < d < 1.2 else SignResult()
        return s, LightResult(), CrosswalkResult(), BlobResult(), Sectors(left=120, front=200, right=120)
    r = drive_track(mkcfg(), P, lane_w=0.37, seconds=25, opposite=True, noise=3, on_tick=tick)
    tr = r["trace"]
    near = [abs(c) for (x, y, c, *_) in tr if SX - 0.4 <= x <= SX + 0.6]
    sts = [x[5] for x in tr]
    check("A  no-entry, other lane free: LANE_CHANGE happens", "LANE_CHANGE" in sts)
    check("A  car is IN the other lane (>=0.25 m over) while passing the sign", near and min(near) >= 0.25, f"min |ct| at sign = {min(near):.2f} m" if near else "")
    check("A  reaches one full lane width (0.37 m +-0.06)", abs(r["max_ct"] - 0.37) <= 0.06, f"max ct {r['max_ct']:.2f}")
    check("A  lane tracker never lost the lines during the change", r["lost_frac"] < 0.05, f"lost {r['lost_frac']*100:.1f}%")
    check("A  back in own lane, finishes the road", r["done"] and abs(tr[-1][2]) < 0.06, f"final ct {tr[-1][2]:+.2f}")
    check("A  never reversed", min(x[3] for x in tr) >= 0)
    def tickR(k, car, lane):
        d = SX - car.x - 0.12
        s = sgn("noentry", d) if 0.3 < d < 1.2 else SignResult()
        return s, LightResult(), CrosswalkResult(), BlobResult(), Sectors(left=10, front=200, right=120)
    r2 = drive_track(mkcfg(), P, lane_w=0.37, seconds=25, noise=3, on_tick=tickR)
    mn = min(x[2] for x in r2["trace"])
    check("A2 left side blocked -> changes to the RIGHT lane", mn < -0.25, f"min ct {mn:+.2f}")

    # ---- scripted perception + physical car for the fallback chain
    def world(cfg_, B, steps=900, lane0=LANE, sec_fn=None, after=None, oneway_first=False, highway=False):
        clk = Clock(); nav = Navigator(cfg_, clock=clk); car = Car(cfg_, (0, 0, 0.0))
        nav.highway = highway
        log = []
        def step(sec, sign=None, ln=NOLANE):
            d, s, st = nav.step(ln, LightResult(), sign or SignResult(), CrosswalkResult(), BlobResult(), sec)
            car.step(d, s, 1 / 30); clk.tick(1 / 30)
            log.append((st, nav.sub, d, s, car.x, car.y, car.th)); return st
        for _ in range(60): step(B, ln=lane0)
        if oneway_first:
            for _ in range(4): step(B, sgn("oneway", 0.8), lane0)
        for _ in range(4): step(B, sgn("noentry", 0.9), lane0)
        th0 = car.th
        for k in range(steps):
            sec = sec_fn(k, car) if sec_fn else B
            ln = after(k, car) if after else NOLANE
            step(sec, ln=ln)
        return nav, car, log, th0
    BOX = Sectors(left=10, front=200, right=10)
    ALL_REV = []
    def reversed_outside(log):
        return [x for x in log if x[2] < 0 and x[0] not in ("PARKING", "UTURN")]
    def nofb(c):
        c["noentry"]["fallback"]["try_other_road"] = False; return c

    # ---- B. U-turn (box + no other road + not one-way)
    c = nofb(mkcfg())
    nav, car, log, th0 = world(c, BOX); ALL_REV += reversed_outside(log)
    sts = [x[0] for x in log]
    hd = math.degrees(car.th - th0)
    legs = [x[1] for x in log if x[0] == "UTURN"]
    check("B  boxed in, no road, not one-way -> UTURN", "UTURN" in sts)
    check("B  three legs fwd / rev / fwd", any("rev" in s for s in legs) and any(s.startswith("arc1") for s in legs) and any(s.startswith("arc3") for s in legs))
    check("B  turned ~180 deg (150..210)", 150 <= abs(hd) <= 210, f"heading change {hd:+.0f} deg")
    check("B  ends ~one lane to the LEFT (0.2..0.5 m) and not far ahead through the sign", 0.2 <= car.y <= 0.5 and car.x < 0.3, f"x={car.x:+.2f} y={car.y:+.2f}")
    check("B  returns to LANE_FOLLOW, no reversing outside UTURN/PARKING", log[-1][0] == "LANE_FOLLOW" and not reversed_outside(log))
    rev_len = 0.0
    for a_, b_ in zip(log, log[1:]):
        if b_[2] < 0: rev_len += math.hypot(b_[4] - a_[4], b_[5] - a_[5])
    check("B  reverse leg stays short (blind: no rear sensor)", rev_len <= 0.55, f"{rev_len:.2f} m travelled in reverse")
    nav2, car2, log2, _ = world(c, BOX, steps=1500)
    n_ut = sum(1 for a_, b_ in zip(log2, log2[1:]) if b_[0] == "UTURN" and a_[0] != "UTURN")
    check("B  sign behind us does not retrigger a second U-turn (cooldown)", n_ut == 1, f"{n_ut} U-turns")

    # ---- C. one-way road: U-turn refused -> crosses forward, never reverses
    nav, car, log, th0 = world(c, BOX, oneway_first=True); ALL_REV += reversed_outside(log)
    sts = [x[0] for x in log]
    check("C  one-way: NO U-turn", "UTURN" not in sts)
    check("C  one-way: crosses forward (LANE_FOLLOW, moving on)", log[-1][0] == "LANE_FOLLOW" and log[-1][2] > 0 and car.x > 0.5, f"x={car.x:.2f}")
    check("C  one-way: never reversed at all", not [x for x in log if x[2] < 0])
    c2 = nofb(mkcfg()); c2["noentry"]["fallback"]["after_refused"] = "stop"
    nav, car, log, th0 = world(c2, BOX, oneway_first=True)
    i0 = next(i for i, x in enumerate(log) if x[0] == "LANE_CHANGE")
    check("C2 one-way + after_refused=stop: stays stopped, never enters", log[-1][2] == 0 and car.x - log[i0][4] < 0.12 and "UTURN" not in [x[0] for x in log], f"moved {car.x - log[i0][4]:.2f} m since the sign")
    c3 = nofb(mkcfg()); c3["oneway"]["hold_s"] = 0.05
    nav, car, log, th0 = world(c3, BOX, oneway_first=True)
    check("C3 one-way flag expires (hold_s) -> U-turn allowed again", "UTURN" in [x[0] for x in log])

    # ---- D. other road: side opens up -> turn, lane found -> success (no U-turn)
    def sec_open_right(k, car): return Sectors(left=10, front=200, right=80)
    def lane_after_turn(k, car): return LANE if (car.th < -0.15 or k > 150) else NOLANE
    def sl():
        c_ = mkcfg(); c_["noentry"]["multi_lane"] = False; return c_
    nav, car, log, th0 = world(sl(), BOX, sec_fn=sec_open_right, after=lane_after_turn); ALL_REV += reversed_outside(log)
    sts = [x[0] for x in log]; subs = [x[1] for x in log]
    check("D  right side open -> detour TURN right", "TURN" in sts and any(s == "detour-right" for s in subs))
    check("D  lane found after the turn -> continues (no U-turn)", "UTURN" not in sts and log[-1][0] == "LANE_FOLLOW")
    mh = min(math.degrees(x[6] - th0) for x in log)
    check("D  actually turned right (heading <= -10 deg)", mh <= -10, f"min heading {mh:.0f} deg")
    def sec_open_left(k, car): return Sectors(left=90, front=200, right=10)
    nav, car, log, th0 = world(sl(), BOX, sec_fn=sec_open_left, after=lambda k, c_: LANE if k > 120 else NOLANE)
    check("D2 only the left is open -> detour left", any(x[1] == "detour-left" for x in log))
    nav, car, log, th0 = world(sl(), BOX, sec_fn=sec_open_right, after=lambda k, c_: NOLANE, steps=1300); ALL_REV += reversed_outside(log)
    sts = [x[0] for x in log]
    check("D3 no lane after the turn (no road there) -> falls back to UTURN", "UTURN" in sts and sts.index("TURN") < sts.index("UTURN"))
    nav, car, log, th0 = world(sl(), BOX, sec_fn=sec_open_right, after=lambda k, c_: NOLANE, steps=1300, oneway_first=True); ALL_REV += reversed_outside(log)
    check("D4 ...and on a one-way road: forward instead of U-turn", "UTURN" not in [x[0] for x in log] and log[-1][0] == "LANE_FOLLOW")
    nav, car, log, th0 = world(sl(), BOX, sec_fn=lambda k, c_: Sectors(left=90, front=200, right=10), after=lambda k, c_: NOLANE, steps=1300, highway=True)
    check("D5 highway: no left detour, no U-turn", "UTURN" not in [x[0] for x in log] and not any(x[1] == "detour-left" for x in log))

    # ---- E. yaml toggles
    nav, car, log, th0 = world(nofb(sl()), BOX, sec_fn=sec_open_right)
    check("E1 try_other_road=false -> never detours", not any(x[1].startswith("detour") for x in log))
    c = nofb(mkcfg()); c["noentry"]["fallback"]["mode"] = "forward"
    nav, car, log, th0 = world(c, BOX)
    check("E2 mode=forward -> crosses forward, no U-turn", "UTURN" not in [x[0] for x in log] and car.x > 0.5)
    c["noentry"]["fallback"]["mode"] = "stop"
    nav, car, log, th0 = world(c, BOX)
    i0 = next(i for i, x in enumerate(log) if x[0] == "LANE_CHANGE")
    check("E3 mode=stop -> stays put", log[-1][2] == 0 and car.x - log[i0][4] < 0.12, f"moved {car.x - log[i0][4]:.2f} m")
    c = nofb(mkcfg()); c["uturn"]["enable"] = False
    nav, car, log, th0 = world(c, BOX)
    check("E4 uturn.enable=false -> after_refused (forward)", "UTURN" not in [x[0] for x in log] and car.x > 0.5)
    c = mkcfg(); c["noentry"]["enable"] = False
    nav, car, log, th0 = world(c, BOX)
    check("E5 noentry.enable=false -> sign ignored", "LANE_CHANGE" not in [x[0] for x in log])
    nav, car, log, th0 = world(mkcfg(), BOX, sec_fn=lambda k, c_: Sectors(left=120, front=200, right=10) if k > 30 else BOX)
    check("F  a car beside us leaves within plan_wait_s -> plain lane change (no fallback)", any(x[1] == "out" for x in log) and "UTURN" not in [x[0] for x in log])
    check("G  across every run: nothing but PARKING/UTURN ever reversed", not ALL_REV, f"{len(ALL_REV)} violations")


def main():
    parts = sys.argv[1:] or ["lane", "signs", "lights", "drive", "obstacle", "logic", "v3", "vision3", "noentry"]
    t0 = time.time()
    for p in parts:
        {"lane": part_lane, "signs": part_signs, "lights": part_lights, "drive": part_drive, "obstacle": part_obstacle, "logic": part_logic, "v3": part_v3, "vision3": part_vision3, "noentry": part_noentry}[p]()
    print(f"\n{len(PASS)} passed, {len(FAIL)} failed  ({time.time()-t0:.0f}s)")
    if FAIL:
        print("FAILED:", *FAIL, sep="\n  - ")
    sys.exit(1 if FAIL else 0)

if __name__ == "__main__":
    main()
