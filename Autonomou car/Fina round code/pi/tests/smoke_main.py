"""End-to-end smoke test of main.App: simulated camera (lane + start chessboard) + fake Arduino.
Checks: START waits for the board -> calibrates -> saves JSON -> drives; UDP light gate; clean shutdown; CSV."""
import os, sys, time, tempfile, threading, copy
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, yaml
import main as M
from simcam import Ground, Cam
from serial_link import Telemetry

ok_all = True
def check(name, cond, info=""):
    global ok_all; ok_all &= bool(cond)
    print(f"  [{'PASS' if cond else 'FAIL'}] {name} {info}")

class FakeCam:
    def __init__(self, cfg, show_board=True):
        g = Ground()
        g.vline(-0.185, -0.2, 3.5, 0.02); g.vline(0.185, -0.2, 3.5, 0.02)
        if show_board:
            g.chessboard(0.75)
        self.frame = Cam(h=0.14, pitch_deg=20, x=0.02).render(g); self._n = 0; self.rng = np.random.default_rng(1)
    def read(self, last_seq=-1, timeout=0.2):
        time.sleep(0.01); self._n += 1
        f = np.clip(self.frame.astype(np.float32) + self.rng.normal(0, 3, self.frame.shape), 0, 255).astype(np.uint8)
        return f, self._n
    def release(self): pass

class FakeLink:
    def __init__(self, cfg): self.cmds = []; self.t = Telemetry() if callable(Telemetry) else None
    def open(self): pass
    def close(self): pass
    def heartbeat(self): pass
    def telemetry(self):
        t = Telemetry(); t.left = 200; t.front = 200; t.right = 200; return t
    def link_alive(self, *a): return True
    def drive(self, v): self.cmds.append(("d", v))
    def steer(self, d): self.cmds.append(("s", d))
    def estop(self): self.cmds.append(("E", 0))
    def rearm(self): pass

def run(show_board, tmp, cmds_at):
    cfg = yaml.safe_load(open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config.yaml")))
    cfg["logging"]["dir"] = tmp; cfg["udp"]["enable"] = False
    cfg["calibration"]["startup_wait_s"] = 2.0
    cfg["start"]["wait_for_green"] = True
    M.CameraThread = lambda c: FakeCam(c, show_board)
    M.SerialLink = FakeLink
    cfgp = os.path.join(tmp, "config.yaml"); yaml.safe_dump(cfg, open(cfgp, "w"))
    class A: config = cfgp
    app = M.App(cfg, A())
    M.RUN = True
    th = threading.Thread(target=app.run_loop, daemon=True); th.start()
    t0 = time.time(); seen = {}
    for when, fn in cmds_at:
        while time.time() - t0 < when: time.sleep(0.02)
        fn(app, seen)
    M.RUN = False; th.join(timeout=5)
    return app, seen, th

tmp = tempfile.mkdtemp()
print("== smoke: board visible ==")
def rec(app, seen): seen["driving_after_start"] = app.driving; seen["calib"] = app.vision.calibrated_this_run
app, seen, th = run(True, tmp, [(0.5, lambda a, s: a.handle_cmd("START")),
                                (0.7, lambda a, s: s.update(early=a.driving)),
                                (3.0, lambda a, s: s.update(late=a.driving, calib=a.vision.calibrated_this_run, st=a.nav.state.name,
                                                            nsteer=[c for c in a.link.cmds if c[0] == "d"][-1:] ))])
check("calibrated from the chessboard", seen.get("calib"), app.vision.calib_msg)
check("calibration JSON saved", os.path.exists(os.path.join(tmp, "calibration.json")))
check("held still while calibrating, then drove", seen.get("early") is False and seen.get("late") is True, str(seen))
check("shutdown clean (thread ended, CSV closed)", not th.is_alive() and app._csv.closed)
rows = open(app.csv_path).read().strip().splitlines()
check("CSV has data rows + extra columns", len(rows) > 20 and "calib" in rows[0], f"{len(rows)} rows")

print("== smoke: no board, saved calibration reused ==")
tmp2 = tempfile.mkdtemp()
import shutil; shutil.copy(os.path.join(tmp, "calibration.json"), tmp2)
app2, seen2, th2 = run(False, tmp2, [(0.3, lambda a, s: a.handle_cmd("START")),
                                     (4.0, lambda a, s: s.update(drv=a.driving, msg=a.vision.calib_msg, st=a.nav.state.name))])
check("saved calibration loaded when no board visible", "saved" in seen2.get("msg", ""), seen2.get("msg", ""))
check("START still proceeds after the wait", seen2.get("drv") is True)
check("start light gate: no light seen -> goes after light_wait_s", seen2.get("st") not in ("START", "ESTOP"), seen2.get("st", ""))
print("\nSMOKE", "OK" if ok_all else "FAILED")
sys.exit(0 if ok_all else 1)
