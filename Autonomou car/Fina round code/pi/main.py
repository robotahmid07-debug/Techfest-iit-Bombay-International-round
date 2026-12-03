#!/usr/bin/env python3
"""
main.py - UAMC autonomy entry point.

Ties together camera -> vision -> navigator -> serial_link, runs the control
loop at config loop_hz, listens for serial/stdin commands (START/STOP/MODE/
STATUS/PARK/ESTOP), logs telemetry, and shuts down gracefully.

Run directly, or via the desktop icon / systemd service / serial launcher.

Command sources (any of):
  - stdin lines (when launched in a terminal)
  - a FIFO at /tmp/uamc_cmd (so scripts / other processes can inject commands)
  - commands received over the Pi's own USB serial from an external host
    (optional, enable with --cmd-serial /dev/ttyACM1)

Commands (case-insensitive):
  START | GO            begin autonomous driving
  STOP | HALT           stop driving, stay armed
  ESTOP                 latched emergency stop
  REARM                 clear estop
  PARK                  switch to parking routine
  MODE:LANE|RACE|PARK   coarse behavior mode
  STATUS                print one status line
  CALIB                 look for the start chessboard now and calibrate the bird's-eye view
  CALIB:CLEAR           forget the calibration (back to the static warp in config.yaml)
  UDP:<payload>         inject a fake light message (bench testing, e.g. UDP:1:green)
  QUIT                  shut down cleanly
"""

from __future__ import annotations
import argparse
import os
import sys
import time
import signal
import threading
import csv
from pathlib import Path

import yaml
import cv2

# Quieten OpenCV's FFmpeg/V4L logger so a flaky USB cable does not flood the
# console with "Corrupt JPEG data: N extraneous bytes" on every bad MJPEG frame.
# (These frames are detected and skipped in CameraThread below.)
try:
    cv2.setLogLevel(getattr(cv2, "LOG_LEVEL_ERROR", 3))
except Exception:
    pass
os.environ.setdefault("OPENCV_LOG_LEVEL", "ERROR")
os.environ.setdefault("OPENCV_FFMPEG_LOGLEVEL", "-8")

from vision import Vision
from navigator import Navigator, Sectors
from serial_link import SerialLink
from aux_io import UdpLights, Imu
try:
    from web_dashboard import WebDashboard
except Exception:
    WebDashboard = None


RUN = True
CMD_FIFO = "/tmp/uamc_cmd"


def _deep_merge(base, over):
    """Overlay `over` on `base` (dicts merged recursively). New keys added in code
    updates therefore always have a default, even with an older saved config."""
    out = dict(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _deep_merge(out[k], v)
        else:
            out[k] = v
    return out


def load_config(path):
    """Shipped defaults (pi/config.yaml) overlaid with the user's config (if different)."""
    here = Path(__file__).with_name("config.yaml")
    with open(here, "r") as f:
        base = yaml.safe_load(f) or {}
    if Path(path).resolve() == here.resolve():
        return base
    with open(path, "r") as f:
        return _deep_merge(base, yaml.safe_load(f) or {})


class CameraThread:
    """Reads the camera in its own thread and always hands out the NEWEST frame
    (no stale-buffer lag, vision never waits on USB).

    Robust against a long/cheap USB cable WITHOUT throwing frames away:
      - corrupt MJPEG frames (OpenCV logs "Corrupt JPEG data...") still decode to a
        valid, usable image (a little smearing at worst) -> we ACCEPT them. Dropping
        them was costing ~half the frames and stalling the car; a slightly smeared
        frame is far better for lane tracking than no frame.
      - only a HARD failure (the camera returns nothing: ok=False / None / an
        empty buffer) is skipped, and the newest good frame stays served so vision
        never goes blind during a momentary gap.
      - the camera is reopened ONLY when it is genuinely dead (a long unbroken run
        of hard failures), never on sporadic corrupt frames.
    """

    def __init__(self, cfg):
        self._c = cfg["camera"]
        self._frame = None
        self._seq = 0
        self._lock = threading.Lock()
        self._run = True
        self.cap = None
        self._open()
        self._t = threading.Thread(target=self._loop, daemon=True)
        self._t.start()

    def _open(self):
        """(Re)open the camera. Tries the configured index first, then a couple of
        common fallbacks, with the V4L2 backend (same as the hardware check)."""
        c = self._c
        try:
            if self.cap is not None:
                self.cap.release()
        except Exception:
            pass
        self.cap = None
        indices = []
        for idx in (c["index"], 0, 1, 2):
            if idx not in indices:
                indices.append(idx)
        for idx in indices:
            try:
                cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
            except Exception:
                try:
                    cap = cv2.VideoCapture(idx)
                except Exception:
                    continue
            if not cap or not cap.isOpened():
                try:
                    cap.release()
                except Exception:
                    pass
                continue
            try:
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            except Exception:
                pass
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, c["width"])
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, c["height"])
            cap.set(cv2.CAP_PROP_FPS, c["fps"])
            try:
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            except Exception:
                pass
            self.cap = cap
            if idx != c["index"]:
                print(f"[cam] opened camera index {idx} (config said {c['index']})")
            return True
        return False

    def _usable_frame(self, ok, f):
        """A frame we can hand to vision. We are deliberately permissive: a corrupt
        (smeared) MJPEG frame still decodes to a full-size image and is kept. Only a
        HARD failure - the camera returned nothing - is rejected."""
        if not ok or f is None:
            return False
        try:
            if f.size == 0 or f.ndim != 3:
                return False
            h, w = f.shape[:2]
            if h < 2 or w < 2:
                return False
        except Exception:
            return False
        return True

    def _loop(self):
        hard_fails = 0          # consecutive HARD failures (camera gave nothing)
        REOPEN_AFTER = 150      # ~5 s at 30 fps of a truly dead camera before reopen
        while self._run:
            if self.cap is None:
                if not self._open():
                    time.sleep(0.5)       # camera not present yet; keep trying
                    continue
            try:
                ok, f = self.cap.read()
            except Exception:
                ok, f = False, None
            if not self._usable_frame(ok, f):
                hard_fails += 1
                # Reopen ONLY if the camera has been dead for a long, unbroken run.
                # Sporadic corrupt frames never get here (they decode fine and are
                # accepted below), so a reopen means a real stall/unplug.
                if hard_fails >= REOPEN_AFTER:
                    print("[cam] camera appears dead; reopening...")
                    self._open()
                    hard_fails = 0
                else:
                    time.sleep(0.005)     # brief gap: the last good frame stays served
                continue
            hard_fails = 0
            with self._lock:
                self._frame, self._seq = f, self._seq + 1

    def read(self, last_seq=-1, timeout=0.2):
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self._lock:
                if self._frame is not None and self._seq != last_seq:
                    return self._frame.copy(), self._seq
            time.sleep(0.002)
        return None, last_seq

    def release(self):
        self._run = False
        self._t.join(timeout=0.5)
        try:
            if self.cap is not None:
                self.cap.release()
        except Exception:
            pass


class App:
    def __init__(self, cfg, args):
        self.cfg = cfg
        self.args = args
        self.vision = Vision(cfg)
        self.nav = Navigator(cfg)
        self.udp = UdpLights(cfg)
        self.imu = Imu(cfg)
        self._lock = threading.RLock()  # guards nav/vision state vs. command threads
        self._calib_until = 0.0          # >now: hold the wheels and look for the board
        self._calib_go = False           # START pressed, waiting for calibration before moving
        self._calib_n = 0
        self.calib_path = Path(args.config).with_name(cfg.get("calibration", {}).get("file", "calibration.json"))
        self.link = SerialLink(cfg)
        self.driving = False            # START/STOP gate
        self.parking = False
        self.user_estop = False         # estop asked by a human (never auto-cleared)
        self._last_rearm = 0.0
        self._clear_since = None
        self.mode = "LANE"
        self._pitch = 0.0               # from IMU if wired; else 0
        self._cmd_lock = threading.Lock()
        self.web = None                 # set in run() if --web
        self._fps = 0.0
        self._setup_logging()

    # ---- controls interface used by the web dashboard --------------------- #
    @property
    def run(self):                      # dashboard reads .run (RUN vs HOLD)
        return self.driving

    def set_run(self, on: bool):
        self.handle_cmd("START" if on else "STOP")

    def estop(self):
        self.handle_cmd("ESTOP")

    def rearm(self):
        self.handle_cmd("REARM")

    # ---- logging ---------------------------------------------------------- #
    def _setup_logging(self):
        self.log_dir = Path(self.cfg["logging"]["dir"])
        self.log_dir.mkdir(parents=True, exist_ok=True)
        ts = time.strftime("%Y%m%d_%H%M%S")
        self.csv_path = self.log_dir / f"run_{ts}.csv"
        self._csv = open(self.csv_path, "w", newline="")
        self._w = csv.writer(self._csv)
        self._w.writerow(["t", "state", "drive", "steer", "off", "head",
                          "curv", "light", "sign", "cross", "uL", "uF", "uR",
                          "sub", "kappa", "conf", "src", "dist_sign", "dist_light",
                          "pitch", "dark", "calib", "udp_start", "udp_int"])
        self._frame_i = 0

    # ---- command handling ------------------------------------------------- #
    def handle_cmd(self, raw: str):
        with self._lock:
            self._handle_cmd(raw)

    def _handle_cmd(self, raw: str):
        raw = raw.strip()
        c = raw.upper()
        if not c:
            return
        if c in ("START", "GO"):
            self.user_estop = False
            self.link.rearm()
            self.nav.set_estop(False)
            self.nav.reset()                  # fresh run: events, route, parking, timers
            self.parking = False
            cc = self.cfg["calibration"]
            if cc["enable"] and not self.vision.calibrated_this_run and cc["startup_wait_s"] > 0:
                self._calib_until = time.time() + cc["startup_wait_s"]   # look for the board first
                self._calib_go = True
                self.driving = False
                print(f"[cmd] START (looking for the chessboard for {cc['startup_wait_s']:.0f}s)")
            else:
                self.driving = True
                print("[cmd] START")
        elif c == "CALIB":
            self._calib_until = time.time() + max(3.0, self.cfg["calibration"]["startup_wait_s"])
            self.vision.calibrated_this_run = False
            print("[cmd] CALIB: looking for the chessboard")
        elif c == "CALIB:CLEAR":
            self.vision.clear_calibration()
            self.vision.calibrated_this_run = False
            try:
                self.calib_path.unlink()
            except OSError:
                pass
            print("[cmd] calibration cleared")
        elif c.startswith("UDP:"):
            self.udp.inject(raw[4:].encode())
            print(f"[cmd] udp inject {raw[4:]!r}")
        elif c in ("STOP", "HALT"):
            self.driving = False
            self._calib_go = False
            print("[cmd] STOP")
        elif c == "ESTOP":
            self.driving = False
            self.user_estop = True
            self.nav.set_estop(True)
            self.link.estop()
            print("[cmd] ESTOP")
        elif c == "REARM":
            self.user_estop = False
            self.nav.set_estop(False)
            self.link.rearm()
            print("[cmd] REARM")
        elif c == "PARK":
            self.parking = True
            self.nav.request_parking()
            self._calib_go = False
            self.driving = True
            print("[cmd] PARK")
        elif c.startswith("MODE:"):
            self.mode = c.split(":", 1)[1]
            self.parking = (self.mode == "PARK")
            print(f"[cmd] MODE={self.mode}")
        elif c == "STATUS":
            self._print_status()
        elif c in ("QUIT", "EXIT"):
            global RUN
            RUN = False
        else:
            print(f"[cmd] unknown: {raw!r}")

    def _print_status(self):
        t = self.link.telemetry()
        print(f"[status] driving={self.driving} mode={self.mode} "
              f"state={self.nav.state.name} link={self.link.link_alive()} "
              f"uL={t.left} uF={t.front} uR={t.right} "
              f"estop={t.estop} armed={t.armed} calib={self.vision.calib_msg} "
              f"udp_msgs={self.udp.n_msgs} pitch={self._pitch:.1f}")

    # ---- command listeners ------------------------------------------------ #
    def start_stdin_listener(self):
        def loop():
            for line in sys.stdin:
                self.handle_cmd(line)
        threading.Thread(target=loop, daemon=True).start()

    def start_fifo_listener(self):
        try:
            if not os.path.exists(CMD_FIFO):
                os.mkfifo(CMD_FIFO)
        except OSError:
            return

        def loop():
            while RUN:
                try:
                    with open(CMD_FIFO, "r") as f:
                        for line in f:
                            self.handle_cmd(line)
                except Exception:
                    time.sleep(0.2)
        threading.Thread(target=loop, daemon=True).start()

    def start_cmd_serial(self, port):
        try:
            import serial
            ser = serial.Serial(port, 115200, timeout=0.2)
        except Exception as e:
            print(f"[cmd-serial] disabled: {e}")
            return

        def loop():
            while RUN:
                try:
                    line = ser.readline().decode("ascii", "ignore")
                    if line:
                        self.handle_cmd(line)
                except Exception:
                    time.sleep(0.2)
        threading.Thread(target=loop, daemon=True).start()

    # ---- chessboard auto-calibration -------------------------------------- #
    def _maybe_calibrate(self, frame):
        """While a CALIB/START window is open, search for the start chessboard every few frames.
        On success: apply, save next to the config, and release a waiting START."""
        if self._calib_until <= 0:
            return
        now = time.time()
        cc = self.cfg["calibration"]
        done = False
        if self._frame_i % max(1, cc["attempt_every"]) == 0:
            with self._lock:
                res = self.vision.calibrate(frame)
            if res is not None and res.ok:
                try:
                    from calibration import BoardCalibrator
                    BoardCalibrator.save(str(self.calib_path), res)
                except Exception as exc:
                    print(f"[calib] save failed: {exc}")
                print(f"[calib] OK  {self.vision.calib_msg}")
                done = True
        if not done and now >= self._calib_until:
            print(f"[calib] no board seen -> using {self.vision.calib_msg}")
            done = True
        if done:
            self._calib_until = 0.0
            if self._calib_go:
                self._calib_go = False
                with self._lock:
                    self.driving = True
                print("[cmd] START (go)")

    # ---- Nano E-stop auto re-arm ------------------------------------------ #
    def _auto_rearm(self, tel):
        """The Nano latches its hard stop (front <= 15 cm) until it gets 'R'. If the
        obstacle is gone (and nobody pressed E-STOP) we clear it ourselves, so one
        close pass does not leave the car dead on the track."""
        if not tel.estop or self.user_estop or not self.driving:
            self._clear_since = None
            return
        now = time.time()
        free = tel.front >= self.cfg["ultrasonic"]["front_estop"] + 10
        if not free:
            self._clear_since = None
            return
        if self._clear_since is None:
            self._clear_since = now
        if now - self._clear_since >= 0.6 and now - self._last_rearm >= 1.0:
            self.link.rearm()
            self._last_rearm = now
            print("[main] Nano estop auto re-armed (path clear)")

    # ---- main loop -------------------------------------------------------- #
    def run_loop(self):
        cap = CameraThread(self.cfg)
        last_seq = -1
        invert = -1 if self.cfg["steering"].get("invert", False) else 1

        self.udp.start()
        self.imu.start()
        cc = self.cfg["calibration"]
        if cc["enable"] and cc["use_saved"]:
            wh = (self.cfg["camera"]["width"], self.cfg["camera"]["height"])
            if self.calib_path.exists() and self.vision.load_calibration(str(self.calib_path), wh):
                print(f"[main] loaded saved calibration: {self.vision.calib_msg}")
        self.link.open()
        print(f"[main] link open on {self.cfg['serial']['port']}; "
              f"waiting for START. Logging to {self.csv_path}")

        period = 1.0 / self.cfg["state_machine"]["loop_hz"]
        save_overlay = self.cfg["logging"]["save_overlay_frames"]
        every_n = self.cfg["logging"]["overlay_every_n"]
        web_on = self.web is not None
        pub_every = 2                   # publish ~every 2nd frame to the dashboard
        fps_n, fps_t = 0, time.time()

        while RUN:
            t0 = time.time()
            self.link.heartbeat()                 # keep the Nano watchdog happy

            frame, last_seq = cap.read(last_seq)
            if frame is None:
                # No fresh frame this tick (camera between frames, or a brief USB
                # hiccup). Keep the last drive command latched - frequent stop/go
                # on momentary gaps stalls and jerks the car. The camera thread
                # keeps serving the newest good frame, so this is rare and short.
                continue

            # Build an overlay if we're saving frames OR streaming to the web.
            want_ov = (save_overlay and (self._frame_i % every_n == 0)) or \
                      (web_on and (self._frame_i % pub_every == 0))
            self._maybe_calibrate(frame)
            with self._lock:
                self.vision.set_lane_shift(self.nav._lat_off)
                lane, light, sign, cross, blob = self.vision.process(frame, want_ov)
                self._pitch = self.imu.get()
                extras = dict(self.vision.extras)
                extras.update(self.udp.extras())
                extras["frame_w"] = frame.shape[1]

                tel = self.link.telemetry()
                sectors = Sectors(left=tel.left, front=tel.front, right=tel.right)
                self._auto_rearm(tel)

                if self.driving and self.link.link_alive():
                    drive, steer, state = self.nav.step(
                        lane, light, sign, cross, blob, sectors,
                        pitch_deg=self._pitch, parking_requested=self.parking, extras=extras)
                else:
                    drive, steer, state = 0, 0, self.nav.state.name

            self.link.steer(int(steer) * invert)
            self.link.drive(drive)

            # log
            self._w.writerow([f"{time.time():.3f}", state, drive, steer,
                              f"{lane.offset:.3f}", f"{lane.heading:.3f}",
                              f"{lane.curvature:.3f}", light.color, sign.kind,
                              int(cross.present), tel.left, tel.front, tel.right,
                              self.nav.sub, f"{lane.curve_signed:.2f}",
                              f"{lane.confidence:.2f}", lane.source,
                              "" if sign.dist_m is None else f"{sign.dist_m:.2f}",
                              "" if light.dist_m is None else f"{light.dist_m:.2f}",
                              f"{self._pitch:.1f}", int(bool(extras.get("dark"))),
                              int(self.vision.calibrated), extras.get("udp_start") or "",
                              extras.get("udp_intersection") or ""])
            if self._frame_i % 30 == 0:           # flush ~1/s: a power cut keeps nearly everything
                self._csv.flush()
            if save_overlay and (self._frame_i % every_n == 0) and self.vision.overlay is not None:
                cv2.imwrite(str(self.log_dir / f"ov_{self._frame_i:06d}.jpg"),
                            self.vision.overlay)

            # web dashboard publish
            if web_on and want_ov and self.vision.overlay is not None:
                self.web.publish(self.vision.overlay, {
                    "state": state, "fps": self._fps, "steer": int(steer),
                    "drive": int(drive), "uL": tel.left, "uF": tel.front,
                    "uR": tel.right, "estop": tel.estop,
                    "link": self.link.link_alive(),
                    "sub": self.nav.sub, "sign": sign.kind, "light": light.color})

            self._frame_i += 1
            fps_n += 1
            if time.time() - fps_t >= 1.0:
                self._fps = fps_n / (time.time() - fps_t)
                fps_n, fps_t = 0, time.time()

            dt = time.time() - t0
            if dt < period:
                time.sleep(period - dt)

        self.shutdown(cap)

    def shutdown(self, cap=None):
        print("[main] shutting down...")
        if self.web is not None:
            try:
                self.web.stop()
            except Exception:
                pass
        try:
            self.link.drive(0)
            self.link.steer(0)
            self.link.estop()
            time.sleep(0.1)
            self.link.close()
        except Exception:
            pass
        for dev in (self.udp, self.imu):
            try:
                dev.stop()
            except Exception:
                pass
        if cap is not None:
            cap.release()
        try:
            self._csv.flush(); self._csv.close()
        except Exception:
            pass
        print(f"[main] log saved: {self.csv_path}")


def main():
    ap = argparse.ArgumentParser(description="UAMC autonomy")
    ap.add_argument("--config", default=str(Path(__file__).with_name("config.yaml")))
    ap.add_argument("--autostart", action="store_true",
                    help="begin driving immediately (boot/service race mode)")
    ap.add_argument("--start-hold", action="store_true",
                    help="start in HOLD: program + dashboard run, wheels stopped until Run")
    ap.add_argument("--cmd-serial", default=None,
                    help="extra serial port to receive START/STOP commands")
    ap.add_argument("--log-dir", default=None,
                    help="override config logging.dir (where run CSVs are written)")
    ap.add_argument("--web", action="store_true",
                    help="serve the browser live-calibration dashboard")
    ap.add_argument("--web-port", type=int, default=8080)
    ap.add_argument("--web-host", default="0.0.0.0",
                    help="use 127.0.0.1 to keep it local-only")
    args = ap.parse_args()

    cfg = load_config(args.config)
    if args.log_dir:
        cfg.setdefault("logging", {})["dir"] = args.log_dir
    app = App(cfg, args)

    if args.web:
        if WebDashboard is None:
            print("[main] --web requested but web_dashboard.py not importable")
        else:
            app.web = WebDashboard(cfg, args.config, app,
                                   host=args.web_host, port=args.web_port)
            app.web.start()

    def on_sig(signum, frame):
        global RUN
        RUN = False
    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    app.start_stdin_listener()
    app.start_fifo_listener()
    if args.cmd_serial:
        app.start_cmd_serial(args.cmd_serial)
    if args.autostart and not args.start_hold:
        app.handle_cmd("START")       # race/boot: drive immediately
    # --start-hold (or neither flag): stay in HOLD until Run is pressed.

    app.run_loop()


if __name__ == "__main__":
    main()
