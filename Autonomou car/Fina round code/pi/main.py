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

from vision import Vision
from navigator import Navigator, Sectors
from serial_link import SerialLink


RUN = True
CMD_FIFO = "/tmp/uamc_cmd"


def load_config(path):
    with open(path, "r") as f:
        return yaml.safe_load(f)


class App:
    def __init__(self, cfg, args):
        self.cfg = cfg
        self.args = args
        self.vision = Vision(cfg)
        self.nav = Navigator(cfg)
        self.link = SerialLink(cfg)
        self.driving = False            # START/STOP gate
        self.parking = False
        self.mode = "LANE"
        self._pitch = 0.0               # from IMU if wired; else 0
        self._cmd_lock = threading.Lock()
        self._setup_logging()

    # ---- logging ---------------------------------------------------------- #
    def _setup_logging(self):
        self.log_dir = Path(self.cfg["logging"]["dir"])
        self.log_dir.mkdir(parents=True, exist_ok=True)
        ts = time.strftime("%Y%m%d_%H%M%S")
        self.csv_path = self.log_dir / f"run_{ts}.csv"
        self._csv = open(self.csv_path, "w", newline="")
        self._w = csv.writer(self._csv)
        self._w.writerow(["t", "state", "drive", "steer", "off", "head",
                          "curv", "light", "sign", "cross", "uL", "uF", "uR"])
        self._frame_i = 0

    # ---- command handling ------------------------------------------------- #
    def handle_cmd(self, raw: str):
        c = raw.strip().upper()
        if not c:
            return
        if c in ("START", "GO"):
            self.driving = True
            self.link.rearm()
            self.nav.set_estop(False)
            print("[cmd] START")
        elif c in ("STOP", "HALT"):
            self.driving = False
            print("[cmd] STOP")
        elif c == "ESTOP":
            self.driving = False
            self.nav.set_estop(True)
            self.link.estop()
            print("[cmd] ESTOP")
        elif c == "REARM":
            self.nav.set_estop(False)
            self.link.rearm()
            print("[cmd] REARM")
        elif c == "PARK":
            self.parking = True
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
              f"estop={t.estop} armed={t.armed}")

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

    # ---- main loop -------------------------------------------------------- #
    def run(self):
        cap = cv2.VideoCapture(self.cfg["camera"]["index"])
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.cfg["camera"]["width"])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.cfg["camera"]["height"])
        cap.set(cv2.CAP_PROP_FPS, self.cfg["camera"]["fps"])

        self.link.open()
        print(f"[main] link open on {self.cfg['serial']['port']}; "
              f"waiting for START. Logging to {self.csv_path}")

        period = 1.0 / self.cfg["state_machine"]["loop_hz"]
        save_overlay = self.cfg["logging"]["save_overlay_frames"]
        every_n = self.cfg["logging"]["overlay_every_n"]

        while RUN:
            t0 = time.time()
            self.link.heartbeat()                 # keep the Nano watchdog happy

            ok, frame = cap.read()
            if not ok:
                time.sleep(0.01)
                continue

            want_ov = save_overlay and (self._frame_i % every_n == 0)
            lane, light, sign, cross, blob = self.vision.process(frame, want_ov)

            tel = self.link.telemetry()
            sectors = Sectors(left=tel.left, front=tel.front, right=tel.right)

            if self.driving and self.link.link_alive():
                drive, steer, state = self.nav.step(
                    lane, light, sign, cross, blob, sectors,
                    pitch_deg=self._pitch, parking_requested=self.parking)
            else:
                drive, steer, state = 0, 0, self.nav.state.name

            self.link.steer(steer)
            self.link.drive(drive)

            # log
            self._w.writerow([f"{time.time():.3f}", state, drive, steer,
                              f"{lane.offset:.3f}", f"{lane.heading:.3f}",
                              f"{lane.curvature:.3f}", light.color, sign.kind,
                              int(cross.present), tel.left, tel.front, tel.right])
            if want_ov and self.vision.overlay is not None:
                cv2.imwrite(str(self.log_dir / f"ov_{self._frame_i:06d}.jpg"),
                            self.vision.overlay)
            self._frame_i += 1

            dt = time.time() - t0
            if dt < period:
                time.sleep(period - dt)

        self.shutdown(cap)

    def shutdown(self, cap=None):
        print("[main] shutting down...")
        try:
            self.link.drive(0)
            self.link.steer(0)
            self.link.estop()
            time.sleep(0.1)
            self.link.close()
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
                    help="begin driving immediately (boot/service mode)")
    ap.add_argument("--cmd-serial", default=None,
                    help="extra serial port to receive START/STOP commands")
    args = ap.parse_args()

    cfg = load_config(args.config)
    app = App(cfg, args)

    def on_sig(signum, frame):
        global RUN
        RUN = False
    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    app.start_stdin_listener()
    app.start_fifo_listener()
    if args.cmd_serial:
        app.start_cmd_serial(args.cmd_serial)
    if args.autostart:
        app.handle_cmd("START")

    app.run()


if __name__ == "__main__":
    main()
