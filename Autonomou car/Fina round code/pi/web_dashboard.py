"""
web_dashboard.py - browser live-calibration dashboard for the UAMC car.

Adapted from the dashboard template of the old main_vision.py, but wired to the
CURRENT stack (vision.py + navigator.py + config.yaml). Works fully headless:
open http://<pi>.local:8080 from any laptop/phone on the same network, or
http://localhost:8080 in the Pi's own browser over Raspberry Pi Connect.

What it shows / does:
  - live MJPEG view of the camera with the vision overlay (lane, state, sensors)
  - sliders for the parameters you actually tune on the track
  - buttons: Run/Hold, Save (writes the slider values back into config.yaml),
             E-stop, Re-arm
  - a small status readout (state, FPS, ultrasonic distances, estop)

The control loop in main.py is never blocked by the dashboard: main.py pushes a
Snapshot (jpeg bytes + a small dict) into this module; the HTTP threads only read
the latest snapshot. Slider changes mutate a shared live-config dict that the
navigator reads each tick.
"""

from __future__ import annotations
import json
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

import cv2
import numpy as np
import yaml


# The parameters exposed as sliders. Each entry:
#   (label, dotted-path-in-config, scale, min, max)
# The live value = slider / scale. dotted-path addresses nested config keys.
SLIDERS = [
    ("Cruise speed",        "speed.cruise",            1.0,   40, 200),
    ("Slow speed",          "speed.slow",              1.0,   30, 150),
    ("Curve slowdown x100", "speed.curve_slow_gain",   100.0,  0, 200),
    ("Stanley k_cross x100","steering.k_cross",        100.0,  0, 300),
    ("Stanley k_heading x100","steering.k_heading",    100.0,  0, 300),
    ("Steer slew/tick",     "steering.slew_deg_per_tick", 1.0, 1, 12),
    ("Lane white V-min",    "lane.white_v_min",        1.0,   80, 255),
    ("Lane width px",       "lane.lane_width_px",      1.0,   60, 300),
    ("Front stop cm",       "ultrasonic.front_stop",   1.0,   10, 80),
    ("Avoid dist cm",       "obstacle.avoid_distance", 1.0,   10, 60),
    ("Light V-min",         "traffic_light.v_min",     1.0,   60, 255),
    ("Sign min area px",    "sign.min_area_px",        1.0,  100, 3000),
]


def _get_path(cfg: dict, path: str):
    node = cfg
    for k in path.split("."):
        node = node[k]
    return node


def _set_path(cfg: dict, path: str, value):
    keys = path.split(".")
    node = cfg
    for k in keys[:-1]:
        node = node[k]
    cur = node[keys[-1]]
    # keep int keys int, float keys float
    node[keys[-1]] = int(round(value)) if isinstance(cur, int) and not isinstance(cur, bool) else float(value)


class Snapshot:
    """Latest frame + metrics handed from main.py to the dashboard."""
    __slots__ = ("jpeg", "meta")

    def __init__(self, jpeg: bytes, meta: dict):
        self.jpeg = jpeg
        self.meta = meta


_PAGE = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>UAMC tuning</title>
<style>
body{background:#14161a;color:#e6e6e6;font:14px system-ui,sans-serif;margin:0;padding:10px}
.wrap{display:flex;flex-wrap:wrap;gap:14px}
img{max-width:100%;width:640px;border:1px solid #333;image-rendering:pixelated}
.panel{min-width:300px;flex:1}.row{margin:7px 0}.row label{display:flex;justify-content:space-between}
input[type=range]{width:100%}
button{background:#2b5fd9;color:#fff;border:0;border-radius:6px;padding:9px 14px;margin:3px 3px 3px 0;font-size:14px}
button.warn{background:#c0392b}small{color:#9aa}
#stat{font-family:monospace;white-space:pre;background:#0e1013;padding:8px;border-radius:6px;margin-top:8px}
</style></head><body>
<h3 style="margin:0 0 8px">UAMC live tuning <small id="msg"></small></h3>
<div class="wrap">
<img src="/stream" alt="stream">
<div class="panel">
<button onclick="act('run')">Run / Hold</button>
<button onclick="act('save')">Save to config.yaml</button>
<button class="warn" onclick="act('estop')">E-STOP</button>
<button onclick="act('rearm')">Re-arm</button>
__SLIDERS__
<div id="stat">connecting...</div>
</div></div>
<script>
function say(t){var m=document.getElementById('msg');m.textContent=t;setTimeout(function(){m.textContent=''},1500)}
function setp(n,v,l){document.getElementById('v_'+n).textContent=(v/l).toFixed(l>1?2:0);
 fetch('/set?name='+n+'&value='+v).catch(function(){say('link lost')})}
function act(a){fetch('/action?a='+a).then(function(r){return r.text()}).then(say)}
async function poll(){try{var r=await fetch('/status');document.getElementById('stat').textContent=await r.text()}catch(e){}setTimeout(poll,500)}
poll();
</script></body></html>"""


class WebDashboard:
    def __init__(self, cfg: dict, config_path: str, controls, host="0.0.0.0", port=8080):
        """
        cfg:         the live config dict (mutated by sliders, read by navigator)
        config_path: where Save writes the YAML back
        controls:    an object exposing .run (bool), .set_run(), .estop(), .rearm()
        """
        self.cfg = cfg
        self.config_path = config_path
        self.controls = controls
        self.host, self.port = host, port
        self._snap = Snapshot(self._blank_jpeg(), {"status": "starting"})
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._slider_map = {s[1].replace(".", "_"): s for s in SLIDERS}
        self._build_server()

    # ---- frames + status from main.py ---------------------------------- #
    def publish(self, overlay_bgr, meta: dict):
        ok, buf = cv2.imencode(".jpg", overlay_bgr, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with self._lock:
                self._snap = Snapshot(buf.tobytes(), meta)

    def _blank_jpeg(self):
        img = np.full((240, 640, 3), 24, np.uint8)
        cv2.putText(img, "waiting for frames...", (20, 120),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        ok, buf = cv2.imencode(".jpg", img)
        return buf.tobytes()

    def _status_text(self):
        with self._lock:
            m = dict(self._snap.meta)
        lines = [
            f"state : {m.get('state','?')}",
            f"run   : {'RUN' if self.controls.run else 'HOLD'}",
            f"fps   : {m.get('fps',0):.1f}",
            f"steer : {m.get('steer',0):+d}   drive: {m.get('drive',0):+d}",
            f"sonar : L{m.get('uL','?')}  F{m.get('uF','?')}  R{m.get('uR','?')} cm",
            f"estop : {m.get('estop',False)}   link: {m.get('link',False)}",
        ]
        return "\n".join(lines)

    # ---- HTTP ----------------------------------------------------------- #
    def _page(self):
        rows = []
        for label, path, scale, vmin, vmax in SLIDERS:
            name = path.replace(".", "_")
            val = int(round(float(_get_path(self.cfg, path)) * scale))
            val = max(vmin, min(vmax, val))
            shown = f"{val/scale:.2f}" if scale > 1 else str(val)
            rows.append(
                f'<div class="row"><label><span>{label}</span>'
                f'<b id="v_{name}">{shown}</b></label>'
                f'<input type="range" min="{vmin}" max="{vmax}" value="{val}" '
                f'oninput="setp(\'{name}\',this.value,{int(scale)})"></div>')
        return _PAGE.replace("__SLIDERS__", "\n".join(rows))

    def _build_server(self):
        dash = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, body, ctype="text/plain", code=200):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                u = urlparse(self.path)
                q = parse_qs(u.query)
                try:
                    if u.path in ("/", "/index.html"):
                        self._send(dash._page().encode(), "text/html; charset=utf-8")
                    elif u.path == "/stream":
                        self._stream()
                    elif u.path == "/status":
                        self._send(dash._status_text().encode())
                    elif u.path == "/set":
                        name, val = q["name"][0], int(q["value"][0])
                        s = dash._slider_map.get(name)
                        if not s:
                            return self._send(b"unknown", code=400)
                        _, path, scale, vmin, vmax = s
                        val = max(vmin, min(vmax, val))
                        _set_path(dash.cfg, path, val / scale)
                        self._send(b"ok")
                    elif u.path == "/action":
                        a = q["a"][0]
                        if a == "run":
                            dash.controls.set_run(not dash.controls.run)
                            self._send(b"RUN" if dash.controls.run else b"HOLD")
                        elif a == "save":
                            dash._save_config()
                            self._send(b"saved to config.yaml")
                        elif a == "estop":
                            dash.controls.estop()
                            self._send(b"ESTOP")
                        elif a == "rearm":
                            dash.controls.rearm()
                            self._send(b"re-armed")
                        else:
                            self._send(b"unknown", code=400)
                    else:
                        self._send(b"not found", code=404)
                except (KeyError, ValueError, IndexError):
                    self._send(b"bad request", code=400)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def _stream(self):
                self.send_response(200)
                self.send_header("Content-Type",
                                 "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    while not dash._stop.is_set():
                        with dash._lock:
                            jpeg = dash._snap.jpeg
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                        time.sleep(0.066)   # ~15 fps view; control loop untouched
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass

        self.httpd = ThreadingHTTPServer((self.host, self.port), Handler)
        self.httpd.daemon_threads = True
        self._thread = threading.Thread(target=self.httpd.serve_forever,
                                        name="web", daemon=True)

    def _save_config(self):
        with open(self.config_path, "w") as f:
            yaml.safe_dump(self.cfg, f, sort_keys=False, default_flow_style=False)

    # ---- lifecycle ------------------------------------------------------ #
    def start(self):
        self._thread.start()
        host = socket.gethostname()
        print(f"[web] dashboard: http://{host}.local:{self.port}  "
              f"(or http://<pi-ip>:{self.port})")

    def stop(self):
        self._stop.set()
        try:
            self.httpd.shutdown()
            self.httpd.server_close()
        except Exception:
            pass
