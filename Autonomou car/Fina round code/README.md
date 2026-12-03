# UAMC Autonomous Car — Setup & User Guide

Scaled self-driving car for the Techfest UAMC. **Raspberry Pi 5** runs the full-track
autonomy (lane keeping with gap/width handling, traffic lights, stop signs, zebra
crossings, roundabout, static + dynamic obstacle avoidance, and autonomous parking);
an **Arduino Nano** runs the real-time motor/servo control and the hard safety stop.

Your workflow: push code to GitHub → on the Pi (over Raspberry Pi Connect) run
`agv update`, then drive/tune from desktop icons. Tuning is done live in a **browser
dashboard** and saved into `config.yaml`, which updates never overwrite.

> Repo folder: `Autonomou car/Fina round code/`

---

## The real code vs the old file

- **Current / real stack** → the **`pi/`** folder (`main.py`, `vision.py`,
  `navigator.py`, `serial_link.py`, `web_dashboard.py`, `config.yaml`) plus
  **`arduino/nano_controller.ino`**. This is what `agv.sh` runs. `main.py` has the
  full-track logic (obstacles, traffic, roundabout, parking).
- **`main_vision.py` — DEPRECATED.** It was an earlier single-file version with weaker
  logic (no obstacle avoidance, no proper traffic handling). It is kept only as a
  reference; `agv.sh` does **not** run it. Its good ideas (the browser dashboard, the
  `agv.sh` installer template) were folded into the current stack.

---

## Repo layout `agv.sh` expects

```
Autonomou car/Fina round code/
├── agv.sh                      ← installer / updater / launcher (run this on the Pi)
├── README.md                   ← this guide
├── arduino/
│   └── nano_controller.ino     ← flash to the Nano (3 sonar, motors, servo, E-stop)
├── pi/
│   ├── main.py                 ← entry point (agv.sh runs this)
│   ├── vision.py               ← lane/gap, lights, signs, crosswalk, obstacle
│   ├── navigator.py            ← state machine + Stanley/PD steering + speed
│   ├── serial_link.py          ← UART to the Nano
│   ├── web_dashboard.py        ← browser live-calibration dashboard
│   ├── config.yaml             ← all tunables (the dashboard Save writes here)
│   └── requirements.txt
└── main_vision.py              ← OLD, unused (safe to delete)
```

`agv.sh` auto-creates the rest on the Pi under `~/agv-car/`: a Python environment,
a **live `config.yaml` copy in `~/agv-car/data/`** (your tuning, never overwritten by
updates), logs, and the desktop icons.

---

## 1. Flash the Nano (once, from your laptop)

Open `arduino/nano_controller.ino` in the Arduino IDE, set **Board: Arduino Nano**,
**Processor: ATmega328P** (try *Old Bootloader* if upload fails), pick the **Port**,
**Upload**. Open Serial Monitor @ **115200**; you should see telemetry lines like
`TEL,...` ~20×/sec. Edit the PIN MAP at the top of the sketch to match your wiring.

---

## 2. Install on the Pi (once)

In **Raspberry Pi Connect → Remote shell** (needs internet):

```bash
curl -fsSLo agv.sh "https://raw.githubusercontent.com/robotahmid07-debug/Techfest-iit-Bombay-International-round/main/Autonomou%20car/Fina%20round%20code/agv.sh"
bash agv.sh install
```

Installs OpenCV/pyserial/numpy/pyyaml in a clean environment, downloads your folder,
creates the `agv` command and desktop icons, and sets **boot auto-start to HOLD**.
Reboot once if it asks (`sudo reboot`) so camera/serial permissions apply.

---

## 3. Access with Raspberry Pi Connect

On the Pi once: `sudo apt install -y rpi-connect && rpi-connect on && rpi-connect signin`.
From your laptop/phone go to **https://connect.raspberrypi.com**, sign in, pick your Pi,
and use **Screen sharing** (to double-click icons) or **Remote shell** (to type `agv …`).

Headless Pi: `sudo raspi-config` → System → Boot/Auto-Login → **Desktop Autologin**, and
set a Display resolution (or use an HDMI dummy plug) so Screen sharing has a desktop.

---

## 4. The desktop icons

Double-click in Screen sharing (first time may ask "Execute?" → Execute):

| Icon | What it does |
|------|--------------|
| **AGV 1 – Check hardware** | tests Python libs, camera fps, Nano + front sonar, display |
| **AGV 2 – Run + tune** | updates code, starts in **HOLD**, opens the dashboard — press Run to drive |
| **AGV 3 – RACE** | runs the saved copy, no update, no HOLD — drives immediately |
| **AGV – Update code** | pulls the newest code from GitHub |
| **AGV – Boot auto-start: ON (HOLD)** | car comes up in HOLD on power-on |
| **AGV – Boot auto-start: OFF** | car does not start on power-on |

Equivalent commands: `agv check`, `agv run`, `agv run --go --no-update`, `agv update`,
`agv autostart hold`, `agv autostart off`.

---

## 5. Your normal update loop

1. Edit code on your laptop, push to GitHub (the `pi/` files and/or
   `arduino/nano_controller.ino`).
2. On the Pi desktop, double-click **AGV – Update code** (or `agv update`).
   *(AGV 2 – Run also updates itself first.)*
3. If you changed the Nano sketch, re-upload it with the Arduino IDE and plug it back in.
4. Run **AGV 1 – Check hardware**, then **AGV 2 – Run + tune**.

---

## 6. Live calibration in the browser

With the car running (**AGV 2**), open the dashboard:
- on the Pi's browser: **http://localhost:8080**
- from your laptop: **http://<pi-hostname>.local:8080** (the terminal prints the address)

You get the **live camera view with the vision overlay** (lane center, state, sonar
distances) and sliders you change in real time:

- **Cruise / Slow speed, Curve slowdown** — how fast it drives and how hard it brakes in curves.
- **Stanley k_cross / k_heading, Steer slew** — steering response and smoothness.
- **Lane white V-min, Lane width px** — line detection; adjust first under arena light.
- **Front stop / Avoid dist** — obstacle distances.
- **Light V-min, Sign min area** — traffic-light and stop-sign sensitivity.

Buttons: **Run / Hold**, **Save to config.yaml**, **E-STOP**, **Re-arm**.

---

## 7. Saving your tuned values

Press **Save to config.yaml** in the dashboard. Values are written to
**`~/agv-car/data/config.yaml`**, which is:
- loaded automatically every run, and
- **never overwritten** by `agv update` (a `config.backup.yaml` is also kept).

So your tuning survives updates, reboots, and running offline at the competition.

---

## 8. Boot auto-start (power-on without a laptop)

```bash
agv autostart hold     # default: boot into HOLD, press Run from Pi Connect (safe)
agv autostart race     # boot and START DRIVING immediately (hands-off run)
agv autostart off      # do not start on power-on
agv autostart status   # show current setting
```
Or use the two **Boot auto-start** desktop icons. The dashboard stays reachable from your
laptop either way. Watch boot logs: `journalctl --user -u agv.service -f`.

---

## 9. Troubleshooting

| Symptom | Fix |
|---------|-----|
| "pi/main.py is not in your GitHub folder" | upload the `pi/` folder, then `agv update` |
| Car won't move / "link DOWN" | use a **data** USB cable; try the other Pi USB port |
| "Nano does not answer" | re-upload `nano_controller.ino`; try the other bootloader |
| Front sonar reads open | check Trig/Echo wiring, 5 V + GND to the front HC-SR04 |
| Camera below 30 fps | add light / fixed exposure; the check prints the actual fps |
| Lane lines not detected | tune **Lane white V-min** (and warp in config) under arena light |
| "already running" | close the other window/icon first (only one can use camera + port) |
| Stops for no reason | something within ~15 cm of the front sensor (Nano hard-stops) |

---

## 10. Safety

The Nano enforces, on its own: a **front hard stop** at ≤15 cm (released only after
clearance, with hysteresis); a **heartbeat watchdog** that cuts motors if the Pi stops
talking for 0.5 s; and a safe **ramp/center** on command timeout. Test the front stop on
a stand before every session. A working emergency stop is mandatory for the competition.

---

### Command quick reference
```
agv install                            one-time setup (packages, code, icons, boot=HOLD)
agv update                             pull newest code (keeps config.yaml + logs)
agv check                              test libs, camera, Nano, display
agv run                                update + start in HOLD + dashboard
agv run --go                           drive immediately
agv run --no-update                    run the saved copy (competition)
agv autostart hold|race|off|status     boot behaviour on power-on
agv status                             where everything is / what's plugged in
```

---

## v3 additions (final-round build)

- **Chessboard auto-calibration**: on `START` the car holds still for ~3 s and looks for the start chessboard; on success the bird's-eye matrix is saved to `pi/calibration.json` and reused on later runs. Manual: `echo CALIB > /tmp/uamc_cmd`, forget it with `CALIB:CLEAR`.
- **Start-light gate** (`start:` in config): waits for green (UDP or camera), goes anyway if no light is seen.
- **UDP lights** (`udp:` — set the real `port`; test with `echo "UDP:1:green" > /tmp/uamc_cmd`).
- **Route at intersections** (`route.intersections: [straight, right, left]`), pedestrian-zone waiting, static-vs-moving obstacle logic, highway no-pass, IMU ramp (optional), tunnel speed cap.
- Full audit + coverage matrix + limits: see `AUDIT.md`. Tests: `python3 pi/tests/sim_tests.py` (122 checks) and `python3 pi/tests/smoke_main.py`.

New commands: `CALIB`, `CALIB:CLEAR`, `UDP:<payload>`.

### No-entry / one-way (yaml: `noentry:`, `uturn:`, `oneway:`)
Lane change → other road → U-turn → forward/stop, each step switchable. One-way roads never get a U-turn and the car never reverses (except parking). See `AUDIT.md` §2b.
