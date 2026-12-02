# UAMC Autonomous Car — Full Operating Guide (Raspberry Pi 5)

This is the complete, step-by-step guide for running the car: how to reach the
Raspberry Pi over **Raspberry Pi Connect**, how to get / update / save the code,
how to run it, and how to switch between the **three startup modes**. Follow it
top to bottom the first time; after that, jump to the section you need.

> Folder in this repo: `Autonomou car/Fina round code/`
> On the Pi, these notes assume you cloned it to your home folder (`~`). If your
> username is not `pi`, the commands still work — `~` means *your* home folder.

---

## Table of contents
1. [What's in this folder](#1-whats-in-this-folder)
2. [First-time setup (do once)](#2-first-time-setup-do-once)
3. [Accessing the Pi with Raspberry Pi Connect](#3-accessing-the-pi-with-raspberry-pi-connect)
4. [Getting & updating the code from GitHub](#4-getting--updating-the-code-from-github)
5. [Saving & loading your code (auto path)](#5-saving--loading-your-code-auto-path)
6. [Running the car — the three startup modes](#6-running-the-car--the-three-startup-modes)
7. [Switching between modes](#7-switching-between-modes)
8. [Live commands while running](#8-live-commands-while-running)
9. [Changing settings (config.yaml)](#9-changing-settings-configyaml)
10. [Troubleshooting](#10-troubleshooting)
11. [Emergency stop](#11-emergency-stop)

---

## 1. What's in this folder

```
Fina round code/
├── README.md                     ← this guide
├── raspberry pi 5 instructions.txt
├── arduino/
│   └── nano_controller.ino       ← flash this to the Arduino Nano
├── pi/
│   ├── config.yaml               ← all settings you can tune
│   ├── main.py                   ← the program you run
│   ├── vision.py                 ← camera / lane / sign detection
│   ├── navigator.py              ← driving decisions + steering
│   ├── serial_link.py            ← talks to the Arduino
│   ├── save_load.py              ← save/load code to an auto path
│   └── requirements.txt
└── scripts/
    ├── launch_ui.sh              ← Mode 1 launcher
    ├── autonomy_start.desktop    ← Mode 1 desktop icon
    ├── autonomy.service          ← Mode 2 boot auto-start
    ├── github_sync.sh            ← fetch + safe auto-save
    └── push_to_github.sh         ← push the whole codebase to GitHub
```

---

## 2. First-time setup (do once)

**a) Flash the Arduino Nano**
Open `arduino/nano_controller.ino` in the Arduino IDE on any computer, edit the
**PIN MAP** at the top to match your wiring, select *Arduino Nano*, and Upload.
Open Serial Monitor at **115200** baud — you should see `BOOT,nano_controller`.

**b) Install the Pi software** (run these on the Pi, in a terminal):
```bash
sudo apt update
sudo apt install -y python3-opencv python3-serial python3-yaml git
```

**c) Tell the code which ports to use**
```bash
ls /dev/ttyUSB* /dev/ttyACM*     # the Arduino — note which one appears
ls /dev/video*                   # the Logitech camera
```
Open `pi/config.yaml` and set:
- `serial: port:` to the Arduino port (often `/dev/ttyUSB0` or `/dev/ttyACM0`)
- `camera: index:` usually `0`

That's the whole setup. Everything else has working defaults.

---

## 3. Accessing the Pi with Raspberry Pi Connect

**On the Pi (once):**
```bash
sudo apt install -y rpi-connect
rpi-connect on
rpi-connect signin        # opens a link; sign in with your Raspberry Pi ID
rpi-connect status        # should say "Screen sharing: allowed"
```
Make sure the Pi is on Wi-Fi/Ethernet and powered.

**From your laptop/phone:**
1. Go to **https://connect.raspberrypi.com** and sign in with the same account.
2. You'll see your Pi listed. Click **Connect → Screen sharing** to see the Pi
   desktop, or **Connect → Remote shell** for a terminal only.
3. Screen sharing shows the full desktop — this is what you use for **Mode 1**
   (clicking the desktop icon). Remote shell is enough for typing commands.

> Tip: keep a Remote shell open in one tab for commands, and Screen sharing in
> another if you want to double-click the icon.

---

## 4. Getting & updating the code from GitHub

**First time — clone it onto the Pi:**
```bash
cd ~
git clone https://github.com/robotahmid07-debug/Techfest-iit-Bombay-International-round.git
cd "Techfest-iit-Bombay-International-round/Autonomou car/Fina round code"
```
(The folder names have spaces, so keep the quotes.)

**Later — pull the newest version you pushed from your laptop:**
```bash
cd ~/"Techfest-iit-Bombay-International-round"
git pull origin main
```

**Pushing changes you made ON the Pi back to GitHub** (e.g. a tuned config):
```bash
git add -A
git commit -m "tuned config on the track"
git push origin main
```

**Automatic background backup (safe — never touches your `main` pushes):**
```bash
cd "Autonomou car/Fina round code"
bash scripts/github_sync.sh daemon .
```
This snapshots your code every 2 minutes to a separate `autosave/pi-tuning`
branch and a local backup folder, so a crash on the track never loses your
tuning. Your own commits/pushes on `main` are never overwritten.

---

## 5. Saving & loading your code (auto path)

Use this to keep restorable copies without typing any paths. It auto-selects
`~/uamc_car/` (or `$UAMC_HOME` if you set one).

```bash
cd "Autonomou car/Fina round code"
python3 pi/save_load.py save     # save a timestamped snapshot
python3 pi/save_load.py load     # restore the newest snapshot into pi/
python3 pi/save_load.py where    # show the auto-selected folder
```
Run `save` after every good tuning session; run `load` to recover the last
working code if an edit breaks something.

---

## 6. Running the car — the three startup modes

You only need **one** mode at a time. Mode 1 is best for testing; Mode 2 is for
the actual run where the car must start on its own.

### Mode 1 — Pi Connect desktop icon (recommended for testing)
Shows a terminal with live status so you can watch and control it.

Set it up once:
```bash
cd "Autonomou car/Fina round code"
chmod +x scripts/launch_ui.sh
cp scripts/autonomy_start.desktop ~/Desktop/
chmod +x ~/Desktop/autonomy_start.desktop
```
Open `~/Desktop/autonomy_start.desktop` in a text editor and make the two paths
(`Exec=` and `Icon=`) point to where you cloned the repo. Save.

To run: in Raspberry Pi Connect **Screen sharing**, double-click **UAMC
Autonomy** on the desktop. A terminal opens and waits. Type `START` + Enter to
drive.

### Mode 2 — Auto-start on power-on (for the real run)
The car starts driving by itself whenever the Pi boots.

Install once:
```bash
cd "Autonomou car/Fina round code"
sudo cp scripts/autonomy.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable autonomy.service      # turn ON auto-start at boot
```
> Before installing, open `scripts/autonomy.service` and set
> `WorkingDirectory=` and the two paths in `ExecStart=` to your clone location,
> and `User=` to your username.

Control it:
```bash
sudo systemctl start   autonomy.service     # start now
sudo systemctl stop    autonomy.service     # stop (use this for bench testing)
sudo systemctl restart autonomy.service     # restart
sudo systemctl status  autonomy.service     # is it running?
journalctl -u autonomy.service -f           # watch live logs
```

### Mode 3 — Serial command
Start/stop by sending text commands, either locally or from another device.

Local (while `main.py` is running, from another terminal):
```bash
echo START > /tmp/uamc_cmd
echo STOP  > /tmp/uamc_cmd
echo PARK  > /tmp/uamc_cmd
```
From an external serial host (e.g. a laptop on a USB-serial cable):
```bash
python3 pi/main.py --cmd-serial /dev/ttyACM1
# then send newline-terminated:  START / STOP / MODE:PARK / STATUS
```

---

## 7. Switching between modes

**To stop auto-start and go back to manual (icon/terminal) testing:**
```bash
sudo systemctl stop autonomy.service        # stop the running one
sudo systemctl disable autonomy.service     # don't start at next boot
```
Now the car will **not** start on its own; use Mode 1 (the icon) or run it by
hand:
```bash
cd "Autonomou car/Fina round code"
python3 pi/main.py
```

**To turn auto-start back on for the run:**
```bash
sudo systemctl enable --now autonomy.service
```

**Rule of thumb:** only one mode should be driving at a time. If Mode 2 is
enabled, disable/stop it before you launch Mode 1 by hand, or they'll both try
to open the camera and serial port.

---

## 8. Live commands while running

When `main.py` is running (Mode 1 terminal, or stdin), type these + Enter:

| Command        | What it does                                  |
|----------------|-----------------------------------------------|
| `START` / `GO` | begin autonomous driving                      |
| `STOP` / `HALT`| stop driving but stay powered/armed           |
| `PARK`         | run the autonomous parking routine            |
| `MODE:LANE`    | normal lane-following behaviour               |
| `MODE:PARK`    | switch to parking behaviour                   |
| `STATUS`       | print one line of current status + sensors    |
| `ESTOP`        | emergency stop (latched)                      |
| `REARM`        | clear an emergency stop                       |
| `QUIT`         | shut down the program cleanly                 |

The same words work via Mode 3 (`echo START > /tmp/uamc_cmd`).

---

## 9. Changing settings (config.yaml)

All tuning lives in `pi/config.yaml` — no need to touch the Python. Edit it with:
```bash
nano pi/config.yaml
```
The values most likely to need a tweak on the day are tagged `# TUNE`:
- `serial: port:` / `camera: index:` — hardware ports
- `camera: warp_*` and `lane: lane_width_px` — set these using the overlay step
  (turn on `logging: save_overlay_frames: true`, run, look at `pi/logs/ov_*.jpg`)
- `lane: white_v_min` — raise/lower if lines drop out or the floor reads as a line
- `speed: cruise` — start low (~80) and raise it once laps look stable
- `steering: k_cross` — lower it if the car weaves

After editing, just restart the program (or `sudo systemctl restart
autonomy.service` in Mode 2). Run `python3 pi/save_load.py save` to back up a
good config.

---

## 10. Troubleshooting

- **Nothing moves / "link" false:** wrong `serial: port:`. Re-check
  `ls /dev/ttyUSB* /dev/ttyACM*` and update `config.yaml`.
- **Camera error:** wrong `camera: index:` — try `0`, `1`, `2`. Confirm with
  `ls /dev/video*`.
- **Car weaves or jerks:** lower `steering: k_cross`, raise `steering:
  deadband_deg`. Keep `speed: cruise` modest while tuning.
- **Stops for no reason:** something is within ~15 cm of the front sensor (the
  Arduino hard-stops). Clear it and send `REARM`.
- **Lines not detected under arena lights:** adjust `lane: white_v_min` and the
  warp corners using the overlay images.
- **Mode 2 won't start:** `journalctl -u autonomy.service -f` shows the error —
  usually a wrong path in `autonomy.service`.

---

## 11. Emergency stop

Three independent layers, all working:
1. **Physical / serial:** send `ESTOP` (or press your hardware E-stop) — motors
   cut instantly and stay off until `REARM`.
2. **Front safety:** the Arduino stops the car on its own if anything comes
   within ~15 cm of the front sensor.
3. **Watchdog:** if the Pi stops talking to the Arduino for half a second, the
   Arduino cuts the motors automatically.

A working emergency stop is mandatory for the competition — test it on blocks
before every run (object at 15 cm in front → wheels must refuse to spin).

---

**Serial protocol (Pi ↔ Arduino):** Pi sends `D<pwm>` `S<deg>` `H` `E` `R` `T<deg>`;
Arduino replies `TEL,ms,uL,uF,uR,drive,steer,estop,armed`.
