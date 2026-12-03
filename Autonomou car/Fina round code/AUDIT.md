# UAMC v3 — audit, coverage matrix, calibration, defaults

Everything below was verified **in simulation only** (synthetic bird's-eye renders, a pinhole ground
renderer, a kinematic car, a fake Arduino). 122 sim checks + a `main.py` end-to-end smoke test pass.
Nothing here has touched your real track, camera or signs yet — see "What I could not verify".

## 1. Feature coverage matrix (main.py / vision.py / navigator.py)

| Track element | Status | Where / how |
|---|---|---|
| STOP sign (red octagon) | **Implemented** | `SignDetector` → pending event (dead-reckoned after the sign leaves view) → `STOP_SIGN` hold (3 s) → route action |
| No-entry sign | **Implemented** | Chain (each step toggleable in `noentry:` / `uturn:`): 1) **change lane** (one lane width, distance-based; highway: right only) → hold 1.3 m → return. 2) No free lane (sonar-blocked both sides for `plan_wait_s`, or `multi_lane: false`): **try another road** — turn right/left if that side sonar reads ≥ 45 cm, then verify a lane is really there (else treated as no road). 3) **U-turn** (3-point turn; refused on one-way roads, on the highway, or with < 30 cm free ahead). 4) otherwise **drive forward** through (`after_refused: forward`) or **stop**. Sign is ignored for 10 s after crossing/turning round |
| One-way sign | **Implemented** | Sets a 60 s one-way flag ⇒ **no U-turn**; the car never reverses except in PARKING and the legal 3-point turn (guard zeroes any other reverse). Arrow direction is not read |
| Priority sign (yellow diamond) | **Partial** | Detected only; lights/stops are still obeyed |
| Parking sign(s) | **Implemented** | Start sign → `PARKING/search`; bay side auto-picked from the sign's image x (`parking.bay_side: auto`); second sign (zone end) ends the search; painted bay bars + side sonar find the bay |
| Crosswalk sign | **Implemented** | → `CROSSWALK` hold, never moves while the front sonar sees something (≤ 30 s) |
| Roundabout sign | **Implemented** | yield → circulate (hard-steer floor, constant-radius fallback when ring lines are missing) → exit |
| Highway entry / exit (toggle) | **Implemented** | speed cap raised; separator ⇒ **no passing** while `highway` is on |
| Traffic light (vision) | **Implemented** | glare-resistant, debounced, dead-reckoned stop, `lost_go_s` anti-deadlock |
| Traffic light Wi-Fi UDP broadcast | **Implemented (format unverified)** | `aux_io.UdpLights`, port 5007, lenient JSON/text/int parser. UDP **red outranks vision green**; UDP green releases |
| Start light (1 at the start) | **Implemented** | `START` state holds until green (UDP or vision); no light seen for 2.5 s ⇒ go; hard cap 40 s |
| Intersection (4 lights, 42 cm stop line) | **Implemented** | stop line detected in bird's-eye view and used to pull the stop point in; after release a `TURN` state follows `route.intersections` (default straight, no lane lines needed in the junction) |
| Static obstacle car | **Implemented** | wait → shift out (distance-based) → pass → back |
| Dynamic (moving) obstacle car | **Implemented** | front range varying > 6 cm ⇒ moving ⇒ wait, never overtake (`overtake_enable: false`) |
| Crosswalk + waiting doll / non-signalled crosser | **Implemented** | zebra (≥ 3 bars) seen in BEV ⇒ 15 s "pedestrian zone": any obstacle there is waited for (≤ 40 s), **never passed** |
| Highway separator | **Implemented** | `highway` ⇒ no pass; obstacle corridor narrowed so separator blocks aren't "obstacles" |
| Ramp | **Partial** | Works with an MPU6050 (`imu.enable: true`, pitch ≥ 6°). Without an IMU there is no ramp state — the car just follows the lane (the ramp is a gentle slope; lower `speed.cruise` if it stalls) |
| Tunnel | **Partial** | No visual signature known. Whole-frame brightness < 70 ⇒ speed cap 75 PWM (thresholds adapt via `white_over_med`) |
| Start line + chessboard | **Implemented** | chessboard auto-calibration (below); checker rows are suppressed in the lane mask so squares are never tracked as lines |
| Lane markings: solid / dashed / missing / gaps | **Implemented** | top-hat + sliding windows + gap memory (`max_gap_frames: 20`), one-line bridging by lane width |
| Lane width 35 cm vs highway 37 cm | **Implemented** | defaults `0.37` / `0.41` m centre-to-centre (inner width + one line) |
| Zebra stripes / stop lines | **Implemented** | row-run analysis in BEV (2–7 cm bars) |
| Parking bay lines | **Implemented** | delimiter bars in a strip beside the lane |

## 2. Bugs / contract mismatches found and fixed in this pass

**Navigator**
- A new START inherited the previous run's cooldowns, pending events, route position and "parked" flag → added `Navigator.reset()`, called on every START.
- Stop sign / red light released straight into LANE_FOLLOW; in a junction there are no lane lines → new `TURN` state (route action, distance-based, 12 s cap).
- Vision-green could release the car while UDP said red → UDP stop now has priority.
- Crosswalk wait was capped at 8 s extra (a doll or slow walker would be driven into) → 30 s.
- Parking could restart after finishing (`parking_done` cooldown was the only guard) → `_pk_done` latch.
- Pure-pursuit look-ahead ignored the calibrated BEV offset → `bev_d0` added to the geometry.
- Obstacle "wait" treated moving and motionless cars identically → classified by range variation.

**main.py**
- Command threads (stdin / FIFO / serial / dashboard) mutated nav & vision while the loop used them → `RLock`.
- CSV was only flushed on exit (a power cut lost the whole run) → flushed ~1×/s; extra columns (pitch, dark, calib, UDP).
- No calibration path → `CALIB`, `CALIB:CLEAR`, startup board search, JSON saved next to the config and reloaded on boot.
- Shutdown now also stops the UDP/IMU threads.

**Vision**
- Start chessboard was being tracked as lane lines → `suppress_checker`.
- Crosswalk/stop line were detected in image space → now in the BEV with metric distance.
- Obstacle corridor included the lane lines/separator → narrowed to ±0.40 lane widths.

**Calibration module** (new): OpenCV detectors fail on a board painted on black slate (no white quiet zone) → X-corner lattice detector + RANSAC; lattice contaminated by lane-line junctions → board-sized window; degenerate fits rejected; fit cross-checked against the painted lane lines (width ±10 %, parallel) and `max_d0_m`.

## 2b. No-entry / one-way / U-turn simulation (tests `noentry`, 33 checks)

Closed loop (real lane tracker + bicycle car with servo/motor lag) for A; scripted sonars + the same car model for the rest.
- **A** 2-lane road, sign at 2.2 m: car is ≥ 0.27 m over while passing the sign, peaks at 0.37 m (one lane), lane lines never lost (0 %), returns to ±1 cm of its lane. Left blocked ⇒ goes right (−0.37 m).
- **B** boxed in, not one-way: three legs forward / reverse / forward, **180° turn**, ends 0.35 m to the left, reverses only 0.20 m in total, does not retrigger on the sign behind it.
- **C** one-way: no U-turn, drives forward through, never reverses; `after_refused: stop` stays put; the one-way flag expires after `hold_s`.
- **D** other road: right open ⇒ turns right and continues; only left open ⇒ turns left; no lane found after the turn ⇒ U-turn (or forward on a one-way road); highway ⇒ no left detour, no U-turn.
- **E** every yaml toggle (`try_other_road`, `mode: forward|stop|uturn`, `uturn.enable`, `noentry.enable`) behaves as documented. **F** a car beside us leaving during `plan_wait_s` gives a plain lane change. **G** across all runs nothing but PARKING/UTURN reversed.

Limits: arcs were tuned for wheelbase 0.20 m / 30° lock / this motor lag — **re-tune `uturn.arcs_m` on the car** (needs ~0.9 m × 0.7 m clear). There is no rear sensor, so the reverse leg is blind (capped at 0.45 m). "Other road" can only be judged by side sonar + "a lane appears after the turn"; it is a heuristic.

## 3. Chessboard auto-calibration — what is and isn't confirmed

Confirmed in simulation (camera 14 cm high, 20° down, board on black road touching the lane lines, noise-free except the smoke test):
- Board found and fitted in **~2/3 of 30 synthetic poses** (board 0.7–1.1 m ahead, ±5 cm lateral, ±5° yaw) within the ~3 s startup window; the rest are **rejected, not mis-applied** (`homography failed`, `fit too poor`, `rejected: lane lines…`, `implausible geometry`) and the car uses the saved calibration, then the static warp.
- Every *accepted* fit: lane width in the bird's-eye view within ±7 % of 159 px, centre within 0.5 cm, `d0` ≈ 0.3 m (true value 0.28–0.32 m).
- Full `main.py` loop: START → holds still → finds the board → saves `calibration.json` → drives; second run without a board reloads the saved file.

Not confirmed: a real camera (lens distortion, auto-exposure, motion blur), a real printed board, a real chessboard-to-lane layout. If your lens is wide (> 70° HFOV) fill `camera.lens` for undistortion, otherwise the straight-line assumption in the verification and the bird's-eye view degrade.

Distance quality: painted-line distances are only as good as `d0` + `bumper_to_image_bottom_m` (**measure the latter with a tape**). Always check with the stop-line test in the tuning guide, then trim `nav.stopline_margin_m` / `crosswalk.stop_margin_m`.

## 4. Pi 5 performance & small-sign limits

- Measured in this (x86) sandbox: `Vision.process` ≈ 6 ms per 640×480 frame; one chessboard attempt ≈ 156 ms (it only runs every 2nd frame while the ~3 s startup/`CALIB` window is open, never while driving). A Pi 5 is typically 2–3× slower than this sandbox, so expect ~15–20 ms/frame — still inside the 30 Hz budget, but **not measured on a Pi: run `agv check` and watch the dashboard FPS**.
- A 6×6 cm sign: 32 px at 1 m, 21 px at 1.5 m, 16 px at 2 m (hfov 62°, 640 px). Sim detection: 8/8 kinds at 0.9 m, 6/8 at 1.2 m, 4/8 at 1.5 m, 0/8 at ≥ 1.8 m. **Reliable range ≈ 1.2 m.**
- Geometry: with the camera 14 cm high pitched 20° down, a sign at 20 cm height is only in frame **beyond ≈ 0.9 m** and leaves the frame at ≈ 0.9 m. That is why every sign/light event is dead-reckoned (`pending`), driven by `speed.mps_per_pwm`. **Measure `mps_per_pwm`** (1 m run at PWM 100).
- Want more range: raise `camera.width/height` to 1280×720 (≈ 2× range, ≈ 3× vision cost) or add `models/signs.onnx` (YOLO) — the ONNX path is already wired.

## 5. Defaults taken from the spec (`pi/config.yaml`)

| Value | Default | Source |
|---|---|---|
| `lane.lane_width_m` / `px` | 0.37 / 159 | 35 cm inner + 2 cm line; 428.6 px/m |
| `lane.highway_lane_m` | 0.41 | 37 cm inner + 4 cm line |
| `lane.tophat_k` | 27 px | must exceed the 4 cm highway line (17 px) |
| `calibration.*` | 6×5 inner corners, 5 cm squares | 7×6 board |
| `crosswalk.bar_*` | 2–7 cm, ≥ 3 stripes | zebra |
| `bay.length_m / depth_m` | 0.765 / 0.35 | parking spot |
| `route.right / left` | 22°, 0.60 m / −12°, 1.15 m | **guess** from 42 cm intersection + curve radii — verify |
| `speed` / curve limit | `a_lat_max 0.9` | tightest lane-centre radius 0.665 m ⇒ ≤ ~0.77 m/s |

## 6. What I could not verify (please test)

1. Real sign artwork — drop crops into `pi/signs/<kind>.png`.
2. UDP payload format and port (5007 is a placeholder; `UDP:<text>` command lets you bench-test the parser).
3. `route.*` turn parameters, `parking.p*` reverse-parking timings, `speed.mps_per_pwm`, `steering.wheelbase_m`, `cam_ahead_m`, `camera.bumper_to_image_bottom_m`.
4. Tunnel behaviour, ramp (needs IMU), priority-sign semantics, and whether a no-entry lane change works at 0.37 m offset on the real lane lines.
5. Calibration on the real board and camera.
