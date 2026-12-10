# SOUL.md - UAMC autonomous car: where the project stands

Paste this file (and the zip `UAMC_v11.zip`) into a new chat to resume exactly here.
Date of this state: 2026-12-10. User writes with many typos; reply in short, direct, actionable form.

## Prompt to start the next chat
> I'm resuming the UAMC autonomous-car project. Read SOUL.md and EXPLORER.md from the attached UAMC_v11.zip.
> Next step is TESTING (first on the real car, then fixes from what I report). Don't rebuild anything that is listed
> as done. Ask me for the results of the checklist in section 7.

## 1. The car
- Raspberry Pi 5 (vision, navigation, web dashboard) + Arduino Nano (2x BTS7960 motor drivers, steering servo,
  ultrasonic sonars). Replaced the earlier ESP32.
- 120 rpm motors, 65 mm wheels (top speed 0.41 m/s), wheelbase 17.9 cm, track 17.7 cm, max steer +-20 deg
  (geometric min radius 0.49 m; counter-rotating "turn help" can go tighter).
- Pi runtime has only opencv, numpy, pyyaml, pyserial (NO scipy). Dev sandbox has no network/pip.

## 2. Repo layout (`car/`)
- `pi/` runtime: `main.py` (App), `vision.py` (lane, signs, lights), `navigator.py` (state machine),
  `localizer.py` (map localisation + RouteDriver), `explorer.py` (route planner, NEW), `learner.py`, `calibration.py`,
  `vehicle.py`, `righthand.py` (wall following, unfinished), `web_dashboard.py`, `config.yaml`, `maps/`.
- `arduino/nano_controller.ino` (2x BTS7960).
- `sim/` simulator: `harness.py`, `full_lap.py` (stored lap), `plan_lap.py` (planned routes), `tools/`.
- `pi/tests/`: `sim_tests.py` (163), `explorer_tests.py` (35).
- Docs: `README.md`, `EXPLORER.md` (read first), `RIGHTHAND_STATUS.md`, this file.
- The zip excludes `sim/assets/track_full.png` (75 MB). Rebuild: `python3 sim/tools/build_maps.py full`.

## 3. What is DONE
1. ESP32 -> Nano + 2 BTS7960 settings and sketch (sketch only syntax-checked).
2. Map driver: localises on the paint map, steers a stored polyline, tunnel by sonar, roundabout, parking.
3. Wall-following modes (right/left/both sequential) in `righthand.py` + dashboard card. NOT finishing the lap.
4. **Route planner (v11)** on the official lane graph `pi/maps/track_graph.json` (from the GraphML):
   - Mode 1 Follow order (official junction order, or your own `R L S` list).
   - Mode 2 Compete naturally (one road -> follow; several -> preferred side + goal bias; no loops;
     finishes roundabout, highway, tunnel, lights, zebra, then parks).
   - Dashboard card "Route planner": mode select, side, order box, ticks, sliders, Re-plan from here,
     Reset planner to defaults. Settings saved in `tuning.json`. Config block `explorer:` (default `enable: false`).
   - Re-plan from the car's pose, with the road ahead closed, is implemented.
5. Tests: `sim_tests.py` 163/163, `explorer_tests.py` 35/35. Sim drives of planned routes (with tunnel, no task events):
   follow order 62.7 m, natural-left 58.2 m, natural-right 58.3 m, re-plan after a closed road: all PARKED,
   mean off-line 2.5-3 cm, max 11-19 cm.

## 4. Key findings (do not rediscover)
- The stored lap `maps/track_full.json` is illegal on the graph (northbound on the one-lane connector at x=15.3).
  The planner's legal lap goes round the Avram Iancu block (62.7 m). Stored lap is untouched and selectable.
- Graph nodes are hand placed (+-0.2 m): paint is authoritative for lane centring. 36 hub nodes are intersections.
- Tight bends: roundabout entry about 0.30 m, block-corner left turns 0.30 m, one natural-route left onto the main
  road 0.25 m; car minimum 0.49 m (so it relies on turn help). Drive mode `both` (Ackermann + differential help)
  is recommended; not A/B tested.
- Theoretical lap about 5-6 min at cruise (PWM 170 about 0.19-0.24 m/s); sim took about 350 s driving + 30 s parking.
- Compete naturally does NOT visit every road; it finishes the five tasks and parks (about 58 m).

## 5. NOT verified / known gaps
- Nothing run on the real car. Nano sketch: syntax check only. Dashboard new card: import-tested only.
- Sim drives had no zebra/light/obstacle events (events_sim is lap-specific). Sign accuracy only on synthetic signs.
- Wall-following (`righthand.py`) never completes the lap.
- No drive-mode A/B test. No "visit every road" option.

## 6. How to run things
- Unit/sim tests: `cd pi && python3 tests/sim_tests.py` (200 s) and `python3 tests/explorer_tests.py`.
- Sim drive of a planned route: `cd sim && python3 plan_lap.py 650 mode=natural prefer=right fast tunnel`
  (also `mode=order`, `block=20` to test a re-plan). Takes about 5-10 min wall time.
- On the car: dashboard -> "Route planner" card -> choose route -> Run. CLI: `agv set explorer.enable on`,
  `agv set explorer.mode natural`.

## 7. NEXT STEP: TESTING (checklist to report back)
1. Flash `nano_controller.ino`; check motor directions, steering centre/trim, sonars, heartbeat/E-stop.
2. Calibrate camera (chessboard in start box), lane width, start-light.
3. Stored lap first (known baseline), slow, then Follow order, then Compete naturally. Note where it leaves the line.
4. Watch the tight spots: roundabout entry, block corners, tunnel (outer lane about 15 cm from wall).
5. Check real sign recognition (teach signs if needed), traffic light, zebra, parking bay.
6. Compare drive modes `both` vs `ackermann` on the tight bends.
7. Test Re-plan while driving.
Bring back: dashboard planner line + decision table, any `[plan]`/`[route]` console lines, where/why it failed.

## 8. Ideas after testing
- Third natural option "visit every road before parking".
- Penalise sharp hub turns in planner when an equal road exists.
- Finish or drop wall-following.
