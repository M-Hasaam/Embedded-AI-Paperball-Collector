# Simulation and Goal Area Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A "Run simulation" button opens the dashboard with a simulated car that searches for balls with a pretend camera, picks
them and releases them into a circle its body never enters.

**Architecture:** The simulated car sits where Bluetooth and the camera sit: it takes the dashboard's command strings and
gives back the car's notification strings and the detector's results, so Collect, path driving and move playing run
unchanged. New behaviour (search, goal release, keep-out) is screen-free logic in `helpers/`, usable on the real car.

**Tech Stack:** Python 3.12, Tkinter, `unittest`, NumPy, OpenCV.

**Spec:** [docs/superpowers/specs/2026-12-01-simulation-goal-area-design.md](../specs/2026-12-01-simulation-goal-area-design.md)

## Global Constraints

- Branch `map-balls-and-goal-area`. Do **not** commit: the user commits or asks for it.
- All tests: `py -3.12 -m unittest discover -s Dashboard/tests` (from the repository root). Expected: `OK`.
- Files keep CRLF line endings. No firmware changes.
- Simulation mode (`--sim`): never opens Bluetooth or the camera's network; writes only under `Dashboard/data/sim/`.
- Car (cm, from the point it turns about): body 34 x 16, ultrasonic 14 ahead, camera 18 ahead with 55 degrees and 150 range,
  gripper sensor (arm down) 22 ahead, claw point 21 ahead. Arm down = shoulder 140 degrees or more.
- Goal radius 20 by default; the car stops with its front 2 cm outside the circle. Search turns 40 degrees, one full turn.
- The body is never inside the circle: the car's turning point stays at least `radius + 17 + 2` from the circle's centre
  (more than the 18.8 cm its corners reach). This holds for every drive the dashboard plans itself (Collect's approach, the
  pick move's drive, the way to the release place, the way back to the start, the path map's Run). Hand driving is yours.
- No obstacle handling beyond what exists: a ball in the way of a drive stops it as it does now.
- Map frame as `PathTracker`: heading in degrees, + = left, 0 = +y; forward is `(-sin h, cos h)`.

## Review Focus

- Car already inside the keep-out when it is to release: it backs away first (Task 6).
- A ball on the far side of the circle: the car goes around, never through (Task 6).
- A ball beside the circle: neither the approach nor the pick move's own 10 cm drive may take the body in (Task 6).
- "Release in goal area" with no goal placed: Collect refuses and says so (Task 6).
- Balls already in the circle ahead of the car do not stop it short of the release place (Task 6).

---

### Task 1: Car dimensions and goal-area geometry

**Files:** Create `Dashboard/helpers/car_dims.py`, `Dashboard/helpers/goal_area.py`, `Dashboard/tests/test_goal_area.py`.

**Interfaces — Produces:**
- `CarDims(length=34, width=16, ultrasonic=14, camera=18, fov=55, camera_range=150, gripper_sensor=22, claw=21)` (frozen
  dataclass); `load_dims(path) -> CarDims` (defaults when missing or bad), `save_dims(path, dims)`.
- `Goal(x, y, radius=20.0)`; `GAP_CM = 2.0`.
- `forward(heading) -> (fx, fy)`; `heading_to(from_xy, to_xy) -> deg`.
- `keepout(goal, dims) -> float` = `radius + max(length / 2 + GAP_CM, hypot(length / 2, width / 2) + 0.2)`.
- `body_inside(pose, goal, dims) -> bool`: any point of the car's rectangle lies inside the circle.
- `allowed_drive(pose, cm, goal, dims) -> float`: the signed part of a straight drive that keeps the turning point out of the
  keep-out; from inside it, a drive that moves away is allowed in full, one that moves closer gives 0.
- `release_pose(pose, goal, dims) -> (x, y, heading)`: on the keep-out circle on the car's side, facing the centre.
- `crosses(a, b, goal, dims) -> bool` (0.5 cm tolerance); `way_round(a, b, goal, dims) -> list[(x, y)]`: the points to go
  by, on the shorter side, so that no leg of `a -> points -> b` crosses; empty when `a -> b` does not. Points on a ring 10 cm
  outside the keep-out, at most 45 degrees apart, then every point that can be skipped is dropped.
- `drop_inside_cm(dims) -> float` = `claw - (keepout - radius)`.
- `in_goal(goal, x, y, margin=0.0) -> bool`.
- `reading_outside_goal(pose, cm, goal, dims) -> float | None`: None when what the ultrasonic hit lies inside the circle
  (margin 3).

- [ ] **Step 1: Write the failing tests** (`pose = (x, y, heading)`, `G = Goal(0, 100, 20)`, `D = CarDims()`)

```python
def test_the_keep_out_is_the_radius_the_half_length_and_two_cm(self):
    self.assertEqual(keepout(G, D), 39.0)
    wide = CarDims(width=24)                                                                    # corners reach 20.8 cm
    self.assertGreater(keepout(G, wide) - G.radius, math.hypot(17, 12))
def test_the_body_inside_the_circle_is_noticed(self):
    self.assertFalse(body_inside((0, 61, 0), G, D))                                             # front at y 78, edge at 80
    self.assertTrue(body_inside((0, 64, 0), G, D))
    self.assertFalse(body_inside((0, 61, 90), G, D))
def test_a_drive_at_the_circle_stops_at_the_keep_out(self):
    self.assertAlmostEqual(allowed_drive((0, 0, 0), 90.0, G, D), 61.0)
    self.assertAlmostEqual(allowed_drive((0, 0, 0), 40.0, G, D), 40.0)
    self.assertAlmostEqual(allowed_drive((0, 0, 180), -90.0, G, D), -61.0)        # reversing into it
def test_a_drive_past_it_is_not_clipped(self):
    self.assertAlmostEqual(allowed_drive((60, 0, 0), 200.0, G, D), 200.0)
def test_from_inside_only_a_drive_away_is_allowed(self):
    self.assertEqual(allowed_drive((0, 70, 0), 5.0, G, D), 0.0)
    self.assertEqual(allowed_drive((0, 70, 0), -20.0, G, D), -20.0)
def test_the_release_place_faces_the_centre_from_the_cars_side(self):
    x, y, h = release_pose((50, 100, 0), G, D)
    self.assertAlmostEqual(math.hypot(x - 0, y - 100), 39.0); self.assertAlmostEqual(x, 39.0)
    fx, fy = forward(h); self.assertAlmostEqual(fx, -1.0); self.assertAlmostEqual(fy, 0.0, places=6)
def test_the_claw_reaches_two_cm_inside(self):
    self.assertEqual(drop_inside_cm(D), 2.0)
def test_a_way_through_the_circle_goes_round(self):
    for a, b in (((0, 20), (0, 180)), ((0, 61), (0, 139))):                        # the second hugs the keep-out
        self.assertTrue(crosses(a, b, G, D)); path = [a, *way_round(a, b, G, D), b]
        self.assertFalse(any(crosses(p, q, G, D) for p, q in zip(path, path[1:])))
    self.assertEqual(way_round((60, 0), (60, 200), G, D), [])
def test_a_reading_of_a_ball_inside_the_circle_is_not_an_obstacle(self):
    self.assertIsNone(reading_outside_goal((0, 45, 0), 41.0, G, D))                # sensor at y 59, hit at y 100
    self.assertEqual(reading_outside_goal((0, 0, 0), 30.0, G, D), 30.0)
def test_dims_survive_saving_and_a_bad_file_gives_the_defaults(self):
    save_dims(self.file, CarDims(claw=24.0)); self.assertEqual(load_dims(self.file).claw, 24.0)
    self.file.write_text("garbage"); self.assertEqual(load_dims(self.file), CarDims())
```

- [ ] **Step 2: Run** `... -p test_goal_area.py`. Expected: FAIL, no module.
- [ ] **Step 3: Implement** both modules. Segment/circle by the closest point of the segment to the centre.
- [ ] **Step 4: Run** all tests. Expected: OK.

### Task 2: The simulated car

**Files:** Create `Dashboard/helpers/sim_world.py`, `Dashboard/tests/test_sim_world.py`.

**Interfaces — Consumes:** `CarDims`, `Goal`, `forward`. **Produces:** `SimWorld(dims=CarDims(), seed=1, perfect=False)` with
`x, y, h`, `balls: list[[x, y]]`, `goal`, `servos: {0..3: angle}`, `holding: bool`, `command(text)`, `step(dt)`,
`distance_text()`, `mpu_text()`, `encoder_text()`, `tof_text()` (the firmware's formats), `claw_point() -> (x, y)`,
`arm_down() -> bool`, `place_random(n, area=120)`.

Commands: `U D L R S`, `P<pct>`, `Q<pct>`, `M<cm> <pct> [assist]` (30 cm/s at 100, 15 at 50; state 1 driving, 2 stopping for
0.3 s, 0), `Y<deg>` (100 deg/s, stops about 1 degree short), `V<i> <angle> <speed>`, `H<i> <angle>`, `Z`, `E`; others ignored.
Imperfect: drive 0.97–1.05, turn short 0.8–1.4 degrees. The
encoders and gyro report what the car really did (the map stays true; sensor drift is not simulated). Jaws closing past 150 with the arm down take a ball within 5 cm of the
claw; opening below 90 drops a held ball at the claw. Ultrasonic: 2.5 with the arm down, else the nearest ball within 10
degrees up to 200, else -1. Gripper: 60 mm holding; arm down: ball ahead within 10 degrees of its sensor; else -1.

- [ ] **Step 1: Write the failing tests** (`perfect=True`; `run(w, s)` steps 0.05 s): `M50 50 3` ends `y == 50`, encoder
  fields `...,50.0,50.0,0.0,0.0,0` and state went 1→0; `Y90` ends `h == 90` and `mpu_text()` starts `"90.0,"`; imperfect
  `Y90` ends between 88.4 and 89.4; `S` stops a drive part way; `V2 150 600` then `V0 170 600` over a ball at the claw
  point sets `holding` and removes the ball, `tof_text() == "60"`; ball 8 cm off the claw is not taken; `V0 0 600` while
  holding puts one ball at the claw point; held ball is not released by `V2 90 60`; ultrasonic `"2.5"` arm down, a ball
  30 cm ahead of the sensor reads `"30.0"` arm up, none reads `"-1"`; `place_random(5)` gives 5 balls at least 15 apart and
  none within 35 of the car or inside a goal.
- [ ] **Step 2: Run.** Expected: FAIL. **Step 3: Implement.** **Step 4: Run all.** Expected: OK.

### Task 3: The pretend camera and ball positions

**Files:** Create `Dashboard/helpers/sim_camera.py`, `Dashboard/tests/test_sim_camera.py`; modify `helpers/ball_distance.py`.

**Interfaces — Produces:**
- `ball_distance.rough_ahead_cm(bottom_ratio) -> float` = `7.7 / max(bottom_ratio - 0.25, 0.01)` (cm ahead of the camera);
  `ball_distance.ball_position(pose, x_ratio, bottom_ratio, dims) -> (x, y)`.
- `sim_camera.detections(world, rng, width=640, height=480) -> list[Detection]`: balls within the view, 6–150 cm ahead; box
  bottom `0.25 + 7.7 / ahead`, side `3500 / ahead` px; imperfect: 5 % missed, 1.5 px and 0.2 % wobble.
- `SimCamera(world)`, `SimDetector(world)` with the attributes and methods the dashboard uses of `CameraWorker` /
  `DetectorWorker` (`snapshot`, `latest`, `latest_frame`, `enabled`, `conf`, `error`, `stop_event`, `start`, `lock`,
  `message`, `connected`, `fps`, `link_kbps`, `rotate`, `recorder`, `last_jpeg`, `host`); `SimCamera.snapshot()` returns a
  drawn picture. A result is made at most every 0.2 s.

- [ ] **Step 1: Failing tests:** a ball straight ahead is at `x_ratio` 0.5; 20 degrees left of the camera's view gives
  `x_ratio < 0.2`; one 40 degrees off or behind or 160 cm away is not seen; nearer balls have lower bottoms; a held ball is
  not seen; `ball_position` of a detection puts a ball 60 cm away back within 2 cm (perfect) at headings 0 and 135;
  `latest_frame()` is None until `enabled`.
- [ ] **Step 2–4:** fail, implement, all OK.

### Task 4: Collect searches

**Files:** Modify `helpers/ball_approach.py`; test `tests/test_ball_approach.py`.

**Interfaces — Produces:** `Approach.SEARCH_STEP_DEG = 40.0`, `SEARCH_TURNS = 9`; with no ball (after the existing
back-up recoveries) it turns a step instead of aborting; seeing a steady ball resets the count; after `SEARCH_TURNS`
steps it ends with status `"Stopped: no more balls"`. Search turns do not count toward `MAX_DECISIONS`; each restarts the
attempt's time limit.

- [ ] **Step 1: Failing tests:** no ball for `NO_BALL_S` → one `start_turn(40.0)`; nine empty turns → abort `no more balls`,
  never a drive; a ball appearing after three turns is approached and the count starts again; existing "lost the ball"
  tests are updated to expect the search (list each changed test for the user).
- [ ] **Step 2–4:** fail, implement, all OK.

### Task 5: Simulation mode and the button

**Files:** Modify `helpers/paths.py`, `dashboard.py`; create `Dashboard/tests/test_sim_dashboard.py`.

**Interfaces — Produces:** `paths.DATA_DIR` is `data/sim` when `"--sim" in sys.argv`; `Dashboard.sim: SimWorld | None`;
`Dashboard._sim_tick(now)` (called by `_pump`) steps the world and feeds `_on_distance`, `_on_mpu`, `_on_encoder`,
`_on_tof`; `_send` hands commands to `sim.command` and never to Bluetooth; `Dashboard.run_simulation()` starts
`[sys.executable, dashboard.py, "--sim"]` once while it lives. In simulation: title ends "(simulation)", car badge
"Simulated car", path map and Collect open by themselves, the Moves and Pulse chart buttons are absent, `data/sim/grab_spot.json`
is created as `GrabSpot(0.5, 17.0)` if missing.

- [ ] **Step 1: Failing tests:** with `--sim`: no `ble_thread`, `connected.is_set()`, `CameraWorker` never constructed
  (patched to raise); `_send("M20 50 3")` reaches the world and not `asyncio.run_coroutine_threadsafe`; ticking 3 s moves
  `tracker.y` to about 20; `paths.DATA_DIR.name == "sim"` in a subprocess run with `--sim`; without `--sim` the header has
  "Run simulation" and pressing twice calls `Popen` once (patched), again after `poll()` returns 0.
- [ ] **Step 2–4:** fail, implement, all OK.

### Task 6: Release in the goal area, keep out, keep collecting

**Files:** Modify `helpers/ball_delivery.py`, `dashboard.py`; tests `test_ball_delivery.py`, `test_collect_window.py`.

**Interfaces — Consumes:** Tasks 1, 3, 4. **Produces:**
- `Delivery(..., back_off_cm=0.0)`: after the release move, a drive of `-back_off_cm` at 50 (state "clearing"), then done.
- `Dashboard.goal: Goal | None`, `Dashboard.dims: CarDims`.
- Collect window: `release_to_var` (`"start"` / `"goal"`), `keep_var`; defaults `"start"`, off; in simulation `"goal"`, on.
- Goal release: home = `release_pose(...)` taken when the delivery starts; `back_off_cm = 6`; `Delivery(..., near_cm=)`
  (default `NEAR_START_CM`) is 0, so an obstacle short of the area never counts as arrived. From inside the keep-out the car
  first reverses to the release place.
- The way there ends with a short straight leg, so a long drive's overshoot cannot reach the circle: `return_to` goes by the
  point 15 cm farther out on the same line (`stage` argument), then to the release place.
- `Dashboard.return_to` and the path map's Run insert `way_round` points (goal placed, either release choice).
- `moves.forward_cm(move) -> float`: the farthest forward a move's drive steps take the car (pick.json: 10).
- `GoalGuardCar(car, window)`: every Collect approach drive is clipped by `allowed_drive`; one clipped to under 3 cm returns
  False and marks `blocked`. `GoalGuardPlayer(player, window)`: a move whose `forward_cm` is not allowed in full is not
  started and marks `blocked`. On `blocked` the window drives to the point on the far side of the ball from the goal's centre
  (35 cm from the ball, facing it, via `return_to`) and starts a new approach. Blocked again for that ball: its position is
  skipped like a ball in the goal, and the end status adds "N left beside the goal".
- Detections whose `ball_position` is inside the goal (margin 8) are dropped before the tracker.
- While delivering to the goal the path runner's distance goes through `reading_outside_goal`.
- With `keep_var`, a finished delivery starts a new approach; the end status is `"Done: N balls delivered"`.

- [ ] **Step 1: Failing tests:** delivery with `back_off_cm=6` drives back only after the release finished; `release_to`
  "goal" without a goal → Collect refuses, status mentions "goal area", no car calls; the return goes to the release pose,
  not the start, by way of the staging point; a car at `keepout - 10` reverses 10 first; a start on the far side of the goal is
  reached by `way_round` points; a goal delivery stopped by an obstacle 20 cm short releases nothing; a detection inside the
  goal never becomes `tracker.ball()`; the guard clips an approach drive; the pick move from `keepout + 4` facing the centre is
  not started; the first block leads to one `return_to` beyond the ball, the second skips it and says `left beside the goal`;
  keep on: after a delivery a new approach starts, and "no more balls" after one delivery gives `Done: 1 balls delivered`; the
  runner's distance is None for a ball inside the goal during delivery, unchanged otherwise.
- [ ] **Step 2–4:** fail, implement, all OK.

### Task 7: The simulation's map

**Files:** Modify `dashboard.py` (`PathWindow`); test `test_sim_dashboard.py`.

**Interfaces — Produces:** the map draws the goal circle (`tags=("goal",)`), the world's balls (`"ball"`), camera estimates
(`"seen"`), the camera's view cone (`"view"`) and the claw reaching past the body when the arm is down (`"claw"`). In
both modes (the real car uses the goal too): `Place goal`, radius box, `Remove goal`. In simulation also: `Add ball`,
`5 random balls`, `Clear`, `Collect`, `STOP`, a `Perfect` tick box, a field for every `CarDims` value, and the text
`"ball lands N cm inside"`. `PathWindow.click_mode` is `"ball"` (click adds a ball; clicking one removes it), `"goal"` or
`"path"`. The goal is not saved between runs.

- [ ] **Step 1: Failing tests:** a click in ball mode adds a ball at the clicked place, a second click on it removes it; goal
  mode sets `app.goal` with the box's radius and then returns to ball mode; "5 random balls" gives 5 `ball` items; the
  items for goal, view and claw exist when they should; changing claw to 26 updates `app.dims`, the saved file and the
  "7 cm inside" text; outside simulation the goal controls exist and the ball and dimension controls do not.
- [ ] **Step 2–4:** fail, implement, all OK.

### Task 8: Whole runs, measured

**Files:** Create `Dashboard/tests/test_sim_end_to_end.py`; a throwaway script in the scratchpad.

- [ ] **Step 1: Test** on the real dashboard in simulation with a patched clock (0.05 s a pump): a goal and one ball in
  view → the ball ends inside the goal; `body_inside` on the world's true pose is False at every step. A second case with two
  balls, one on the far side of the circle.
- [ ] **Step 2: Run; fix what it finds** (systematic debugging; a test for every fix).
- [ ] **Step 3: Measure** 100 random layouts (1–5 balls, imperfect): share of balls in the goal, runs with the body ever
  inside the circle (expected: 0), time per ball. Report the numbers and every failure kind.
- [ ] **Step 4:** Take screenshots of the simulation window and report what it looks like.
