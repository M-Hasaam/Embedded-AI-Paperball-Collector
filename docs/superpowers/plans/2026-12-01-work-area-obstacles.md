# Work Area and Obstacles Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Collect stays inside a given work area, searches all of it, and gets round obstacles, in the simulation and on the
real car.

**Architecture:** Screen-free modules in `Dashboard/helpers/` hold the geometry (`work_area`, `obstacles`, `fence`) and the
behaviour (`sidestep`, `travel`). One `Fence` answers "how far may the car drive, may it go this way, is this ball to be
ignored" for the goal area, the work area and the red lines together. `CollectWindow` and the dashboard only wire them in. The
pretend car gains rectangles its sensors see.

**Tech Stack:** Python 3.12, Tkinter, `unittest`, NumPy, OpenCV.

**Spec:** [docs/superpowers/specs/2026-12-01-work-area-obstacles-design.md](../specs/2026-12-01-work-area-obstacles-design.md)

## Global Constraints

- Branch `simulation-and-goal-area`. Do **not** commit or stage: the user commits or asks for it.
- All tests: `py -3.12 -m unittest discover -s Dashboard/tests` from the repository root. Expected: `OK`. Set
  `PYTHONDONTWRITEBYTECODE=1`. One test or simulation process at a time (the owner's laptop).
- Files keep CRLF line endings. No firmware changes. `--sim` never reaches Bluetooth, the camera or the real car's files.
- Work area: length 600, width 400, turning point starts 30 in from the near edge, centred, facing along the length; margin 5.
  On by default in the simulation, off on the real dashboard.
- The car's turning point stays at least `hypot(17, 8) + 5` (23.8) inside every edge, so that no turn takes the body out.
- Search spots at most 150 apart. Sidestep: steps of 25, at most 8 a side. Stop at least 20 short of an obstacle in
  Collect's own travelling.
- Map frame as `PathTracker`: heading in degrees, + = left, 0 = +y, forward `(-sin h, cos h)`.
- A red line is an entry `[x, y, heading]` of `PathTracker.obstacles` (already drawn, cleared by Clear path), across the
  heading it was seen at. It is drawn as now (`WALL_WIDE_CM`, 14); for keeping clear it counts as 20 wide.
- Manual driving is not limited.

## Review Focus

- The car is outside the margin when Collect starts (driven there by hand): it only drives back in, never farther out (Task 2).
- A goal area partly outside the work area, or a work area too small to turn in: Collect refuses and says so (Tasks 1, 2).
- Blocked on every side with a ball in the jaws: it stops, says so, and does not release (Task 8).
- An obstacle beside the release place, the start or a search spot: attempts are counted and the run ends; no endless
  sidestepping (Tasks 7, 8).
- Clear path or STOP during a sidestep or a drive to a search spot: everything stops and stays stopped (Tasks 4, 8).

---

## Stage 1: the work area

### Task 1: Work area geometry

**Files:** Create `helpers/work_area.py`, `tests/test_work_area.py` (all paths under `Dashboard/`).

**Interfaces — Produces:**
- `LENGTH_CM, WIDTH_CM, START_IN_CM, MARGIN_CM, SPOT_SPACING_CM = 600.0, 400.0, 30.0, 5.0, 150.0`
- `inset(dims) -> float` = `hypot(dims.length / 2, dims.width / 2) + MARGIN_CM`
- frozen dataclass `WorkArea(x=0.0, y=0.0, heading=0.0, length=600.0, width=400.0)`, `(x, y, heading)` the start pose, with:
  `corners() -> [(x, y)] * 4`; `local(point) -> (along, across)` (along from the near edge, across from the centre line, + =
  right); `contains(point, inset=0.0) -> bool`; `body_inside(pose, dims) -> bool` (all four body corners at least
  `MARGIN_CM` inside); `allowed_drive(pose, cm, dims) -> float` (signed; from outside, only a drive that gets no corner of the
  allowed rectangle farther away); `clamp(point, dims) -> (x, y)`; `holds_goal(goal) -> bool` (whole circle inside);
  `too_small(dims) -> bool` (either side under `2 * inset(dims) + 10`); `search_spots(dims) -> [(x, y)]` (cell centres of a
  grid of `ceil(length / 150)` by `ceil(width / 150)` cells, each clamped).
- `load_area_settings(path) -> (on, length, width) | None`, `save_area_settings(path, on, length, width)`.

- [ ] **Step 1: Failing tests** (`A = WorkArea()`, `D = CarDims()`)

```python
def test_the_default_area_lies_ahead_of_the_start(self):
    self.assertEqual(sorted(A.corners()), [(-200, -30), (-200, 570), (200, -30), (200, 570)])
    self.assertEqual(A.local((0, 0)), (30, 0))
def test_the_start_pose_is_inside_with_the_whole_body(self):
    self.assertTrue(A.body_inside((0, 0, 0), D)); self.assertFalse(A.body_inside((0, -10, 0), D))
def test_a_drive_is_cut_at_the_margin(self):
    self.assertAlmostEqual(A.allowed_drive((0, 0, 0), -50, D), -(30 - inset(D)))
    self.assertAlmostEqual(A.allowed_drive((0, 0, -90), 500, D), 200 - inset(D))
    self.assertEqual(A.allowed_drive((0, 0, 0), 100, D), 100)
def test_from_outside_only_a_drive_back_in(self):
    self.assertEqual(A.allowed_drive((0, -60, 0), -10, D), 0.0); self.assertEqual(A.allowed_drive((0, -60, 0), 40, D), 40)
def test_it_turns_with_the_start_pose(self):          # heading 90: the 600 runs toward -x
    self.assertTrue(WorkArea(10, 20, 90).contains((-500, 20))); self.assertFalse(WorkArea(10, 20, 90).contains((100, 20)))
def test_the_search_spots_cover_it(self):
    spots = A.search_spots(D); self.assertEqual(len(spots), 12)
    for corner_cell in ((-200, -30), (200, 570)):
        self.assertLess(min(math.dist(s, corner_cell) for s in spots), 150)
    self.assertTrue(all(A.contains(s, inset(D)) for s in spots))
```
  plus: `holds_goal` true/false at an edge; `too_small` for 40 x 400; settings round trip, missing and garbage files → None.

- [ ] **Step 2:** run `-p test_work_area.py`. Expected: FAIL (no module). **Step 3:** implement. **Step 4:** all tests OK.

### Task 2: One fence for everything the car keeps to

**Files:** Create `helpers/fence.py`, `tests/test_fence.py`; modify `helpers/goal_guard.py`, `helpers/goal_area.py`,
`dashboard.py`; update `tests/test_goal_release.py`.

**Interfaces — Consumes:** Task 1. **Produces:**
- `Fence(dims, goal=None, area=None)`: `allowed_drive(pose, cm) -> float` (the smallest of the limits); `hides(place, pose)
  -> bool` (a ball to leave alone: in the goal with margin 8, or outside the area); `clamp(point) -> (x, y)`;
  `way(start, end) -> list[(x, y)] | None` (points to go by; None when no side of the goal stays inside the area).
- `goal_area.way_round(a, b, goal, dims, inside=None)`: tries the shorter side, then the longer; `inside(point) -> bool`
  rejects points; returns None when both are rejected (`[]` still means the straight way is clear).
- `goal_guard.GoalGuardCar(car, fence, on_block)` / `GoalGuardPlayer(player, car, fence, on_block)`: `fence()` returns a
  `Fence` or None; they use `fence.allowed_drive`.
- `Dashboard.work_area: WorkArea | None`, `Dashboard.set_work_area(on, length, width)` (placed at the car's pose; saved to
  `data_file("work_area.json")`), `Dashboard.fence() -> Fence | None`.
- `DashboardWorld` drops balls by `fence.hides`; `return_to`, `path_run_plan`, `path_return` clamp places and use
  `fence.way` (None → the runner does not start and says "no way inside the work area"); `path_clear` moves the area to the
  new start. `CollectWindow.collect` refuses: area `too_small`, goal release with `not area.holds_goal(goal)`.

- [ ] **Step 1: Failing tests:** the guard clips a drive at the area edge and at the goal, whichever is nearer; from outside
  the margin a drive farther out is refused; `hides` for a ball in the goal / outside the area / neither; `way` around a goal
  that touches the right edge goes by the left; None when the goal spans the width; Collect refuses both cases and drives
  nowhere; `path_clear` re-places the area; a waypoint outside is clamped in.
- [ ] **Step 2–4:** fail, implement, all OK.

### Task 3: The work area on the maps

**Files:** Modify `dashboard.py` (`PathWindow`), `helpers/sim_world.py` (`place_random` inside an area); tests
`test_sim_dashboard.py`, `test_sim_world.py`.

**Interfaces — Produces:** both maps: a row `Work area` tick, `length` and `width` boxes (cm, 100–2000, else put back), calling
`app.set_work_area`; drawn as a dashed rectangle (`tags=("area",)`) and included in the fitted view. Simulation: on at start,
`5 random balls` lands inside it. `PathWindow.area_var`, `area_length_var`, `area_width_var`, `area_box`. The simulation's
"Perfect car and camera" tick moves to the speed row.

Existing tests whose balls lie outside the default area switch it off in their setup; list each in the report.

- [ ] **Step 1: Failing tests:** sim starts with the area on, 600 x 400, drawn; unticking removes it; typing 300 x 200 redraws
  with those sizes; bad text is put back; the real map has the row, unticked; ticking it places the area at the car's current
  pose; random balls inside; controls still fit at 1130 x 740.
- [ ] **Step 2–4:** fail, implement, all OK.

### Task 4: Searching the whole area

**Files:** Modify `dashboard.py` (`CollectWindow`); tests `test_collect_window.py`, `test_sim_end_to_end.py`.

**Interfaces — Consumes:** Tasks 1, 2. **Produces:** with a work area, an approach ending "no more balls" drives to the nearest
unvisited spot (`car.start_return(x, y, heading_to(car, spot))`) and starts a new approach there; a spot whose drive fails is
skipped; the visited set empties after each delivery; when none is left the run ends as now ("no more balls", count, come
home). State `CollectWindow._to_spot`; status "Driving to search spot k of n". Without an area nothing changes.

- [ ] **Step 1: Failing tests:** after the full turn it drives to the nearest spot; all 12 empty → ends "no more balls", one
  visit each; a failed drive skips the spot; after a delivery the spots count anew; STOP and Clear path during the drive end
  the run; a number of balls reached stops before further spots. End to end: a ball 4 m ahead, outside camera range, ends up
  in the goal area and `body_inside` the work area holds at every step.
- [ ] **Step 2–4:** fail, implement, all OK.

## Stage 2: obstacles

### Task 5: Red lines as things to keep clear of

**Files:** Create `helpers/obstacles.py`, `tests/test_obstacles.py`; modify `helpers/fence.py`.

**Interfaces — Produces:** `WIDE_CM = 20.0`; `segment(mark) -> ((x, y), (x, y))`; `blocks(marks, a, b, dims) -> bool` (the
straight way passes within `dims.width / 2 + 3` of a line); `allowed_drive(marks, pose, cm, dims) -> float` (the turning point
stays `hypot(17, 8) + 1` from every line; driving away is always allowed). `Fence(..., marks=())`: `allowed_drive` includes the
lines and `hides` is also true when `blocks(marks, pose, place)`. `way` does not plan round lines: `RoundingCar` steps round.

- [ ] **Step 1: Failing tests:** a drive at a line is cut short; past its end by more than the clearance is free; away is free;
  `blocks` for a way through, beside and short of a line; a ball behind a line is hidden from there and not from the side.
- [ ] **Step 2–4:** fail, implement, all OK.

### Task 6: Obstacles in the simulation

**Files:** Modify `helpers/sim_world.py`, `helpers/sim_camera.py`; tests `test_sim_world.py`, `test_sim_camera.py`.

**Interfaces — Produces:** `SimWorld.obstacles: list[list[(x, y)]]` (four corners each, so that rebase can turn them);
`add_obstacle(corner_a, corner_b)`, `obstacle_at(place) -> int | None`, `place_random_obstacles(n)` (20–60 cm sides, clear of
the car, balls and goal, inside the area); `area: WorkArea | None`; `touched: bool`, `left_area: bool` (set in `step`, cleared
by `rebase`). Both distance sensors see the nearest face in their cone; a ball whose straight way from the camera crosses an
obstacle is neither detected nor drawn; obstacles are drawn as blocks, farther first.

- [ ] **Step 1: Failing tests:** ultrasonic reads the face at its distance, and a nearer ball first; a block beside the cone is
  not read; the gripper sensor reads a face with the arm down; a ball behind a block is not seen, one beside it is; driving
  into a block sets `touched`, out of the area `left_area`; rebase turns the blocks; random blocks keep clear.
- [ ] **Step 2–4:** fail, implement, all OK.

### Task 7: Stepping round

**Files:** Create `helpers/sidestep.py`, `helpers/travel.py`, `tests/test_sidestep.py`.

**Interfaces — Consumes:** `Fence`. **Produces:**
- `Sidestep(car, world, fence, target)` — `car`: `position, start_turn, start_drive, motion_active, motion_ok, stop,
  connected`; `world.reading() -> Reading | None`; `fence() -> Fence`. `start(now) -> bool`, `tick(now)`, `abort(reason)`,
  `active`, `ok`, `status`, `log`. `STEP_CM = 25`, `MAX_STEPS = 8`, `CLEAR_CM = 50`, `SETTLE_S = 0.6`.
  First side: the one the target bears to from the blocked heading (left when dead ahead). Per step: turn 90 to the side,
  require the fence to allow the full step and the reading to be over `STEP_CM + 20` (else the side fails), drive, turn to
  face the target, judge a reading taken after the car stood still. Clear (None, over `CLEAR_CM`, or beyond the target):
  one more step along, look again, then `ok`. A failed side drives back to where it began and tries the other; both failed
  → `ok False`.
- `RoundingCar(car, world, fence, marks)` (`marks` = the red-line list) — everything of `car`, plus: `start_return(x, y, heading, stage=0.0)`, `tick(now)`,
  `motion_active()`, `motion_ok()`, `failure()`, `blocked: bool`, `stop()`. It starts a `Sidestep` at once when a red line
  `blocks` the way, or when the drive fails with "obstacle"; then drives again. `MAX_AROUND = 4`; after that `blocked`, with
  failure "no way round the obstacle". When the camera shows a ball straight ahead at the stop, the new red line is removed.

- [ ] **Step 1: Failing tests** (fake car recording calls, scripted readings): turns toward the target's side first; one step,
  clear, one extra step, ok; two blocked looks → three steps; reading too short along the side → drives back, tries the other;
  fence refusing the step → other side; eight blocked steps both ways → not ok, and the number of drives is bounded; STOP mid
  step stops the car and stays; RoundingCar: clear drive passes through; "obstacle" failure → sidestep → second
  `start_return`; four rounds → `blocked`; a ball ahead leaves no red line.
- [ ] **Step 2–4:** fail, implement, all OK.

### Task 8: Collect gets round obstacles

**Files:** Modify `dashboard.py` (`CollectWindow`, `PathRunner`, `Dashboard.fence`); tests `test_collect_window.py`,
`test_goal_release.py`.

**Files also:** `helpers/ball_approach.py`, `tests/test_ball_approach.py`.

**Interfaces — Consumes:** Tasks 4, 5, 7. **Produces:**
- `Dashboard.fence()` passes `marks=tracker.obstacles`. `PathRunner.stop_floor: float` (0 normally, 20 while Collect travels):
  `_stop_cm` is never below it.
- Collect's delivery, spot and home drives go through one `RoundingCar`, ticked by the window.
- `Approach` also ends "something is closer than the ball" when it has backed up to look, still sees no ball and the reading
  stays under `pick_max + 20` (instead of searching on past it).
- When an approach ends so, or a drive is refused by a red line, the window marks the reading as a red line (unless a ball in
  the picture explains it) and starts a new approach (which looks round); after 8 such ends without a delivery the run stops
  "cannot get to the remaining balls".
- A goal delivery that ends `blocked` tries the release place turned 60, -60, 120, -120, 180 degrees round the goal, ball
  still held; none works → status "Stopped: no way to the goal area, the ball is still held", no release.
- Spot blocked → next spot. Way home blocked → "could not get back to the start".

- [ ] **Step 1: Failing tests:** each rule above (the approach's: backed up, no ball, reading 25 → ends so; reading 80 →
  searches as before), plus: after an approach is blocked the ball behind the line is ignored from
  there; a blocked delivery calls no release move; six blocked release places end the run; STOP and Clear path during a
  sidestep leave nothing driving.
- [ ] **Step 2–4:** fail, implement, all OK.

### Task 9: Drawing obstacles

**Files:** Modify `dashboard.py` (`PathWindow`); test `test_sim_dashboard.py`.

**Interfaces — Produces:** `Add obstacle` button (`obstacle_button`, `click_mode "obstacle"`: press and drag draws a
rectangle at least 5 on a side; the drag does not pan), `Random obstacles` (3), `Clear` also removes obstacles, right-click on
one removes it (balls first). Blocks drawn with `tags=("block",)`; the red lines stay as now. The map's status adds "TOUCHED
an obstacle" / "LEFT the work area" while the pretend car reports it.

- [ ] **Step 1: Failing tests** with real mouse events: drag makes a block of the dragged size and the view stays; a tiny drag
  makes none; right-click removes it; random gives 3; Clear empties; the status lines; controls fit at 1130 x 740.
- [ ] **Step 2–4:** fail, implement, all OK.

### Task 10: Whole runs

**Files:** Modify `tests/test_sim_end_to_end.py`; a throwaway script in the scratchpad.

- [ ] **Step 1: Tests** on the real dashboard in simulation, watching `touched`, `left_area` and the goal at every step: a
  block between the car and a ball; one between the ball and the goal; a wall across the whole way → stops holding the ball; a
  far ball found by the spots with blocks about.
- [ ] **Step 2: Run; fix what it finds** (systematic debugging; a test for every fix).
- [ ] **Step 3: Ask the user** before measuring; then at most 20 random layouts, one at a time at low priority: balls
  delivered, layouts with any touch / leaving / goal intrusion (expected 0), time, and each failure kind.
- [ ] **Step 4:** Screenshot of the window with an area and obstacles; look at it.
