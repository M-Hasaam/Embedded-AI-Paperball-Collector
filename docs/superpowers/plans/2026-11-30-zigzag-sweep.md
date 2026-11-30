# Zigzag Sweep Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The simulated car sweeps the arena in back-and-forth lanes, goes around obstacles, returns to where it left off,
and no longer does a 360 degree spin to find the bin.

**Architecture:** Pure lane geometry goes in `sim/lanes.py`. The existing lane search in `sim/brain.py` changes from
"drive to the lane's end point" to "follow the lane by short targets along it", reusing `_goto` for detours. A new
`_look_for_bin` runs before any full scan on the way home, for both searches.

**Tech Stack:** Python 3.12, `unittest`, Pillow, Tkinter.

**Spec:** [docs/superpowers/specs/2026-11-30-zigzag-sweep-design.md](../specs/2026-11-30-zigzag-sweep-design.md)

## Global Constraints

- Branch `Simulation`. Commands run from `Simulation/`.
- The brain uses only `CarAPI`: gyro, encoders, ultrasonic, camera, gripper sensor. Drives at 100% or 50% only.
- Lanes: along the longer side, 70 cm apart, 25 cm from the walls; the second pass runs across.
- No full 360 degree spin in the zigzag search, except as the last resort when the bin cannot be found.
- Tests first. Existing tests keep passing; every changed old test is reported to the user.
- Files keep CRLF line endings. No firmware changes.
- Do **not** commit: the user commits or asks for it. Earlier uncommitted work is already in the tree.
- Test command (all): `py -3.12 -m unittest discover -s tests -p "test_*.py"`. Expected: `OK (expected failures=1)`.

## Review Focus

- A drifted position puts a lane point against a wall: the lane ends and the next begins, no endless pushing (Task 2).
- An obstacle sits on the leave point when the car returns: it skips forward instead of looping (Task 3).
- A ball the car cannot reach lies on the lane: the sweep carries on past it (Task 3).
- The bin is hidden when the car arrives: the full spin still happens, so it cannot get stuck (Task 1).
- The arena is too small for any lane: the search ends cleanly (Task 4).

---

### Task 1: Look toward the bin before spinning

**Files:** Modify `sim/brain.py` (`_go_home`). Test `tests/test_sim_brain.py`.

**Interfaces — Produces:** `PEEK_OFFSETS = (0.0, 36.0, -36.0)`; `Brain._look_for_bin() -> bool`: face the estimated bin
direction plus each offset in turn, take one picture each, stop at the first with the tag (leaving `tag_heading` set).

- [ ] **Step 1: Write the failing tests**

```python
def turned(car):
    return sum(abs((b[3] - a[3] + 180.0) % 360.0 - 180.0) for a, b in zip(car.path, car.path[1:]))


class LookForBinTest(unittest.TestCase):
    def brain(self, obstacles=()):
        car = SimCar(World(400, 300, BIN_XY, obstacles=list(obstacles)), (110.0, 150.0), 90.0, Noise.perfect(), 1)
        return Brain(CarAPI(car), start_est=(70.0, 0.0)), car

    def test_it_turns_to_the_bin_and_sees_it_with_one_picture(self):
        brain, car = self.brain()
        self.assertTrue(brain._look_for_bin())
        self.assertAlmostEqual(car.h % 360.0, 180.0, delta=1.0)
        self.assertAlmostEqual(car.spent["look"], 0.3, places=6)

    def test_a_hidden_bin_costs_three_pictures_and_says_so(self):
        brain, car = self.brain([Obstacle(66, 60, 74, 240)])
        self.assertFalse(brain._look_for_bin())
        self.assertAlmostEqual(car.spent["look"], 0.9, places=6)

    def test_going_home_does_not_spin_all_round_to_find_the_bin(self):
        brain, car = self.brain()
        car.holding, car.held, car.pick_xy, brain.carrying = True, Ball(0.0, 0.0), (car.x, car.y), True
        self.assertTrue(brain._go_home())
        self.assertEqual(car.delivered, 1)
        self.assertLess(turned(car), 200.0)

    def test_a_bin_it_cannot_find_that_way_still_gets_a_full_look(self):
        brain, car = self.brain([Obstacle(66, 60, 74, 240)])
        spins = []
        brain._scan = lambda around=None, span=360.0: spins.append(around) or []
        car.holding, car.held, car.pick_xy, brain.carrying = True, Ball(0.0, 0.0), (car.x, car.y), True
        brain.deadline = 30.0
        brain._go_home()
        self.assertIn(None, spins)
```

- [ ] **Step 2: Run** `py -3.12 -m unittest tests.test_sim_brain.LookForBinTest`. Expected: FAIL, no `_look_for_bin`;
  the spin test fails on the angle turned.
- [ ] **Step 3: Implement.** In `_go_home`, when `_goto` returns `arrived` or `blocked` (after the existing boxed-in
  handling), call `_look_for_bin()` first and `continue` if True. Otherwise `arrived` keeps the full `_scan()`;
  `blocked` no longer scans a sector. The `lost >= 3` turn of 90 degrees stays.
- [ ] **Step 4: Run** the class, then all tests. Expected: PASS.

### Task 2: Follow a lane and go around obstacles

**Files:** Modify `sim/lanes.py`, `sim/brain.py` (`__init__`, `_new_pass`, `_lane_step`).
Test `tests/test_sim_lanes.py`, `tests/test_sim_brain.py`.

**Interfaces — Produces:**
- `lanes.along(a, b, p) -> float`: distance of `p`'s projection along lane `a -> b`, clamped to `0..length`.
- `lanes.point_at(a, b, s) -> (x, y)`.
- `lanes.next_clear(a, b, s, ahead, step, blocked) -> float | None`: the first distance from `min(s + ahead, length)`
  to `length` (in `step`s, `length` included) whose point is not `blocked(x, y)`.
- `Brain.lane_s: float`: how far along the current lane has been swept. Reset to 0 at each lane start.
- `SWEEP_AHEAD = 80.0`, `SWEEP_STEP = 20.0`, `SWEEP_SKIP = 40.0`.
- `route` stays pairs of points; an even `route_i` means "drive to the lane start", odd means "sweep to its end".

- [ ] **Step 1: Write the failing tests**

```python
# test_sim_lanes.py
class SweepGeometryTest(unittest.TestCase):
    A, B = (0.0, 0.0), (300.0, 0.0)

    def test_how_far_along_the_lane_a_place_is(self):
        self.assertEqual([along(self.A, self.B, p) for p in ((30, 40), (-5, 0), (350, 9))], [30.0, 0.0, 300.0])

    def test_the_point_that_far_along(self):
        self.assertEqual(point_at(self.A, self.B, 30.0), (30.0, 0.0))

    def test_the_next_target_is_beyond_what_is_in_the_way(self):
        blocked = lambda x, y: 60 <= x <= 120
        self.assertEqual(next_clear(self.A, self.B, 0.0, 80.0, 20.0, blocked), 140.0)

    def test_near_the_end_the_target_is_the_end(self):
        self.assertEqual(next_clear(self.A, self.B, 260.0, 80.0, 20.0, lambda x, y: False), 300.0)

    def test_nothing_left_to_reach(self):
        self.assertIsNone(next_clear(self.A, self.B, 0.0, 80.0, 20.0, lambda x, y: True))

# test_sim_brain.py
class SweepTest(unittest.TestCase):
    LANE = [(20.0, 80.0), (320.0, 80.0)]                        # in the bin's frame: world (60, 230) to (360, 230)

    def sweep(self, obstacles=(), car_at=(60.0, 230.0), lane_s=0.0):
        car = SimCar(World(400, 300, BIN_XY, obstacles=list(obstacles)), car_at, 0.0, Noise.perfect(), 1)
        brain = Brain(CarAPI(car), start_est=(car_at[0] - BIN_XY[0], car_at[1] - BIN_XY[1]), strategy="lanes",
                      bounds=(-40.0, -150.0, 360.0, 150.0))
        brain.route, brain.route_i, brain.pass_no, brain.lane_s = list(self.LANE), 1, 1, lane_s
        return brain, car

    def finish_lane(self, brain):
        for _ in range(40):
            if brain.route_i != 1:
                break
            brain._lane_step()
        self.assertEqual(brain.route_i, 2, "the lane was never finished")

    def test_it_goes_round_a_box_and_comes_back_to_its_lane(self):
        brain, car = self.sweep([Obstacle(180, 210, 220, 250)])
        self.finish_lane(brain)
        self.assertGreater(car.x, 320.0)
        self.assertAlmostEqual(car.y, 230.0, delta=25.0)
        self.assertLessEqual(car.bumps, 2)

    def test_a_lane_whose_end_is_taken_up_is_given_up(self):
        brain, car = self.sweep([Obstacle(260, 180, 399, 280)])
        self.finish_lane(brain)
        self.assertLessEqual(car.bumps, 3)
```

- [ ] **Step 2: Run** both classes. Expected: FAIL, names missing / `lane_s` unused.
- [ ] **Step 3: Implement.** Odd `route_i`: `s = next_clear(..., self.lane_s, ..., self.map.in_the_way)`. None, or
  `lane_s >= length - LANE_ARRIVE`: next lane. Else `_goto(point_at(s), stop_within=15.0, until=self._spot_ball,
  hop_max=LANE_HOP, max_steps=12)`. `arrived`: `lane_s = s`. `blocked`/`timeout`: `lane_s += SWEEP_SKIP`.
  `until`: raise `lane_s` to the car's `along` only if the car is within 40 cm of the lane. `lane_s` never decreases.
- [ ] **Step 4: Run** the classes, then all tests. Expected: PASS.

### Task 3: Return to the leave point

**Files:** Modify `sim/brain.py` (`_lane_step`). Test `tests/test_sim_brain.py` (`SweepTest`).

**Interfaces — Consumes:** Task 2. **Produces:** `REJOIN_CM = 40.0`: when the car is farther than this from
`point_at(lane_s)` at the start of an odd step, it drives there first (`lane_s` unchanged); if it cannot, `lane_s +=
SWEEP_SKIP`.

- [ ] **Step 1: Write the failing tests** (in `SweepTest`)

```python
    def closest(self, car, x, y):
        return min(math.hypot(px - x, py - y) for px, py, _, _ in car.path)

    def test_back_from_the_bin_it_returns_to_where_it_left_the_lane(self):
        brain, car = self.sweep(car_at=(80.0, 150.0), lane_s=150.0)       # leave point: world (210, 230)
        self.finish_lane(brain)
        self.assertLess(self.closest(car, 210.0, 230.0), 45.0)
        self.assertGreater(car.x, 320.0)

    def test_a_leave_point_that_is_now_covered_is_passed_by(self):
        brain, car = self.sweep([Obstacle(190, 210, 230, 250)], car_at=(80.0, 150.0), lane_s=150.0)
        self.finish_lane(brain)
        self.assertGreater(car.x, 320.0)

    def test_a_ball_it_cannot_reach_does_not_hold_up_the_lane(self):
        brain, car = self.sweep()
        car.world.balls.append(Ball(250.0, 230.0))
        brain.unreachable.append((210.0, 80.0, car.time()))
        self.finish_lane(brain)
        self.assertGreater(car.x, 320.0)
```

Add `import math` at the top of the test file.

- [ ] **Step 2: Run** `SweepTest`. Expected: the return test FAILS (the car heads past the leave point).
- [ ] **Step 3: Implement** the rejoin before choosing the next target. Use `_goto(..., stop_within=25.0,
  until=self._spot_ball)`.
- [ ] **Step 4: Run** all tests. Expected: PASS.

### Task 4: Two passes, then fill the gaps without spinning

**Files:** Modify `sim/brain.py` (`_lane_step`, new `_gap_step`, remove `MAX_LANE_PASSES`). Test `tests/test_sim_brain.py`.

**Interfaces — Produces:** passes = `1 + rechecks`; `GAP_VISITS_MAX = 12`; `Brain.gap_visits: int`;
`Brain._gap_step() -> None`. A gap visit: `map.best_look_point(pos, avoid=self.avoid)`, `_goto` it with
`until=_spot_ball`, face `map.look_direction`, `_range()`, `_look()`, `map.scanned_at`. Never `_scan`. `_done` is set
when coverage reaches `LANE_COVER_DONE`, no point is left, or the visit limit is hit, with the note
`"lanes: the whole floor has been looked at"` or `"lanes: that is as much as the lanes can cover"`.
`"lanes: looking again"` is still noted when a further pass starts (after `map.forget_looks`).

- [ ] **Step 1: Write the failing tests**

```python
class SweepFinishTest(unittest.TestCase):
    def test_it_makes_one_pass_and_one_more_for_each_recheck(self):
        for rechecks in (0, 1):
            r = run_episode("empty", 0, 1800, Noise.perfect(), 0, strategy="lanes", rechecks=rechecks)
            self.assertEqual(len(r.brain.route_log), 1 + rechecks)

    def test_the_zigzag_never_spins_all_round(self):
        calls, original = [], Brain._scan
        Brain._scan = lambda self, around=None, span=360.0: calls.append(around) or original(self, around, span)
        try:
            run_episode("empty", 0, 900, Noise.perfect(), 3, strategy="lanes")
        finally:
            Brain._scan = original
        self.assertEqual(calls, [])

    def gap_brain(self, bounds=(-40.0, -150.0, 360.0, 150.0)):
        car = SimCar(World(400, 300, BIN_XY), START_XY, START_HEADING, Noise.perfect(), 1)
        return Brain(CarAPI(car), start_est=(40.0, 0.0), strategy="lanes", bounds=bounds, rechecks=0), car

    def test_floor_the_passes_missed_is_visited(self):
        brain, car = self.gap_brain()
        patch = {c for c in brain.map.arena_cells if c[0] >= 10 and c[1] >= 2}
        brain.map.seen = brain.map.arena_cells - patch
        brain.route, brain.route_i, brain.pass_no = [], 0, 1
        for _ in range(15):
            if brain._done:
                break
            brain._lane_step()
        self.assertTrue(brain._done)
        self.assertGreater(len(patch & brain.map.seen), 0.6 * len(patch))

    def test_an_arena_too_small_for_lanes_ends_the_search(self):
        brain, car = self.gap_brain(bounds=(-30.0, -30.0, 30.0, 30.0))
        for _ in range(20):
            if brain._done:
                break
            brain._lane_step()
        self.assertTrue(brain._done)
```

- [ ] **Step 2: Run** `SweepFinishTest`. Expected: FAIL on the pass count and the gap tests.
- [ ] **Step 3: Implement.** `_lane_step` calls `_new_pass` while `pass_no < 1 + rechecks`, afterwards `_gap_step`.
  `rounds_done` counts finished passes.
- [ ] **Step 4: Run** all tests. Expected: PASS.

### Task 5: Make the zigzag the default

**Files:** Modify `sim/gui.py`, `sim/run.py` (argparse default only), `sim/timeline.py` (name, keeping the word
"lawnmower"), `../README.md`. Test `tests/test_sim_gui.py`, `tests/test_sim_brain.py`.

**Interfaces — Produces:** `STRATEGY_LABELS["lanes"] == "Zigzag sweep (lanes)"`; the window starts on `"lanes"` with
its hint; `--strategy` defaults to `"lanes"`. `Brain` and `run_episode` keep their `"map"` function defaults.

- [ ] **Step 1: Change and add tests.** In `test_there_is_a_search_strategy_dropdown_with_both_searches` and
  `test_the_default_search_is_used_when_nothing_is_changed`, expect `"lanes"`. Add:

```python
class CommandLineTest(unittest.TestCase):                      # test_sim_brain.py; from sim.run import main
    def test_the_zigzag_is_what_runs_when_nothing_is_said(self):
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(main(["--max-time", "5", "--perfect"]).strategy, "lanes")
```

- [ ] **Step 2: Run** those tests. Expected: FAIL, `"map"` returned.
- [ ] **Step 3: Implement** the defaults, label, hint ("Sweeps the arena back and forth in lanes 70 cm apart, going
  round obstacles. No spinning to search.") and the README paragraph.
- [ ] **Step 4: Run** all tests. Expected: PASS.

### Task 6: Measure and report

**Files:** a throwaway script in the session scratchpad. No product code.

- [ ] **Step 1:** 200 runs per arena (`empty`, `clutter`), both searches, 900 s: balls delivered, run time, share of
  time turning, full `_scan` calls per run.
- [ ] **Step 2:** Compare with the spec's table (clutter: spin 95% / 650 s / 34%; lanes 82% / 609 s / 29%).
- [ ] **Step 3:** If zigzag delivery in clutter is well below 95%, record for each undelivered ball whether it was ever
  in a camera picture, seen but not picked, or dropped, and report that **before** adding more behaviour.
- [ ] **Step 4:** Open the window, watch one clutter run, and report what it looks like.
