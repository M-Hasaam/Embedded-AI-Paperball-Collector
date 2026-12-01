# Faster Driving in Collect Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Collect reaches the ball and the goal area in a few long drives: 100% while the sensor reads more than 30 cm, 50% below.

**Architecture:** One constant, `BRAKE_CM`, in `helpers/path_settings.py`. `Approach` plans long drives and stops a fast one
when the reading falls to it. `PathRunner` applies the same rule to Collect's own travel ("Bring back"). The fence leaves a
fast drive more room to run past.

**Tech Stack:** Python 3.12, Tkinter, unittest (`py -3.12 -m unittest discover -s Dashboard/tests -p <file>`).

**Spec:** docs/superpowers/specs/2026-12-01-fast-driving-design.md

## Global Constraints

- Speeds are only 50 and 100 (%).
- `BRAKE_CM = 30.0`; one drive toward a ball is at most `FAST_MAX_CM = 100.0`; a fast part is at least 10 cm.
- No firmware change; pick and release moves, Run path, Return and hand driving unchanged.
- CRLF line endings. Nothing is committed unless the user asks.

## Review Focus

- A fast drive next to the goal area or the work area edge must not run over it (drives at 100% ran up to 11 cm past).
- A fast drive stopped by the sensor must be judged only after the car has stopped rolling.
- A reading taken before the drive began must not brake it.
- Something that is not the ball turning up during a fast drive must still end as "something is closer than the ball".
- A drive to a place with a way round the goal area must keep its staging stop.

---

### Task 1: Long drives toward the ball

**Files:** `Dashboard/helpers/path_settings.py`, `Dashboard/helpers/ball_approach.py`, `Dashboard/tests/test_ball_approach.py`

**Produces:** `path_settings.BRAKE_CM`; `Approach.FAST_MAX_CM = 100.0`, `MIN_FAST_CM = 10.0`.

- [ ] Tests: sensor reading 59 gives (29.0, 100); 45 gives (15.0, 100); 39 gives (23.0, 50) (straight to the pick distance 16);
  camera 90 with no reading gives (55.0, 100); camera 200 gives (100.0, 100); camera 30 gives (9.0, 50); a 35 px box with no
  reading gives (55.7, 100); 100 px gives (14.0, 50). Update the old hop expectations. Run, see them fail.
- [ ] `_decide`: ball distance is the sensor's up to `FAR_CM` (60), else the camera's, else at least `SIZE_CM_PX / width`.
  Fast part = distance - `BRAKE_CM` (less `CAMERA_MARGIN_CM` for the camera), driven at 100 when at least `MIN_FAST_CM` and the
  sensor reads nothing or more than `BRAKE_CM`; else one drive at 50 to the pick distance. Remove `NEAR_HOP_MAX_CM`,
  `APPROACH_FRACTION`, `CREEP_CM`. Run, pass.

### Task 2: Watching a fast drive, shorter pauses

**Files:** same two.

**Produces:** `Approach.BRAKE_ROLL_S = 0.6`, `SETTLE_S = 0.4`, `READING_AFTER_S = 0.35`.

- [ ] Tests: during a drive at 100 a newer reading of 30 stops the car and logs "brake"; a reading of 31, none, or one from
  before the drive does not; a drive at 50 is not stopped; after braking nothing is decided before 1.0 s have passed.
- [ ] In `tick`, state "moving": brake on such a reading, then decide with `_ready_since = now + BRAKE_ROLL_S`. Run, pass.

### Task 3: Room for a fast drive to run past

**Files:** `Dashboard/helpers/goal_guard.py`, `Dashboard/tests/test_goal_release.py`

**Produces:** `goal_guard.OVERSHOOT_FAST_CM = 11.0`.

- [ ] Tests: 61 cm of room, 90 asked at 100 gives (50.0, 100); with under 10 cm left after the fast margin the drive is made at
  50 with the slow margin; a drive at 50 is as before.
- [ ] Implement in `GoalGuardCar.start_drive`. Run, pass.

### Task 4: Collect's travel

**Files:** `Dashboard/dashboard.py` (`PathRunner._next_drive`, the braking in `tick`, `Dashboard.return_to`),
`Dashboard/tests/test_path_drive.py`, `Dashboard/tests/test_goal_release.py`

- [ ] Tests, label "Bring back": nothing ahead, point 80 cm: (60, 100), (20, 50). Obstacle 65 cm ahead (stop 20), point 80:
  first drive (35, 100), the car ends 18 to 22 cm before it. Reading 29 during a fast drive brakes it; reading 35 does not.
  Label "Run path" unchanged. `return_to` lined up within 5 degrees of the wanted heading, nothing to go round: one goto;
  otherwise the staging point stays.
- [ ] Implement. Run, pass.

### Task 5: Whole runs

- [ ] Run `test_sim_end_to_end`, `test_sim_obstacle_runs`, `test_sim_speed`, `test_collect_window`, `test_sim_dashboard`,
  `test_fence`, `test_sidestep`, `test_ball_delivery`.
- [ ] Measure in the simulation, old code against new: drives and seconds to reach a ball about 1 m away.

### Task 6: Slowing without stopping

**Files:** `helpers/path_settings.py`, `helpers/ball_approach.py`, `dashboard.py` (`PathRunner`), their tests.

**Produces:** `ROLL_AHEAD_CM = 10.0` (send the slow drive this far before the fast one ends, or half of a short one),
`ROLL_LAG_CM = 3.0` (the car goes this much farther before the message reaches it), `ROLL_MIN_CM = 8.0` (less than this left: stop).

- [ ] Approach tests: rolls on at the planned end; at a braking reading; not before; stops for something much nearer than the
  ball, or with too little left; a capped drive ends by itself; the slow part is corrected once. Fail, implement, pass.
- [ ] PathRunner tests ("Bring back"): the same at the planned end and at a reading under 30; stops when too near; Run path as
  before. Fail, implement, pass.
- [ ] Run the files of Task 5 and compare in the simulation.
