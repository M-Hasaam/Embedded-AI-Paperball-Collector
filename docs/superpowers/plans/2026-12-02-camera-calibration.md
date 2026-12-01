# Camera Calibration by Driving Back Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** One press calibrates the camera's distances: the car reverses in steps and records the ball's picture row at each stop.

**Architecture:** `helpers/camera_calibration.py` holds a state machine (`Calibration`) with no screen or Bluetooth code, like
`Approach`. `CollectWindow` starts it from a new row in step 1, ticks it, shows its progress and keeps the result.

**Tech Stack:** Python 3.12, Tkinter, unittest.

**Spec:** docs/superpowers/specs/2026-12-02-camera-calibration-design.md

## Global Constraints

- Steps back: 10 cm up to 60 cm from the start, then 20 cm, then 10 cm: the car goes 150 cm at most; 50% speed, gyro straight.
- A point is the median row of 5 pictures taken after the car stood still 0.6 s; its distance is the box's number plus how far the
  car really went (`car.position()`).
- At least 3 points; the existing `DistanceModel.fit` and `save_model`; a worst point over 5 cm says to try again.
- CRLF line endings. Nothing is committed unless the user asks.

## Review Focus

- The car must never drive on after STOP, a failed drive, a lost connection or the end.
- A ball that is not seen at the start must not drive the car at all.
- A picture from before the car stood still must not count as a point.
- A second press while it runs, or while Collect runs, must not start another.
- A bad distance in the box must be refused with a message.

---

### Task 1: The state machine

**Files:** Create `Dashboard/helpers/camera_calibration.py`, `Dashboard/tests/test_camera_calibration.py`

**Produces:** `Calibration(world, car, first_cm, save=None)` with `start(now) -> bool`, `tick(now)`, `abort(reason)`, and the
attributes `active`, `ok`, `status`, `log`, `samples` ([(distance cm, row)]), `model`, `worst_cm`.

- [ ] Tests with stand-ins: the first point is recorded with the box's distance; each next drive is -10, -10 ... as above; distances
  add what the car really went; pictures before the car stood still do not count; ends when the ball is lost, with the points so
  far; fewer than 3 points ends with a message; the end fits and saves; STOP, a refused or failed drive, a disconnect and no pictures
  end it with the car stopped; nothing starts without a ball.
- [ ] Implement.

### Task 2: In the Collect window

**Files:** `Dashboard/dashboard.py` (`CollectWindow`), `Dashboard/tests/test_camera_calibration.py`

- [ ] Tests: `calibrate_by_driving(ball_cm, path=...)` refuses a bad number, a disconnected car, a run in progress; it ticks with the
  window; at its end the app has the model, the samples are listed, **Distance lines** is on and the status says how far off the
  worst point is; STOP ends it; Collect is refused meanwhile. Whole in the simulation: the fitted distances match the camera's
  exact formula from 20 to 150 cm.
- [ ] Implement the row (box, button, confirmation question) and the wiring.

### Task 3: Checks

- [ ] Run `test_camera_calibration`, `test_collect_window`, `test_sim_dashboard`, `test_sim_speed`, `test_ball_approach`.
