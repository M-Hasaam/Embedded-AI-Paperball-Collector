# Calibration Folder Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Every calibration is a JSON file in the tracked `Dashboard/calibration/`.

**Architecture:** `helpers/paths.py` gets `calibration_file(name)` (written files: the folder, or `data/sim/` in the simulation) and
`constants_file(name)` (read-only files: always the folder). `helpers/calibration.py` loads the new files with defaults.

**Spec:** docs/superpowers/specs/2026-12-02-calibration-folder-design.md

## Global Constraints

- Defaults equal today's values: no behaviour change without a file saying otherwise.
- Tests never write into `Dashboard/calibration/` (check `git status` after a run).
- CRLF line endings. Nothing is committed unless the user asks.

### Task 1: The folder and the four moved files

**Files:** `helpers/paths.py`, `helpers/ball_distance.py`, `helpers/grab_spot.py`, `helpers/car_dims.py`, `dashboard.py`,
`tests/sim_support.py`, tests

- [ ] Tests: the paths in a real and a simulated run; a missing file gives the default.
- [ ] Move `ball_calibration.json`, `grab_spot.json`, `floor_level.json`, `path_settings.json` from `data/` (a copy kept outside the
  project), write `car_dims.json` with today's values; point the code at the folder; `sim_support` patches `calibration_file`.

### Task 2: The speed, the rails and the approach numbers

**Files:** `helpers/calibration.py`, `helpers/ball_approach.py`, `helpers/ball_distance.py`, `dashboard.py`, tests

- [ ] Tests: each loader gives its default for a missing, unreadable or odd file and the value of a good one; the Test drive and the
  speed box save the speed and a new start loads it; `Approach` takes its three numbers from the file.
- [ ] Implement, add the three JSON files with today's values.

### Task 3: README and checks

- [ ] `Dashboard/calibration/README.md`; the `paths.py` docstring and the main README name the new folder.
- [ ] Run every test file; `git status` shows no stray change in `Dashboard/calibration/`.
