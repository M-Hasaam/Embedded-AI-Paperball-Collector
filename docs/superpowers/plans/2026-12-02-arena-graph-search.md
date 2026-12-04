# Arena graph search: implementation plan

> **For agentic workers:** executed inline (superpowers:executing-plans), test first, one commit per task.

**Goal:** search a measured arena along a coarse graph and deliver each ball to the goal and back with A*, in the simulation.

**Spec:** `docs/superpowers/specs/2026-12-02-arena-graph-search-design.md` (approved). Added on approval: the goal box with
ArUco markers is drawn in the simulation (IDs 10-13, 8 cm marker on a 9.6 cm cube, 10 facing the car's start). Reading the
markers to correct the position is a later stage.

## Global constraints

- Python 3.12, tkinter, OpenCV, numpy; no new packages; no firmware change.
- No screen or Bluetooth code in `helpers/arena_map.py` and `helpers/arena_route.py`.
- Open floor mode and its tests keep working unchanged.
- Held-Karp only for 15 points or fewer.

## Tasks

### 1. `helpers/arena_map.py`
- `load(path) -> ArenaMap(width, length, nodes[(x, y)], turns[bool], edges{(a, b): cm}, obstacles, spacing, outside)`;
  `ValueError` with a plain message for a wrong format.
- `coarse(arena, spacing) -> ArenaMap` for 20/30/40: every n-th column and row; joined only where every small edge exists.
- Tests: `tests/test_arena_map.py` on a small made-up graph and on `tests/arena/arena-graph.json` (the supplied file):
  30 cm gives columns 15..165 step 30 and rows 15..285 step 30.

### 2. `helpers/arena_route.py`
- `astar(graph, start, goal_nodes, heading=None, banned_nodes=(), banned_edges=()) -> Route(nodes, cost, legs)`; changes line
  only at turn nodes; reversing costs extra.
- `order(graph, start, points, method) -> (points in visiting order, total cm)` with methods `mst`, `nearest`, `2opt`, `exact`.
- Tests: the turning rule, forward preferred, no way gives None, each method on a hand-checked case, `exact` refuses 16.

### 3. The goal box in the simulation
- `SimWorld.marker_box` (x, y, heading, side, marker size): four faces, an obstacle for the car and the sensor.
- `sim_camera`: each face seen from the front is the marker warped into the picture; OpenCV reads its ID from the picture.
- Test: from each side the detector finds the right ID.

### 4. The arena on the map
- Mode "Arena" (default) / "Open floor"; Load arena (picture, JSON; copied to `data/arena/`); Set start; Set goal; spacing
  and method choices with each method's length; picture, graphs and route drawn; obstacles and goal box put on the
  pretend floor; the work area is the picture plus `outside`.
- Tests: `tests/test_arena_dashboard.py`.

### 5. Collect follows the graph
- Search points in the chosen order; turn right round on turn nodes, look ahead elsewhere; pick with the current approach;
  deliver and come back by A*; strike out an edge the sensor stops on.
- Whole-run tests in the simulation: balls delivered, no obstacle touched, margin not left, goal not entered.

### 6. Check and record
- Full suite; the dashboard README says how to use it.

## Review focus

- A start or goal clicked where no node can serve it: refused with the reason.
- A ball next to an obstacle that the car cannot reach: left and marked, the run goes on.
- Mode switched or arena reloaded while Collect runs: refused.
- A JSON that does not match the picture's shape: refused.
- No arena loaded yet: Arena mode says so and Collect does not start.
