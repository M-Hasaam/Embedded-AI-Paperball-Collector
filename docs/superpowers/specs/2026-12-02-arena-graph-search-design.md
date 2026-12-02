# Arena graph search: design

## Intent

The project's last step: collect paper balls in a real, measured arena. The arena comes as a top-view picture and a graph
(`arena-graph/2` JSON, made by the arena tool). Collecting has two parts: **searching** for balls along a coarse graph, and
**delivering** each ball to the goal and coming back along the fine graph with A*. It is tested in the simulation first, then on
the real car, and then the project ends.

## Goals

- Load an arena (picture + JSON) and draw exactly that floor and graph on the path map. This is the default way of working.
- Place the car's start (a click, and a drag for the way it faces) and the goal (a click). Both are saved with the arena.
- Search on a 30 cm graph (20 or 40 selectable), cut from the loaded 10 cm graph.
- Choose how the search points are ordered: MST, Nearest next, Nearest next then 2-opt, Best possible (Held-Karp).
- Go to the goal and back on the 10 cm graph with A*.
- Run all of it in the simulation, with the arena's obstacles standing on the pretend floor.

## Not goals

- Building the arena or the graph from photos inside the dashboard (the arena tool does that).
- New ball detection, pick-up or release behaviour.
- Mapping obstacles that are not in the JSON. The distance sensor still stops the car in front of anything unexpected.
- Anti-goal: the car leaving the arena margin, driving into a listed obstacle or the goal area, to save time.

## What the file gives

- Coordinates in cm: x right from the near left corner, y away from the camera. The picture covers exactly `area` (here
  180 x 300 cm), with y = 0 at its bottom edge.
- `nodes` (`x`, `y`, `turn`), `edges` (`a`, `b`, cm), `obstacles` (convex polygons), `settings` (`spacing`, car size, `spare`,
  `directions`, `outside`).
- A route may change line only at a node with `turn` true; elsewhere it carries straight on or reverses.
- It has no start place and no goal: those come from the clicks.

## Approaches

| | How | For | Against |
|---|---|---|---|
| **A (chosen)** | The graph decides where to go; the current Collect does the ball work | Reuses the tested pick, release, memory and map | `dashboard.py` gets a second way of deciding where to go |
| B | A separate arena mode with its own control loop | Clean, cannot disturb the current search | Repeats pick, release, stop and error handling; much to retest |
| C | Planner only: draw routes and drive them as a path | Quickest | Collects no balls |

The owner chose A.

## Parts

### 1. Arena file (`helpers/arena_map.py`)
Reads and checks the JSON, holds the picture, and cuts the coarse graph. For 20, 30 and 40 cm it keeps every 2nd, 3rd or 4th
grid column and row, counted from the first. Two kept neighbours are joined only if every small edge between them exists (also
diagonally). A node keeps its `turn` value. Only the part connected to the start node is searched; the map says how many
points were left out.

### 2. Placing it on the map
- "Arena" is the default map mode; "Open floor" (the current free search and work area) stays as the second choice.
- **Load arena** asks for the picture and then the JSON. They are copied to `data/arena/` and loaded again at the next start.
- **Set start**: click, drag toward the way the car faces (snapped to 45 degrees), and the place snaps to a `turn` node.
  **Set goal**: click. A goal whose keep-out leaves no node to release from is refused, with the reason.
- The map's own frame stays as it is (start at 0,0, facing +y). The arena, its picture, graph, obstacles and goal are turned
  and moved into that frame.
- The car's body may stick out of the picture by `outside`; its middle stays within the picture.

### 3. Route planning (`helpers/arena_route.py`, no screen or Bluetooth code)
- **A*** over (node, line the car is on). It carries on or reverses anywhere and changes line only at a `turn` node. The cost is
  distance, plus a turning cost per change of line, plus a surcharge for reversing, so it drives forward when it can.
- Nodes and edges inside the goal area's keep-out are left out.
- **Order of the search points**, with distances taken from A* path lengths on the coarse graph:
  - *MST*: a spanning tree over those distances, walked depth-first from the start, skipping points already visited.
  - *Nearest next*: always the closest unvisited point.
  - *Nearest next, then 2-opt*: that order, improved by reversing stretches while it gets shorter.
  - *Best possible (Held-Karp)*: exact. Offered only for 15 points or fewer; greyed out otherwise with "too many points".
- The panel shows each method's total length, so they can be compared.
- "Always the nearest next point" and "Nearest next" in the request are taken to be one method.

### 4. Collect following the graph
1. Drive from point to point of the ordered route.
2. At a search point: on a `turn` node turn right round and look (the current look); on others look ahead only.
3. A ball seen near: leave the graph and use the current approach and pick.
4. A ball seen far off: remember it. It is collected when the route reaches the search point nearest to it.
5. With a ball: drive back to the nearest 10 cm node reachable in a straight line, A* to a release node by the goal, release
   with the current release move.
6. A* back to the search point it was heading for, and go on.
7. The run ends when every search point has had its look (or the asked number of balls is delivered). With "Come back to the
   start" ticked it returns by A*.

Balls the camera judges to be outside the arena are ignored. An edge where the distance sensor stops the car for something
that is no ball is struck out for the rest of the run, and the route is planned again.

### 5. Drawing
The picture under everything; the 10 cm graph faint; the search graph on top, with the order numbered or drawn as a line; the
current A* path highlighted; searched floor, remembered balls and the car as now.

### 6. Simulation
The arena's obstacles stand on the pretend floor as polygons, seen by the camera and the distance sensor. Balls are placed by
clicking or "random balls" (inside the arena, clear of obstacles).

## Constraints

- Python 3.12, tkinter, OpenCV and numpy, as the dashboard already uses; no new packages.
- No firmware change. If driving backwards along an edge needs more than the car's existing drive command, that is to be said
  before it is done.
- `Forget search`, STOP, the error log and the manual controls behave as now.

## How it is checked

- Unit tests: reading the file, cutting 20/30/40 cm, A* with the turning rule, each ordering method, the frame transform.
- Simulation runs with the supplied 180 x 300 arena: every ball reachable is delivered; no obstacle touched, the arena margin
  not left, the goal area not entered.
- The existing tests keep passing in "Open floor" mode.

## Known limits

- A ball closer to an obstacle than the car can reach is left, and marked as now.
- The sensor sees only straight ahead; the real car's position drifts, and there is no correction from the arena picture.
  Drift is the biggest risk for the real-car test.

## Left to the builder

Module and function names, cost weights, colours, and the layout of the new controls.
