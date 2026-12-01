# Work area and obstacles

Status: approved. Branch: `simulation-and-goal-area`.

Items marked **(my call)** were not discussed. Correct any of them.

## Why

The car will be given an area to work in, and that area may contain obstacles. It must collect the balls without leaving the
area or hitting anything. This is tried in the simulation first and must then work on the real car.

## Goals

- A **work area**, an option, 6 m long and 4 m wide by default, that the car never leaves.
- **Rectangle obstacles** of any size can be added in the simulation. The car detects them with its sensors, marks them with a
  red line, finds a way past and carries on.
- Both work in the simulation and on the real car.

## Not in this work

- Firmware changes.
- Tilted (rotated) rectangles in the simulation **(my call)**.
- Moving obstacles **(my call)**.
- Limits on manual driving: the area and obstacle rules apply to drives the dashboard plans **(my call, as for the goal area)**.

## Approaches considered

| Approach | Trade-off |
|---|---|
| **1. Step aside and try again (chosen, as you described)** | Needs only the front sensor and is easy to follow; paths are not the shortest, and complex layouts may defeat it |
| 2. Build a map of the area and plan the shortest way | Better paths, but one narrow sensor and drifting position make the map unreliable |
| 3. Stop at the first obstacle | Simplest, but one obstacle ends the run (rejected: option B) |

## Work area

```
              4 m
     +--------------------+
     |                    |
     |     o      [###]   |
     |                    |  6 m
     |          o         |
     |  o                 |
     |        [car]       |   car: centred, turning point 30 cm from the near edge,
     +--------------------+        facing along the 6 m
```

- A tick box **Work area**, with **length** (6 m) and **width** (4 m). On in the simulation, off on the real dashboard
  **(my call)**. The start place is 30 cm in from the near edge **(my call: the distance)**.
- The area is fixed when it is switched on or when **Clear path** is pressed: the car's place then is the start. On the real
  car, put the car at that place, facing into the area, first.
- It is drawn on the map as a dashed rectangle.
- No part of the car body leaves it, with a 5 cm safety margin **(my call)**. Planned drives are cut short at the margin.
- Balls judged to be outside it are ignored. The goal area must lie inside it, or Collect refuses.

## Searching the whole area

The camera detects balls to about 1.5 m, so turning on the spot cannot cover the area.

- With no ball in view after a full turn, the car drives to the next **search spot** and turns again.
- Search spots are spread over the area about 1.5 m apart **(my call)**; the nearest unvisited one is next.
- A spot that cannot be reached is skipped.
- Collect ends with "no more balls" when every spot has been visited since the last ball. Then it comes back to the start, if
  that is ticked.
- Without a work area, searching stays as it is now: one full turn.

## Obstacles

### Seeing one
- The front distance sensor reports something nearer than the planned drive needs, and the camera shows **no ball** there:
  it is an obstacle **(my call)**. A ball can be too close for the camera to see, so the car first backs up and looks, as it
  does now; still no ball means obstacle.
- It is marked on the map as a **red line** where the sensor saw it, as path driving does now. The car remembers these lines
  for the run and does not drive through them again. **Clear path** forgets them.
- A **ball** in the way of a drive that is not going to pick it up (carrying, searching, coming back) is gone around the same
  way, without a red line **(my call)**.
- The car stops about 20 cm short, far enough to turn without touching **(my call)**.

### While going to a ball
- It gives up that straight approach and **turns to look for a ball** again, as when searching.
- It does not go for the same ball from the same side. If the ball is seen again with the way still blocked, it is skipped.

### While carrying a ball, going to a search spot, or coming back
1. Turn **parallel** to the obstacle, left or right: the side that leads more toward the target first **(my call)**.
2. Drive a step of 25 cm along it **(my call)**, then turn toward the target and look.
3. Still blocked: turn back and take another step.
4. Clear: take one more step, so the car's side passes the corner, look again, then drive on.
5. After 8 steps **(my call)**, or if that side is blocked too or leaves the work area, try the other side.
6. Neither side works:
   - search spot: skip it;
   - release place: try another side of the goal area;
   - ball still in the jaws and no way at all, or no way back to the start: stop and say so. The ball is not dropped.

## Simulation

- **Add obstacle**: drag on the map to draw a rectangle; right-click it to remove it. A button adds a few at random
  **(my call)**.
- The pretend distance sensors see obstacles, and the pretend camera draws them. A ball behind one is hidden **(my call)**.
- If the pretend car's body touches an obstacle or leaves the area, the run reports it. This is how the behaviour is checked.

## Limits on the real car

- The distance sensor sees a narrow strip ahead at its own height. It can miss low, thin or soft things, and anything beside
  the car. A corner can be clipped.
- It learns only the near face of an obstacle, not its depth.
- The area and the red lines are places worked out from the gyro and wheel encoders. They drift; over a 6 m area the error
  can exceed the 5 cm margin. Nothing on the car sees the area's edge.
- None of this can be shown by the simulation, which has no drift.

## How we will know it works

- Automatic tests for each behaviour.
- Many random layouts without a screen: balls delivered, and **zero** moments with the body outside the area, touching an
  obstacle or inside the goal area. Failures are listed by kind.
- You watch it in the simulation window.

## Left to the builder

- File layout, how obstacles and the area are drawn, where the controls sit in the window.
- Two stages: the work area with area-wide searching first, then obstacles.
