# Zigzag sweep without spinning (simulator)

Status: approved. Branch: `Simulation`.

## Why

The car now has wheel encoders and usually knows where it is, but it still spins on the spot to search and to find the
bin. It should cover the whole area in straight, back-and-forth lanes.

## Goals

- The car sweeps the arena lane by lane and turns mainly at the lane ends.
- No full 360 degree spin in the zigzag search.
- On the way home it faces the bin and looks before doing anything else.
- It finds about as many balls as the current spin search does (95% in the cluttered arena). This is a target, not a
  promise: today's lane search finds 78 to 82%, and why it misses balls is not yet known.

## Not in this change

- No changes to the real car's firmware.
- No detector for the bin's tag on the real car (the simulator assumes one).
- The spin search ("Map-guided scanning") stays selectable and keeps its search behaviour. It does get the bin fix.

## Approaches considered

| Approach | Trade-off |
|---|---|
| 1. Look at the bin first, make today's lane search the default | Small and quick, but misses more balls in clutter |
| 2. **Proper zigzag sweep (chosen)** | Gives the movement asked for; most work; ball count not proven |
| 3. Replace spins in the spin search with short glances | Less change, but the movement stays stop-and-go |

## How it behaves

```
bin ──►──────────────────┐
┌─────────◄──────────────┘
└─────►───┐ box ┌───►────┐
          └─────┘        ▼
```

1. **Lanes.** As today: along the longer side, 70 cm apart, 25 cm from the walls. A second pass runs across.
2. **Driving a lane.** The car follows the lane line, taking a camera picture and a distance reading at each step.
3. **Obstacle on the lane.** It goes around and rejoins the same lane beyond the obstacle. If nothing of the lane is
   left to reach, it moves on to the next lane.
4. **Ball seen.** It leaves the lane, picks the ball up and takes it to the bin.
5. **Coming back.** It returns to the point where it left the lane and carries on in the same direction. Balls it saw
   and remembered are still fetched first.
6. **Going home.** It drives toward the bin, turns to face it and looks. If the tag is not there, it looks one picture
   to each side. A full spin is only the last resort.
7. **Gaps.** After the passes, floor that was never looked at is visited by driving to it and facing it, without
   spinning. The search ends when the floor is covered or the time is up.

## Choices made for you (correct any of these)

- The new sweep **replaces** today's lane search, so there is one zigzag and not two.
- The zigzag becomes the **default** in the window and on the command line.
- Returning to the leave point (item 5) so that no floor is skipped.
- Full spin kept only as the last resort, so a lost car cannot get stuck.

## Constraints

- The car's decision code may use only what the real car has: gyro, encoders, ultrasonic, camera, gripper sensor.
- Drives are at 100% or 50% power only.
- Tests are written first, and the existing tests keep passing. Tests that describe the old lane behaviour may be
  changed, and each such change is reported.

## How we will check it

200 runs per arena, compared with the numbers before this change:

| Cluttered arena | Balls delivered | Run time | Time turning |
|---|---|---|---|
| Spin search | 95% | 650 s | 34% |
| Lane search | 82% | 609 s | 29% |

- Count of full spins per run (expected: close to zero in the zigzag).
- If the ball count stays well below the spin search, find out where the missed balls were and report it before
  adding more behaviour.

## Left to the builder

- How the rejoin point beyond an obstacle is chosen.
- Step length along a lane, tuned by measurement.
- The order in which leftover gaps are visited.
