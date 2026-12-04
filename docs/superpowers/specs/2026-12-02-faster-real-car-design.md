# Faster decisions and turns on the real car

## Intent
The real car should stand still for less time at each node and turn 45, 90 and 180 degrees faster.

## Goals and limits
- Goal: shorter pauses and quicker turns, with turns still landing as accurately as now.
- Not changing: the simulation, drive speed (stays at 100%, where the encoders read accurately), turning while driving.
- Failure: extra correction turns, overshoot, or missed balls that cost more time than was saved.

## Approaches
- A. Shorter dashboard waits only: low risk, about 0.45 s saved per turn.
- **B. A plus faster turning (chosen):** more gain, some overshoot risk, later needs a reflash.
- C. B plus turning while driving: fastest, but a large rewrite that could clip arena obstacles.

## Step 1: dashboard only
| Wait | Now | New |
|---|---|---|
| Car counts as stopped after being quiet (`TURN_QUIET_S`) | 0.35 s | 0.15 s |
| Settle before checking the angle (`SETTLE_S`) | 0.45 s | 0.20 s |
| Settle after a drive (`DRIVE_SETTLE_S`) | 0.45 s | 0.25 s |
| Stand still before deciding from the camera (`Approach.SETTLE_S`) | 0.40 s | 0.25 s |

- Default turn power (`CAR_TURN_SPEED_DEFAULT`): 70% to 90%. The slider still overrides it.
- The braking wait for obstacles (`BRAKE_SETTLE_S`) stays as it is.
- The simulation uses the same values as the real car, so that its results carry over.

## Floor check
Run 45, 90 and 180 degree turns, left and right, and one arena run. Read the log's `TURN done: error` and
`TURN check: ... correction` lines. If corrections become common, lower the turn power first, then raise the settle time.

## Step 2: firmware, only if turns still feel slow and land accurately
`TURN_RAMP_DEG` in `AI_Car.ino`: 40 to 25 degrees. Needs a reflash.
