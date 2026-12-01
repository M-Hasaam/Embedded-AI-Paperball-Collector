# Collect brings the ball back and releases it

Status: approved. Option 1 (straight line back), finishing in the starting direction.

## Why

After picking a ball, the car should take it back to where Collect was started and put it down there.

## Behaviour

1. Press Collect: the car's place and heading are noted.
2. Approach and pick as before. The gripper sensor confirms the pick.
3. Drive straight back to that place, then turn to the starting heading.
4. Play the `release` move.

An obstacle that stops the car within 30 cm of the start counts as arrived: the car turns to the starting heading and
releases. (Seen on the car: 2.8 cm from the start, something 18 cm ahead, limit 20 cm: nothing was released.)

- A checkbox in the Collect window, "Bring the ball back to the start and release it", is ticked by default. Unticked,
  Collect stops after the pick.
- Nothing is released if the pick fails, the way back is blocked or aborted, or the gripper reads empty on arrival. With
  no gripper reading at all, the ball is released.
- STOP, the arrow keys, closing the window and clearing the path map stop it.
- The window opens with `pick` and `release` chosen; both can be changed.
- With the box ticked, Collect does not start unless a valid release move is chosen.

## Approaches considered

| Approach | Trade-off |
|---|---|
| **1. Straight line back (chosen)** | Shortest, straight; stops if something is in the way |
| 2. Retrace the route | Follows driven floor, but repeats every turn and back-up |

## Limits

The place comes from the gyro and wheel encoders, so the car misses the exact spot by an amount not yet measured.

## How

`Dashboard/helpers/ball_delivery.py` holds the decisions (return, check, release) without any screen code, like
`ball_approach.py`. The return uses the existing path runner, with its obstacle stop. The Collect window runs the
delivery after a successful approach.
