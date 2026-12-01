# Faster driving in Collect: long drives at 100%, slow near things

## Intent

Collect should reach the ball, and then the goal area, in a few long drives instead of many short ones with a stop after
each. Asked for: "a long 100% drive when the distance sensor is not detecting any object, and slow down when it is in the red
range".

Success: a ball about 1 m away is reached in two or three drives (today seven or more), the car does not push or run past the
ball, and nothing about goal areas, work areas and obstacles gets weaker.

## Why it is slow today

From `ball_approach.py` and the real car's logs:

- A forward hop is at most 25 cm, 15 cm once the sensor reads under 60 cm, and near the ball covers 70% of what is left.
  The middle hop in the logs is 10 cm.
- Each step costs about 2 to 3 s, much of it standing still.
- A drive to a place goes at 50% the whole way as soon as the sensor sees something within reach.

## Approaches

| | What | Trade-off |
|---|---|---|
| **A. Long drives (picked)** | Stop and look as now, but drive much further each time, watching the sensor while driving | No firmware change |
| B. Never stop | Steer and watch while driving | Fastest; needs new firmware, and camera and Bluetooth delays risk overshooting |
| C. Shorter pauses only | Same hops | Safest, small gain |

## The speed rule

The red range is the dashboard's: under 20 cm. The ball is picked at about 14 to 19 cm, inside it.

| What the sensor says | How the car drives |
|---|---|
| nothing, or something farther than about 30 cm | 100% |
| about 30 cm or less | 50% |

**Braking starts at about 30 cm, not at 20** (chosen; 40 was proposed). A stop sent over Bluetooth lets a car at 100% roll on
10 to 15 cm, and drives at 100% have ended a middle 6 cm (up to 11 cm) past what was asked. So from 30 cm the car comes to
rest about 15 to 20 cm from what it saw, and in a bad case closer than the pick range, from where it backs up once. Braking
only on entering the red range would run into the ball. Path driving brakes at 38 cm today. The figure is kept in one place,
to be raised if the real car comes too close.

## Driving to the ball

- **Far:** one drive at 100%, ending about 30 cm short of the ball. Its length comes from the sensor, else from the camera
  estimate, else from how small the ball looks (the ball is at least that far). One drive is at most 100 cm, so the car aims
  again on the way.
- **Watching:** during a drive at 100%, a fresh sensor reading of about 30 cm or less stops the car; it looks again and goes
  on slowly.
- **Near:** one drive at 50% straight to the pick distance (no longer 70% of the way), then a small correction only if the
  reading is outside the pick range.
- **Pauses:** the wait after each move is shortened, while still judging only by a picture and a reading taken with the car
  standing still.

## Driving to the goal area, the start and search spots

- 100% until about 20 cm before the place (as now), or until the sensor reads about 30 cm or less, whichever comes first;
  the rest at 50%. Something far ahead no longer makes the whole drive slow.
- At the goal area the separate stop 15 cm before the release place goes away when the car is already lined up.

## Unchanged

- Where the car stops for an obstacle, going round it, red lines, the goal area and work area limits. A drive at 100% near
  such a limit is given 11 cm to run past instead of 1.5.
- Search turns, the pick and release moves and their pauses.
- Which ball is chosen: staying with one ball among several is already in the code.
- Run path, Return, hand driving, the car's firmware.
- Speeds are only 50% and 100%, where the wheel encoders are accurate.

## Limits

- The camera distances on the real car are not calibrated. Until they are, a far ball is reached in shorter fast drives,
  because only its size in the picture says how far it is.
- The distances (30 cm, 100 cm) are first values. The simulation can check the logic but not how far the real car rolls, so
  they need a trial on the real car.

## Left to the builder

The exact shortened pauses, and how the lined-up arrival at the goal is decided.

## Slowing without stopping (added and approved 2026-12-02)

Asked for: instead of stopping when changing from fast to slow, reduce the speed and keep going.

- The firmware takes a new forward drive while one is running by only changing its power (`motors()` restarts nothing when the
  direction is the same), so no flashing is needed. Speeds stay 100% and 50%.
- Just before a fast drive ends, or when the sensor reads the braking distance, the dashboard sends what is left as a 50% drive.
  If that message is late, the fast drive ends by itself: the worst case is the stop of before.
- To the ball the slow part goes to the pick distance, and is corrected once when the sensor then sees the ball nearer.
- Collect's travel does the same toward its point, never farther than the room before an obstacle.
- Stops that remain: turns, one at the ball before picking, a fast drive that was cut at its longest (to aim again), too little
  room left for a slow drive, an obstacle, and something that is not the ball.

Approaches: this one (dashboard only); a new firmware command that slows by itself (more exact timing, needs flashing). The
first was picked.

## Slowed where the ball is 30 cm away (changed 2026-12-02, after the first simulated runs)

The slow-down began at 40 to 60 cm: the slow drive is sent 10 cm before the fast one would end, and the ball's distance beyond the
sensor was only the least its size allows (a ball 100 cm away looked 70 cm away).

- The fast drive toward a ball is planned 10 cm longer, so that the slow drive is sent where the ball is 30 cm away.
- At that place the car looks at the newest picture taken during the drive. If the ball still looks farther than 30 cm it goes on
  at 100% with another drive planned the same way, and so on, instead of slowing down to a ball that is not there yet.
- Cost: should the message be lost, the fast drive ends 20 cm from the ball (was 30) and rolls on from there.
- Collect's travel to a place is unchanged: it slows 30 cm before the place (the 20 cm of the setting and 10 for the message).

## One stop, at the pick distance (changed 2026-12-02, after the logs of a simulated run)

The log showed a stop at a reading of 30 cm and another at 16: the slow part sent from the camera's estimate was too short, and the
drive cut at its longest ended in a stop too.

- A reading of the sensor between 30 and 60 cm that fits the camera's picture is taken as the ball's distance, at the place where
  the next drive is sent. Farther than 30 cm, the car goes on at 100%.
- The slow part is changed by the sensor in either direction, up to twice, when it reads the ball more than 3 cm from where the
  slow part was planned to end.
- A drive at its longest (100 cm) goes on with another at 100%, instead of ending by itself.
- A reading much nearer than the camera says still stops the car, but only from 30 cm.
- The last point of Collect's travel is reached to within 1 cm (the goal area leaves 2 cm to spare), also when the car stands
  1 to 3 cm from it.
- The pretend car gets a drive command 0.1 s late, as over Bluetooth, so that the 3 cm allowed for that delay is tested.
