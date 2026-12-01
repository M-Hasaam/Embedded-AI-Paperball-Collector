# Camera distance calibration by the car driving back

## Intent

Calibrating the camera's distances (how far a ball is, from where its box ends in the picture) means a tape measure, many careful
placements and typing numbers. Make it one press: the car measures the distances itself with its wheel encoders.

Success: with one ball put 20 cm from the camera lens and one press, a minute later the dashboard has a saved calibration with
every point's error shown, and the distance lines drawn on the picture to check it. Collect then uses real distances for far balls
(it says "assumed" in its log today) and drives longer at 100%.

## Approaches

| | What | Trade-off |
|---|---|---|
| A. Guided wizard, tape measure | Tells the distance to put the ball at each time, records when steady | Easy, still many tape measurements |
| **B. The car does it (picked)** | One ruler measurement, then the car reverses in steps and records at each stop | About 1.7 m of clear floor behind the car |
| C. Both | B by default, A when there is no room | More work |

## How it works

In the Collect window, step 1 (Camera distances) gets, above the manual rows, a box **Ball is this far from the lens: 20 cm** and
a button **Calibrate by driving back**. The manual way stays below it, as it is.

1. It asks "The car will drive backwards up to 150 cm. Is the floor behind it clear?" (like Collect's question). It ticks
   **Detect paper balls** if it was not.
2. With the car still, it records the ball's place in the picture (the bottom edge of its box, the median of five pictures taken
   after the car has stood still for half a second) together with how far the ball is: the box's number first, then that plus how
   far the car has really gone, from the wheel encoders (not the distance asked).
3. It reverses the next step with the car's own drive (50%, gyro straight), waits until it has stopped, and records again. The steps
   are 10 cm up to 60 cm from the start, then 20 cm, up to 150 cm in all.
4. It ends when the ball is lost for 3 s (too far to be seen), at 150 cm, or on STOP, and needs at least 3 points. The car is
   stopped, not driven back.
5. It fits the curve (the existing `DistanceModel.fit`), saves it as `ball_calibration.json`, shows every point with how far off the
   model is, turns **Distance lines** on, and says in the status how far off the worst point is (over 5 cm: it says to try again).

A progress line says "Point 4 of 9: ball at 50 cm". Anything unexpected (the car refusing a drive, no camera pictures for 10 s,
the car disconnecting) stops it with the reason and keeps nothing.

## Goals and limits

- Distances come from the wheels, which are accurate to a few cm at 50%; the ruler measurement is only the first point.
- There is no sensor behind the car: the person answers that the floor is clear, and the drive is limited to 150 cm.
- The ball must stay on the camera's centre line; the car drives straight back, so it does.
- Non-goals: finding the ball, driving forward, the grab spot (step 2), changing how Collect uses the model.

## Built as

`helpers/camera_calibration.py`: a state machine like `Approach`, with no screen or Bluetooth code, driven by a world (the steady
ball, the time of the newest picture) and a car (`start_drive`, `position`, `motion_active`, `motion_ok`, `stop`). The Collect window
runs it from its tick and shows its progress. Tests: with stand-ins for every case above, and whole in the simulation, whose camera
has an exact formula: the fitted distances come out within 0.5 cm from 20 to 140 cm (the pretend camera sees a ball up to 150 cm).

## Left to the builder

Wording of the messages, the layout of the new row, and how the points are listed.
