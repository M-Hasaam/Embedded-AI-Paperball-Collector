# Run simulation: search, collect, and release into a goal area

Status: approved. Branch: `map-balls-and-goal-area`.

Items marked **(my call)** were not discussed. Correct any of them.

## Why

The car is not available. The balls, a circular goal area and the new behaviour have to be tried on screen, in the
dashboard, and should then carry over to the real car.

## Goals

- A **Run simulation** button in the dashboard opens the path map with the car drawn to scale, claw included.
- The simulated car **finds balls with a pretend camera** that has a limited viewing angle, turning to search.
- Balls are shown on the path map.
- Collect can release at the **start** (as now) or in a **circular goal area**.
- For the goal area the car **stops outside the circle** and releases over it. **No part of the car body ever enters
  the circle**; only the claw reaches over it.
- The simulation runs the dashboard's real Collect, path-driving and move-playing code.

## Not in this work

- Firmware changes.
- Obstacles, walls or an arena boundary in the simulation **(my call)**.
- Running the camera model on rendered pictures: the pretend camera reports ball boxes directly **(my call)**.

## Approaches considered

| Approach | Trade-off |
|---|---|
| **1. Pretend sensors, real dashboard code (chosen)** | What works here should largely carry over; most wiring |
| 2. Separate demo logic | Quicker, proves little about the car |
| 3. Reuse the `Simulation` branch | A different program from the dashboard |

## What you see

```
 [dashboard]  ... [Path map] [Run simulation]

 +- Simulation: path map ---------------------------+
 |        o            . - - .                      |    o  ball on the floor
 |                   /    *    \     goal area      |    *  ball released in the area
 |      o           |     ^     |                   |    +  where the camera thinks a ball is
 |           \  /    \    |    /                    |    \/ camera view, 55 degrees
 |            \/       ' -|- '                      |
 |           [car] ----- claw                       |
 |  [Add ball] [Place goal area] radius [20] cm     |
 |  [5 random balls] [Clear]   [Collect] [STOP]     |
 +--------------------------------------------------+
```

## How it behaves

### The simulation window
- **Run simulation** starts a second dashboard in simulation mode, as its own program **(my call)**. It never opens
  Bluetooth or the camera's network connection, and keeps its files in `Dashboard/data/sim/`, so it cannot move the real
  car or overwrite its settings.
- Click the map to add balls; click again on a ball to remove it. A button scatters five at random.
- "Place goal area", then click the map. Its radius is a number, 10 cm by default.

- A **Speed** choice, 1x (default), 2x, 4x or 8x, runs the simulation's time faster. It takes the same small time steps at
  every speed, so a run goes the same way, only sooner.

- A narrow column at the right shows the live readings: distance, gripper, gyro heading and wheel encoders.

### The simulated car
It receives the same text commands the real car receives and reports distance, gyro, encoder and gripper readings in the
same form. It has the real car's imperfections at modest size: turns stop about 1 degree short, drives are a few percent
off, the camera sometimes misses a ball **(my call: the sizes; a "perfect" tick box removes them)**.

- **Pretend camera:** sees balls within its 55 degree view and about 150 cm **(my call: the range)**, with their place
  across and down the picture. Balls farther off still show in the picture as small circles, but are not detected.
- **Arm:** follows the saved moves. Closing the jaws with a ball at the claw point picks it up; opening them drops it
  where the claw is.
- **Distance sensors:** the ultrasonic sees a ball or sees the arm when it is reached down; the gripper sensor shows a
  held ball.

### Searching (new behaviour, also usable on the real car)
With no ball in view, the car turns in steps of 30 degrees **(my call; 40 at first, which left blind gaps: the camera sits
18 cm ahead of the turning point, so a ball nearer than about 65 cm could fall between two looks)** and looks after each. It
goes for the first ball found. After a full turn without getting to a ball, Collect ends with "no more balls". It does not
drive somewhere else to look **(my call)**.

### Several balls
A choice repeats search, pick and release: **Auto** (until no ball is found) or a **number of balls**, after which it stops
(or earlier, when none is left). Auto in the simulation, one ball by default on the real dashboard **(my call)**. A tick box,
"Come back to the start when done" (on by default), then drives back to where Collect was pressed; not after STOP or a
failure. All of this works only when releasing into the goal area: a ball released at the start lies in front of the car and
would be picked up again.

### Releasing
Collect gets a choice: **Release at: start / goal area**. "Start" behaves as now.

For the goal area:
1. Drive toward the circle's centre and stop where the car's front is 2 cm outside the circle **(my call: 2 cm)**.
2. Play `release`.
3. **Reverse before turning**, far enough that the turning corners stay outside the circle.
4. If the car is already closer than the stopping place, it backs away first.

### Keeping out of the area
- Any drive whose straight line would bring the body into the circle goes around it by an extra point beside the circle.
- A ball whose pick would require the body inside the circle is left and reported **(my call)**.
- The camera ignores balls estimated to be inside the goal area, so delivered balls are not collected again.

## Car dimensions

Distances are from the point the car turns about. All are adjustable fields in the simulation window.

| Part | Value | Where it comes from |
|---|---|---|
| Body | 34 x 16 cm | dashboard |
| Ultrasonic sensor | 14 cm ahead | dashboard |
| Camera | 18 cm ahead, 55 degree view | dashboard |
| Gripper sensor, arm reached down | 22 cm ahead | measured 8 cm from the ultrasonic |
| Claw point (pick and drop) | 21 cm ahead | **estimate** from the taught grab spot and the pick move |

**The estimate matters.** With the front 2 cm outside the circle, a 21 cm claw drops the ball only **2 cm inside the
edge**. A 5 cm ball would sit partly on the line. A longer measured reach moves it further in; until then the window
shows how far inside the ball lands.

## Limits on the real car

- Goal-area positions come from the gyro and encoders, which drift; the area is a place on the map, not something the car
  sees.
- Ignoring delivered balls needs a distance estimate. It is good with the camera distances calibrated, rough without; the
  Collect window warns when they are not.

## How we will know it works

- Automatic tests for each behaviour.
- Many random layouts run in the simulation without a screen: share of balls delivered into the area, and **zero**
  moments with the car body inside the circle.
- You watch it in the simulation window.

## Left to the builder

- File layout, the simulated car's timing, how the window is drawn.
