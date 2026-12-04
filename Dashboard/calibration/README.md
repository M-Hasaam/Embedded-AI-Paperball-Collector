# Calibration

Every calibration of the car, the camera and the arm, as JSON, kept in git so that it survives a lost folder or another laptop,
and its history shows when it changed. A file that is missing or unreadable gives the default in its row, so nothing breaks.

The simulation (`dashboard.py --sim`) never writes here: the files below that the program writes go to `data/sim/` for it.

| File | What it holds | Set by | Redo when |
|---|---|---|---|
| `ball_calibration.json` | the camera's distances: how far a ball is, from where its box ends in the picture | Collect window, step 1, **Calibrate by driving back** (or by hand) | the camera is moved, tilted, rotated or changed |
| `wheels.json` | real cm per counted cm for each wheel (also rewrites `ball_calibration.json` and the speeds in `car_speed.json`) | Collect window, camera setup, **Full calibration with marker** | the wheels, encoders or floor change |
| `grab_spot.json` | where the ball sits in the picture, and what the distance sensor reads, when the pick-up move works | Collect window, step 2, **Set grab spot** | the pick-up move or the arm changes |
| `floor_level.json` | the accelerometer's tilt zero (pitch, roll) | the level panel, **Set flat** | the sensor is remounted |
| `path_settings.json` | path driving: when to slow down, which wheel to trust, how far a turn is asked for extra, the stop distances | the path map's settings | tuning |
| `car_dims.json` | the car's length and width, where the sensors, the camera and the claw are (cm from the point it turns about), the camera's view angle (default 55 degrees) | the simulation's path map; edit by hand for the real car | the hardware changes |
| `car_speed.json` | the car's speed at 100%, in cm/s (default 30) | the path map's **Test drive (calibrate)** | the wheels, the battery or the floor change |
| `servo_rails.json` | the scale of the servo supply voltages the dashboard shows (meter voltage / voltage shown; defaults 1.0 and 0.951) | by hand, from a multimeter | the board changes |
| `goal_area.json` | the goal area the dashboard starts with: its middle on the path map (`x`, `y` cm from where the car starts, + y ahead) and `radius` (cm); `{"on": false}` = none. Default: 0, 500, radius 10 | the path map's **Save as default goal** (the simulation keeps its own copy in `data/sim/`) | the goal moves |
| `motion.json` | how fast the car moves and how long it waits: `drive_speed_pct` (100), `turn_speed_pct` (90), `confirm_turn_speed_pct` (40, turning back to check something seen while turning), `turn_quiet_s` (0.15), `turn_settle_s` (0.2), `drive_settle_s` (0.25), `camera_settle_s` (0.25), `no_ball_s` (1.5), `goal_wait_s` (10), `goal_waits` (6). Read when the dashboard starts | by hand | turns land badly, or the car should move or decide faster or slower |
| `approach.json` | numbers of Collect's approach that were measured: `size_cm_px` (a ball's box this many pixels wide would be 1 cm away: used when only its size says how far it is; default 3000), `turn_short_deg` (the car stops this much short of a turn; default 1), `camera_margin_cm` (kept from the camera's estimate; default 5) | by hand, from the Collect log | a different ball, camera or floor |
| `search.json` | written by Collect's **Edit settings** button (the simulation writes its own in data/sim/): `look_range_cm` (floor counts as seen up to this far from the camera; without the file, approach.json's), `skip_seen_cm` (70, an arena search point is skipped when the floor this near it is seen), `standing_only` (false, count only looks taken standing still), `never_skip` (false). The same button also writes motion.json and path_settings.json |

## In the firmware, not here

The car cannot read these files. They are constants in `Embedded/esp32-s3/AI_Car/AI_Car.ino`:

- the wheel's distance per encoder pulse (0.55 cm), measured against a tape
- the gyro's zero (taken at every power-on while the car stands still)
- the distance the car rolls on after a stop (learned by the car from every drive, forgotten on restart)
