# One tracked folder for every calibration

## Intent

The saved calibrations (camera distances, grab spot, floor level, path settings) sat in `Dashboard/data/`, which git ignores, and
several calibrated numbers were constants in the code. A lost folder or another laptop meant starting again, and the history
showed nothing. Put every calibration in one folder that git tracks, as JSON.

## `Dashboard/calibration/` (tracked)

| File | Holds |
|---|---|
| `ball_calibration.json` | camera distances (moved from `data/`) |
| `grab_spot.json` | the taught grab spot (moved) |
| `floor_level.json` | the accelerometer's tilt zero (moved) |
| `path_settings.json` | path driving settings (moved) |
| `car_dims.json` | car size, sensor and camera positions, the camera's view angle (was: code defaults) |
| `car_speed.json` | cm/s at 100%, saved by the Test drive (was: lost on restart) |
| `servo_rails.json` | the servo voltage display scale (was: a constant) |
| `approach.json` | the numbers of Collect's approach that are measured: the ball-size constant, the turn's 1 degree, the camera margin (was: constants) |
| `README.md` | what each is, when to redo it, and the firmware numbers, which the car cannot read from a file |

## Rules

- A file that is missing or unreadable gives the old default: nothing changes until a file says otherwise.
- The simulation never writes here: files the program writes (`ball_calibration`, `grab_spot`, `floor_level`, `path_settings`,
  `car_dims`, `car_speed`) go to `data/sim/` in the simulation. Files only read (`approach`, `servo_rails`, and the view angle in
  `car_dims`) come from this folder in both.
- Tests use temporary folders and never touch this one.

## Not done

Firmware constants (the wheel's 0.55 cm per pulse and the like) stay in the firmware.
