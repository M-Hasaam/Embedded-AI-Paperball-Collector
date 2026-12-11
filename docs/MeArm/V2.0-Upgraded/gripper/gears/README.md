# 2.5:1 gears for the gripper

Two new gears so that the jaws' whole movement uses the servo's full 0 to 180 degrees, with twice the force. The servo,
pivots, jaws and plates stay as they are.

![Closed (servo 180), half open (90), open (0)](preview.png)

Left to right: closed (servo 180), half open (90), open (0). Blue = jaw gear, yellow = servo gear, black = servo horn.

| | Teeth | Replaces |
|---|---|---|
| Servo gear (two layers) | 10 | `part_29` and `part_30` |
| Jaw gear (one layer: toothed on one side, an arm to the second screw, three holes to save weight) | 25 | `part_26` |

## 1. Check the real gripper first

The sizes come from the Blender model.

- From the centre of the servo shaft to the centre of the pivot screw of the jaw that carries the big gear: **27.4 mm**.
- The horn: its boss under 7.2 mm across, the arm no longer than 21.4 mm from the shaft centre and under 4.8 mm wide 19 mm
  out, with a screw hole 9 to 16 mm from the shaft centre. **Test-fit it on the first part you make:** this pocket is the one
  size that no drawing or datasheet confirms.
- The end of the **other** jaw's pivot screw (and its nut) must stay below the layer the big gear turns in. The new gear
  reaches about 3 mm further than the old one, and its teeth pass over that screw for most of the jaw's movement.

If one of these differs, change the matching size at the top of `gears.py` and rebuild (see the end).

## 2. Make the parts

Use **acrylic**, or 3D print. The teeth are small (about 2 mm thick), so avoid thin plywood and MDF.

| Way | Files in `files/` | Notes |
|---|---|---|
| Laser cut, 3 mm | `pinion_lower.dxf`, `pinion_upper.dxf`, `jaw_gear.dxf` | choose **millimetres** on import; glue the two servo gear layers; see "Laser cut width" |
| 3D print | `pinion.stl` (one piece), `jaw_gear.stl` | flat as exported, slot tab down, no supports, 100 % infill, 0.15-0.2 mm layers |

**Screw holes and laser cut width:** the jaw gear's holes are drawn at **2.65 mm** (the pivot screw grips) and **2.99 mm**
(the other screw passes through), the sizes in `docs/MeArm/V2.0-Upgraded/MG996R/MeArm-MG996R-parts-12-and-4.dxf`, where the screws
fitted. If that file was cut **as drawn** by the same cutter, cut these files as they are and do **not** add `--kerf`: it would
make the holes tighter than the ones that worked. The teeth then have a little more play (about the cut width), which is
usually harmless; to take it out of the teeth only, rebuild with `python gears.py --backlash 0.05`. Use `--kerf` only if
your cutter's holes come out too large.

**Gluing the servo gear (laser cut):** put the upper layer (open on one side, for the horn) on the lower one (with the
slot), the opening over the slot tab. The teeth of the upper layer must line up with those below. If they cannot, turn the
upper layer over. The upper layer has fewer teeth: the ones at the opening are left out and never used.

## 3. Fit

The gripper's limit is now 180 (section 4). While fitting, do not move the slider past 120 until you know where the jaws
touch: at 120 newly fitted jaws are about 24 degrees from closed.

1. **Screw the horn into the servo gear first**, in the pocket, through the slot. It cannot be done afterwards: the lower
   layer lies between the horn and the servo.
2. Set the gripper slider to **90** and leave the servo powered.
3. Press the horn, with the gear on it, onto the shaft so that it points **straight back, away from the jaw tips**, along the
   length of the gripper. Use the nearest spline position, and fit the horn's centre screw.
4. Hold the jaws **36 degrees from closed** each (about half open) and screw the big gear to its jaw with the two old screws.
   Check which way up it is: with the second screw pointing to the tips and the jaw closed, the teeth reach further round on
   the outer side than on the side facing the other jaw.
5. Move the slider from 0 to 120: smooth, no tight spot, the horn swinging away from the big gear.

### Setting the jaws more open or more closed

The big gear has spare teeth, so it can be seated up to **two teeth towards open** or **one tooth towards closed**:

- Loosen the big gear's two screws (one of them is also the jaw's pivot, so hold the jaw) and lift the gear until its teeth
  clear the servo gear. Turn the jaw and gear together by one tooth, put it back and tighten.
- **One tooth moves each jaw 14.4 degrees** (36 degrees of servo travel). Turned towards closed: the jaws meet at a lower
  servo angle, which may be **below 120**, so move the slider carefully. Turned towards open: they open further, and stop
  short of closed at servo 180.
- For a smaller correction use another angle in the moves. You can also move the horn one spline step, but **only towards
  closed** (the jaws then meet about 6 degrees earlier). One step towards open makes the horn arm hit the big gear at
  servo 0.
- After any change, find the touching angle again (section 4) before running a move: the jaws may now meet **before** the old
  angle, and the servo must not push past that.

## 4. Only then change the software

Step 1 is done; steps 2 to 5 need the angle at which your jaws touch. **Do not use this software with the old gears
fitted:** they could be driven far past closed.

1. **Limits (done):** the gripper's is **180** in `SERVO_ANGLE_MAX` (`AI_Car.ino`), in `SERVO_MAX_ANGLES` and the
   gripper's entry of `SERVO_RANGE_DEFAULT` (`Dashboard/dashboard.py`), and in `SERVO_MAX_ANGLES` (`control_car.py`).
2. **Find the closing angle:** raise the slider slowly until the jaws just touch the ball (or each other, empty). Expect
   somewhere near 180, but go by what you see.
3. **Closing angles:** use **2 to 3 degrees more** than the touching angle in the moves, the warm-up and the gripper's entry
   of `SERVO_CLOSED_ANGLES`. Do not simply double today's 100 or put 180 there: if the jaws meet earlier, the servo pushes
   against a stop, which is what destroys servos, with any gears.
4. Other gripper angles roughly double (today's 45 is about 90). Open stays 0.
5. Close slowly (about 100°/s), not at 600°/s.

## Changing and rebuilding

Needs OpenSCAD (set `OPENSCAD` if it is not in `C:\Program Files\OpenSCAD`). Teeth too tight: raise the play; too loose:
lower it (0.2 mm as shipped). If you build with `--kerf`, add it on every rebuild.

    python gears.py --backlash 0.3 --preview
    python -m unittest test_gears

The tests turn the gears through the whole range in a flat model: they never overlap and stay close enough to drive each
other, and the horn never touches the big gear. Strength, friction and the real horn are only proven on the gripper.
