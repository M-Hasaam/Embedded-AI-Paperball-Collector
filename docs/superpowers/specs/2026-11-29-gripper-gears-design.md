# Gripper gears, 2.5:1: design

Status: approved on 2026-11-29.

## Why

The gripper has destroyed several SG90 and MG90 servos. It uses only 0 to 90 degrees of the servo. A larger reduction between
the servo and the jaws uses the full 0 to 180 degrees and halves the torque the servo needs for the same jaw force.

## Goal

Replace only the two gears that drive the jaws, so that today's jaw movement takes the whole 180 degrees of the servo.
The servo, jaw pivots, jaws and plates stay where and as they are.

Not part of this work: new jaws, finger extensions, a different servo, and the changes to the dashboard and car code (they
follow once the gears are fitted, because the old gears must never be driven past their old range).

## Approaches

| Approach | Servo for today's jaw movement | Jaw force vs today | |
|---|---|---|---|
| 2:1 gear pair | 0 to 144 degrees | 1.6x | |
| **2.5:1 gear pair** | 0 to 180 degrees | 2x | **Chosen** |
| Extra gear stage (`gripper-reduction` branch) | more than 180 degrees needed | | needs a bracket and bridge |
| MG996R gripper | | much more | heavy, needs more power |

Today's pair is spaced like 8 and 10 teeth (1.25:1), so 2.5:1 is exactly twice today's.

## Design

Measured in `docs/gripper-reduction/gripper_before.blend`: the jaw pivot is 25.9 mm along and 9.05 mm across from the servo
shaft, 27.44 mm apart.

| | Servo gear | Jaw gear |
|---|---|---|
| Replaces | `part_29` and `part_30` | `part_26` |
| Teeth | 10 | 25, over the arc that meshes plus spare teeth for adjusting: two at the open side, one at the closed side (owner's requests) |
| Module | 1.568 mm (so the centres stay where they are) | same |
| Profile | involute, 20 degrees, shifted +0.4 so the small gear's teeth are not undercut | shifted -0.4 |
| Inner corners | rounded, 0.3 mm radius | same |
| Layers | two of 3 mm: the lower with the horn slot tab, the upper with a pocket for the horn arm | one of 3 mm |
| Holes | horn boss hole and screw slot as in `part_30` | two screw holes where `part_26` has them, 2.65 and 2.99 mm across (the sizes that fitted in the owner's MG996R parts), and three 6 mm holes to save weight |
| Body | | no round body: a hub round the pivot and an arm to the second screw (owner's request) |

- **Motion:** servo 0 = jaws open (72 degrees from closed), servo 180 = closed. Closed, the horn points the same way as today;
  opening, it swings away from the jaw gear and never reaches it.
- **Joining the servo gear's layers:** glue, or 3D print it as one piece. Today's two screw holes do not fit inside it.
- **Play between the teeth:** about 0.2 mm.
- **Files:** `docs/gripper-gears/`: a script that draws the gears, DXF files for laser cutting, STL files for 3D printing, a
  preview picture and a short README. Both file kinds are made because the way of making them is not decided.

## Checks

- Over the whole 180 degrees the two gears never overlap, and stay close enough to drive each other.
- The horn arm and its tab never touch the jaw gear.
- By hand on the real gripper: the centre distance, the horn's size, and that the screw at the other jaw's pivot stays below
  the jaw gear (the new gear reaches about 3 mm further than today's).

## Left to the builder

Tooth drawing details, the shape of the jaw gear's body, clearances round the horn, and file layout.
