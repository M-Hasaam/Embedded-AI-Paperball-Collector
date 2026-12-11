# Longer jaws for the gripper

## Balls from 4 to 8 cm: use the `4to8cm` pair

![The 4 to 8 cm jaws and the normal jaws with 4, 6 and 8 cm balls](sizes_4to8cm.png)

Top: the new pair. Bottom: the normal (original) jaws on the same new gears. They only just hold the 4 cm ball, when it is
driven close in, and are too short for the 6 and 8 cm balls.

Long, shallow jaws, tips 60 mm from the pivots, 7 mm apart at servo 180, with saw teeth on the inner face (1.3 mm deep, cut
into the face, steep side facing back so a ball does not slide out). Files: `files/jaw_4to8cm_27.dxf`,
`files/jaw_4to8cm_28.dxf` (and `.stl`); `gripper_jaws_4to8cm.blend` shows them and the normal jaws on 4, 6 and 8 cm balls.

**The closing angle must match the ball.** Open to servo 40 to 60, then close to:

| Ball | 4 cm | 4.5 | 5 cm | 5.5 | 6 cm | 6.5 | 7 cm | 7.5 | 8 cm |
|---|---|---|---|---|---|---|---|---|---|
| Jaws touch at servo | 146 | 139 | 132 | 127 | 120 | 115 | 111 | 106 | 102 |
| **Close to** | **154** | **146** | **140** | **134** | **128** | **123** | **118** | **113** | **110** |

One fixed angle cannot do this: 154 would crush an 8 cm ball and stall the servo, and 110 would not touch a 4 cm one. Either
take the size from the camera, or close slowly and let the overload guard stop the jaws (it backs off 5 servo degrees, which
in the model still leaves every round size held, only just for 4 cm).

In the flat model every round size is held. Of 45 lumpy balls, 39 cannot slip out; the 6 that can are 6.8 to 8 cm.

## The two earlier pairs (57 mm and 69 mm), no longer used

Their files and Blender models were moved to [`../other-jaws-unused/`](../other-jaws-unused/). The 4 to 8 cm pair above is the one on the robot.

Jaws that reach further than the old ones, for a paper ball grabbed 2 cm above the floor. Each pair replaces `part_27` and
`part_28` and keeps their gear ends and screw holes. Use them **with the 2.5:1 gears** (`../gears`).

![The original gripper, the 57 mm jaws and the 69 mm jaws](../other-jaws-unused/before_after.png)

| | Original | 57 mm | 69 mm (recommended) |
|---|---|---|---|
| Tips from the pivots | 37 mm | 57 mm | 69 mm |
| Past the middle of a 70 mm ball at the hold | 17 mm short | 6 mm | 15 mm |
| Lumpy balls trapped by a light touch (of 90) | | 6 | 73 |
| Press into the paper at servo 140 (Blender picture) | | about 9 mm | about 3 mm |
| Servo stall torque used to press 1 N at each tip | | 30 % | 37 % |

The 57 mm jaws are shorter but hold only by **squeezing**, so in use they probably work the servo harder, and they need the
car to stop more exactly. Choose them if the length is a real problem and your balls are soft.

## Files

| File | For |
|---|---|
| `files/jaw_4to8cm_27.dxf`, `files/jaw_4to8cm_28.dxf` | laser cutting the 4 to 8 cm pair, 3 mm (choose millimetres on import) |
| `files/*.stl` | 3D printing, flat, 100 % infill |
| `gripper_jaws_4to8cm.blend` | the gripper with the 4 to 8 cm jaws closing on 4, 6 and 8 cm balls |
| `../other-jaws-unused/` | the 57 mm and 69 mm pairs (DXF, STL, Blender models) and their before/after picture |

## Moving them in Blender

**Drag along the timeline** at the bottom of the window: the frame number is the servo angle (0 = fully open, 140 = grab,
180 = fully closed). Past 180 it opens again (servo = 360 minus the frame), so **Space** plays it closing and
opening without a jump.

There are also settings: click the cube called **GRIPPER_CONTROL**, then in the Properties panel open the **Object** tab
(orange square), **Custom Properties**:

| Setting | What it does |
|---|---|
| Use slider | on: the angle below moves the gripper. Off: the timeline moves it |
| Servo angle | 0 = fully open, 180 = fully closed |
| Tips can touch | shows the big gear seated one tooth toward closed, so the new tips meet |
| Show ball | the ball (it also hides itself once the jaws would close past it) |

In the files with several grippers press **Home** with the mouse over the 3D view to see them all. In the `4to8cm` file
each gripper stops at its own ball, and only the first two settings exist.

**Closed and touching (57 and 69 mm pairs).** As designed, the new tips stay 16 mm (69 mm jaws) or 19 mm (57 mm jaws) apart at servo 180. To make
them meet on the real gripper, seat the big gear one tooth toward closed (see `../gears`). Then they touch at servo
**162** (69 mm) or **168** (57 mm): never command more than that, and the grab angle moves from 140 to about **104**.

**Laser:** the screw holes are the sizes of the old jaws. If your earlier parts were cut as drawn and their screws fitted,
cut these as they are. Only if holes come out too large, rebuild with `python jaws.py --kerf 0.15` (your cutter's figure).

## Fitting

Cut and fit **one pair**, both jaws of the same size.

1. Jaw **27** has two holes (the second one screws to the big gear); jaw **28** has one.
2. Screw them on as the old ones were. Mesh the two jaw gears so that, closed, **both tips are the same distance from the
   middle**.
3. Closed and empty, the tips stop about 7 mm apart (`4to8cm`) or 16 to 20 mm apart (57 and 69 mm). They are not meant to
   touch.

## Before any automatic move: the floor

The jaws grab 20 mm above the floor. In the Blender model, parts of the gripper reach **27 mm below** the middle of the jaws
(a side plate; the servo 23 mm) and only 10 mm above. Check which way up yours is mounted: with the servo downwards it would
touch the floor. The gripper is also longer (about **2.3 cm** with the `4to8cm` jaws, **3 cm** with the 69 mm ones, **2 cm** with the 57 mm ones): move the arm
by the sliders first, then teach the grab spot and arm angles again, and add that much to the obstacle stop distances.

## Closing angles for the 57 and 69 mm pairs (with the new gears, closed = servo 180)

For the `4to8cm` pair use the table at the top instead. Open to **60** while approaching and close at about 100°/s.

A ball is lifted only if it can neither slip out between the tips nor **drop down through the jaws**. The smaller the ball,
the further they must close. Least closing needed in the model (allow a few degrees more):

| Ball | 5 cm | 5.4 cm | 6 cm | 7 cm |
|---|---|---|---|---|
| 57 mm pair | 158 | 148 | 134 | 120 to 140 |
| 69 mm pair | drops through | 170 | 155 | 134 to 140 |

At servo 140 the opening between the jaws is still about 64 mm (69 mm pair) or 54 mm (57 mm pair): smaller balls fall
through. Closing far enough for a small ball squeezes a big one hard, so if the servo strains or the guard reports
"STOPPED by the guard", close less.

## Load on the servo

One servo drives both jaws. With an MG90S (2.2 kgf.cm at 6 V), the 2.5:1 gears and 30 % assumed lost to friction:

| Press at each tip | Share of the servo's stall torque |
|---|---|
| 0.1 N (enough to hold a paper ball) | 4 % |
| 0.5 N | 18 % |
| 1 N | 37 % |

A longer jaw needs more torque for the same press: about the same as today with the old gears, and about 1.8 times what the
old jaws would need with the new gears. **What destroys servos is closing against something that will not give**, such as
commanding 180 with a ball between the jaws.

## What is only modelled

The ball tests are flat outlines at the jaws' height, rigid, on a gripper held level. Real paper gives way, rolls and sits
off centre. The ten pick-ups on the car are the real test.

## Changing and rebuilding

The shapes are the points at the top of `jaws.py`. Needs OpenSCAD.

    python -m unittest test_jaws
    python jaws.py
