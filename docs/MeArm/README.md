# MeArm: the robot arm drawings

```
MeArm/
  V1.0-Original/       the original MeArm V1.0 drawing and its build guide (PDF)
  V2.0-Upgraded/       the full MeArm V2.0 sheet to cut, plus MG996R/ plates and gripper/ (jaws/, gears/, original/, cut-sheet/, other-jaws-unused/)
  build_sheet.py       rebuilds those sheets from the files above
  test_build_sheet.py  checks of the sheets
```

## The sheet to cut: `V2.0-Upgraded/`

One 300 x 200 mm sheet for **3 mm acrylic** (centimetres, like the original; the slots are 3.0 to 3.3 mm wide, so thicker or thinner sheet will not fit together), **cuts only**: no part numbers and no text, with the sheet outline on its own layer `SHEET_FRAME`:

| File | Contents | Picture with the numbers |
|---|---|---|
| `MeArmV2.0.dxf` | MG996R plates (2, 4, 8, 12), 2.5:1 gripper gears (26, 29, 30), original small jaws (27, 28) and long 4 to 8 cm jaws (27L, 28L) | `MeArmV2.0-numbered.png` |

The MG996R plates (blue) and the new gripper gears — the **jaw gear** (26) and the two layers of the **servo gear**
(30 lower, 29 upper, glued together) — replace the old parts, while both the original small jaws (`27`, `28`) and the
long 4 to 8 cm jaws (`27L`, `28L`, red — the ones used on the robot) are packed onto the same sheet. Their shapes come from
[`V2.0-Upgraded/gripper/gears/files`](V2.0-Upgraded/gripper/gears/files) and [`V2.0-Upgraded/gripper/jaws/files`](V2.0-Upgraded/gripper/jaws/files). Read the gears'
[README](V2.0-Upgraded/gripper/gears/README.md) before cutting: use acrylic or print them, the teeth are small.

Parts 3 and 5 (two of them), the collars for the MG90 servos of the base and the left and right arms, are left out: the MG996R
plates (2, 4, 12) hold the servos with their own screw holes. Their space is used by the two long jaws, so the sheet stays 300 x 200 mm.

![The MeArm V2.0 sheet with its part numbers](V2.0-Upgraded/MeArmV2.0-numbered.png)

## Plate 2 for an MG996R base servo

The MG996R output shaft is not in the middle of the body but about 9.6 mm from it (measure yours; `SHAFT_OFFSET` in
`MG996R/plate2_oblong.py`). A diamond plate 2 turned 45 degrees would put the shaft 6.8 mm forward and 6.8 mm sideways off the old
arm axis, so plate 2 is now an oblong:

- It is cut **lying down**, 80 x 44 mm, nested in the base plate (part 1), with the 41.4 x 20.4 mm opening and four 2.65 mm screw holes
  (49.5 x 10 mm apart, as in plates 12 and 4) and four post holes.
- It is then **turned 90 degrees and stood upright** (long side along the long side of the base plate), servo fitted with the shaft
  end toward the top of the sheet. The shaft is on the centre line of the base plate, the servo body 9.6 mm below it. The whole group (plate 2, its hole and the post holes) is moved 7 mm toward the top of the sheet, as far from the bottom as the base plate allows (8.4 mm of material left above the upper post holes), so the arm axis is 7 mm above where the old MG90 shaft stood (`SHIFT_UP` in the script).
- The four small holes in the base plate above and below the hole are the post holes for the upright plate (68 x 20 mm apart), so the
  plate stands on solid base plate material. Part 14 sits on the shaft, centred on the new axis; plate 2 sticks out about 24 mm below it.

`MG996R/MeArm-MG996R-plate-2.png` shows the cut, the plate standing with the servo, and part 14 above. `MG996R/MeArm-MG996R-plates-1-and-2.dxf`
holds just the base plate and plate 2, to cut on their own; the whole sheet is `V2.0-Upgraded/MeArmV2.0.dxf`. Check the screw
positions with calipers before cutting.

## Base plate (part 1) holes

The eight 3 mm holes of the original kit (they held its controller board and wiring) are taken out, and four 3 mm holes are added in the
corners, 8 mm from both edges, for feet or standoffs (`V2.0-Upgraded/MG996R/base_plate_holes.py`). The free area below the plate 2 posts is
about 95 x 50 mm: room for two of the usual boards (for example an ESP32-S3 dev board and a buck converter), not for an Arduino Uno.
Boards are not drilled yet; give the exact module and its hole spacing and I will add the holes.

## Part numbers

In the original file every part number is drawn as an outline on the cut layer, so the laser cuts the digits into each
part. The cut files here have no numbers at all. Use the numbered pictures as the key: the numbers are the original
MeArm part numbers (the new gears keep 26, 29 and 30, the jaws 27 and 28). Write them on the protective paper or the
back with a marker before you separate the parts.

## Rebuilding

```
pip install ezdxf shapely matplotlib opencv-python-headless
python build_sheet.py
python -m unittest test_build_sheet
```
