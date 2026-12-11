# MeArm: the robot arm drawings

```
MeArm/
  original/            the original MeArm V1.0 drawing and its build guide (PDF)
  MG996R/              plates redrawn for MG996R servos (parts 12, 4 and 8), picture of the change
  MG996R-new-claw/     the full sheets to cut: MG996R plates + the new 2.5:1 gripper gears, one file per jaw size
  build_sheet.py       rebuilds those sheets from the files above and ../gripper
  test_build_sheet.py  checks of the sheets
```

## The sheets to cut: `MG996R-new-claw/`

Each is one 300 x 200 mm sheet (centimetres, like the original), **cuts only**: no part numbers, no text, no guide frame,
everything on the one layer `CUT`. Choose by the jaws you want:

| File | Jaws | Picture with the numbers |
|---|---|---|
| `MeArmV1.0-MG996R-newclaw-long-jaws.dxf` | the long 4 to 8 cm jaws (27, 28) | `...-long-jaws-numbered.png` |
| `MeArmV1.0-MG996R-newclaw-small-jaws.dxf` | the original small jaws (27, 28) | `...-small-jaws-numbered.png` |

Both have the same MG996R plates and the new gripper gears: the **jaw gear** (26) and the two layers of the **servo gear**
(30 lower, 29 upper, glued together) replace the old gears 26, 29 and 30. The small jaws only just hold a 4 cm ball (see
[`../gripper/jaws`](../gripper/jaws/README.md)); the long jaws are the ones on the robot. Their shapes come from
[`../gripper/gears/files`](../gripper/gears/files) and [`../gripper/jaws/files`](../gripper/jaws/files). Read the gears'
[README](../gripper/gears/README.md) before cutting: use acrylic or print them, the teeth are small.

The two jaw sizes and the three gear pieces did not fit on the original layout, so they are packed into the free gaps of
the sheet (the long-jaw sheet has no small jaws). A few parts sit where the old gears were; the rest is the original layout.

![The long-jaw sheet with its part numbers](MG996R-new-claw/MeArmV1.0-MG996R-newclaw-long-jaws-numbered.png)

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
