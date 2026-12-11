# MeArm: the robot arm drawings

```
MeArm/
  V1.0-Original/       the original MeArm V1.0 drawing and its build guide (PDF)
  V2.0-Upgraded/       the full MeArm V2.0 sheet to cut, plus MG996R/ plates and gripper/ (jaws/, gears/, original/, cut-sheet/, other-jaws-unused/)
  build_sheet.py       rebuilds those sheets from the files above
  test_build_sheet.py  checks of the sheets
```

## The sheet to cut: `V2.0-Upgraded/`

One 300 x 200 mm sheet (centimetres, like the original), **cuts only**: no part numbers, no text, no guide frame,
everything on the one layer `CUT`:

| File | Contents | Picture with the numbers |
|---|---|---|
| `MeArmV2.0.dxf` | MG996R plates (4, 8, 12), 2.5:1 gripper gears (26, 29, 30), original small jaws (27, 28) and long 4 to 8 cm jaws (27L, 28L) | `MeArmV2.0-numbered.png` |

The MG996R plates (blue) and the new gripper gears — the **jaw gear** (26) and the two layers of the **servo gear**
(30 lower, 29 upper, glued together) — replace the old parts, while both the original small jaws (`27`, `28`) and the
long 4 to 8 cm jaws (`27L`, `28L`, red — the ones used on the robot) are packed onto the same sheet. Their shapes come from
[`V2.0-Upgraded/gripper/gears/files`](V2.0-Upgraded/gripper/gears/files) and [`V2.0-Upgraded/gripper/jaws/files`](V2.0-Upgraded/gripper/jaws/files). Read the gears'
[README](V2.0-Upgraded/gripper/gears/README.md) before cutting: use acrylic or print them, the teeth are small.

![The MeArm V2.0 sheet with its part numbers](V2.0-Upgraded/MeArmV2.0-numbered.png)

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
