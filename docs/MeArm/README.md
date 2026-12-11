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

## Plate 2 for an MG996R base servo

Plate 2 (the diamond) is redrawn for an MG996R turning the base: the 23.0 x 12.2 mm MG90
opening and its two screw holes are replaced by a 41.4 x 20.4 mm opening and four 2.65 mm screw holes (49.5 x 10 mm apart, as
in plates 12 and 4). The diamond outline is unchanged. Its four corner holes are now exactly 35 mm from the centre on both diagonals (they were 32.4 to 35.3 mm out), and the four matching holes in the base plate (part 1) are moved to the same 35 mm circle, so the two plates line up. The opening lies
along the diagonal of the diamond (the long servo does not fit along a side), centred on the plate; the servo shaft is
therefore about 10 mm off the centre. It is already redrawn in `V2.0-Upgraded/MeArmV2.0.dxf`; the numbered picture still
shows the old MG90 opening on plate 2. `MG996R/MeArm-MG996R-plates-1-and-2.dxf` holds just the two changed plates, the base plate (part 1) with its four moved holes and plate 2 in it, to cut on their own. `MG996R/MeArm-MG996R-plate-2.png` compares before and after, and
`python MG996R/plate2_mg996r.py` redraws it. Check the screw positions with calipers before cutting.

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
