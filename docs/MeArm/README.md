# MeArm: the robot arm drawings

```
MeArm/
  original/            the original MeArm V1.0 drawing and its build guide (PDF)
  MG996R/              plates redrawn for MG996R servos (parts 12, 4 and 8), picture of the change
  MG996R-new-claw/     the full sheet: MG996R plates + the new 2.5:1 gripper gears + both jaw sizes (use this one)
  build_sheet.py       rebuilds the full sheet from the files above and ../gripper
  test_build_sheet.py  checks of the sheet
```

## The full sheet: `MG996R-new-claw/MeArmV1.0-MG996R-newclaw.dxf`

Two 300 x 200 mm sheets in one file (centimetres, like the original). Everything is on its own layer, so you choose in
the laser software what is cut:

| Layer | What | Do |
|---|---|---|
| `CUT` | all arm plates, the MG996R plates, the new gripper gears (26, 29, 30) | cut |
| `CUT_SMALL_JAWS` | the original small jaws 27 and 28 (sheet 1) | cut, **or** skip if you use the long jaws |
| `CUT_LONG_JAWS` | the long 4 to 8 cm jaws 27L and 28L (sheet 2, below sheet 1) | cut, **or** skip if you use the small jaws |
| `LABELS_ENGRAVE` | every part number, the title and the licence text | engrave lightly, or switch the layer **off** |
| `SHEET_FRAME` | the 300 x 200 mm guides | never cut |

![Sheet 1](MG996R-new-claw/sheet1-preview.png)

Both jaw pairs work with the same new gears (the small jaws only just hold a 4 cm ball; see
[`../gripper/jaws`](../gripper/jaws/README.md)). The old gears 26, 29 and 30 are gone from the sheet: the **jaw gear** (26)
and the two layers of the **servo gear** (30 lower, 29 upper, glued together) replace them. Their shapes come from
[`../gripper/gears/files`](../gripper/gears/files) and the long jaws from [`../gripper/jaws/files`](../gripper/jaws/files).
Read the gears' [README](../gripper/gears/README.md) before cutting: use acrylic or print them, the teeth are small.

![Sheet 2](MG996R-new-claw/sheet2-long-jaws-preview.png)

## Numbers without cutting them out

In the original file every part number is drawn as an outline on the same layer as the cuts, so the laser cuts the digits
into each part. In this sheet all numbers (and the title and licence text) are on the separate layer `LABELS_ENGRAVE`.
Ways to use it, best first:

1. **Engrave them**: set that layer to *engrave / line mode* at low power and high speed (a test piece first). The numbers
   are marked on the surface and nothing falls out.
2. **Leave them off** and use the picture above (or `LABELS_ENGRAVE` shown in your software) as the key; write the numbers on
   the masking paper or the back with a marker before you separate the parts.
3. **Mark with the paper**: cut with the protective paper on, number the paper side with a marker, peel it off only at assembly.

Parts you add yourself get their number on this layer too (26, 29, 30, 27L, 28L), inside the part or just beside it.

## Rebuilding

```
pip install ezdxf shapely matplotlib
python build_sheet.py
python -m unittest test_build_sheet
```
