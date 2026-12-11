# Fair 400-Frame Leakage-Free Evaluation: paperball-v2.0 vs v2.1 vs v2.2

## 1. Exclusion Audit (Zero Training/Test Overlap)
- **Seed source (`recording_1`):** `train=76`, `valid=5`, `test=6` (`87` images total across `14` `rec_*` sessions). Every image matched an exact `(session_id, frame_number)` in `Dashboard/data/recordings/`.
- **Exclusion rule:** Excluded each matched frame and all frames within `+/-5` frame numbers in the same session (`843` frames removed across `14` sessions out of `40,401` total frames across `46` `rec_*` folders -> `39,558` eligible frames remaining).
- **Other dataset folders:** Checked `agilex_desk`, `lowcam_front`, `confusion`, `normal`, `negative`, `test1`, `test2` by filename and `64-bit dhash` against all `40,401` recording frames (`5` raw dhash coincidences in dark frames were manually inspected and rejected -> **`0` ESP32-CAM recording frames** found in any other dataset folder).
- **Zero earlier test reuse:** Avoided all `120` frames used in previous 60-frame evaluations (`0` reused frames in `fair400_frames.txt`).

<details>
<summary>Per-session exclusion counts (click to expand)</summary>

```text
recording_1 seeds: train=76, valid=5, test=6 (total=87)
Excluded per session (+/-5 frame numbers around each recording_1 seed):
  rec_20261124_234803: total=512, seeds=8, excluded=73, remaining=439
  rec_20261125_002500: total=677, seeds=8, excluded=83, remaining=594
  rec_20261127_180356: total=411, seeds=7, excluded=72, remaining=339
  rec_20261127_190811: total=211, seeds=8, excluded=83, remaining=128
  rec_20261127_191035: total=255, seeds=7, excluded=62, remaining=193
  rec_20261127_204557: total=488, seeds=7, excluded=72, remaining=416
  rec_20261127_204850: total=513, seeds=7, excluded=72, remaining=441
  rec_20261127_232349: total=357, seeds=8, excluded=83, remaining=274
  rec_20261201_020146: total=730, seeds=3, excluded=24, remaining=706
  rec_20261201_020548: total=341, seeds=1, excluded=11, remaining=330
  rec_20261201_023857: total=952, seeds=7, excluded=60, remaining=892
  rec_20261201_032553: total=1368, seeds=5, excluded=38, remaining=1330
  rec_20261201_033413: total=1331, seeds=5, excluded=44, remaining=1287
  rec_20261202_022130: total=1300, seeds=6, excluded=66, remaining=1234
Total across 46 rec_* folders: total=40401, excluded=843, remaining=39558
Other dataset folders (agilex_desk, lowcam_front, confusion, normal, negative, test1, test2): 0 ESP32-CAM recording frames.
```
</details>

## 2. Test Set Composition & Ground Truth Summary
- **Stratified sampling (`seed=42`):** `400` frames drawn evenly across `43` active recording sessions (`3` tiny folders `< 10` frames excluded) and equal temporal bins within each session -> saved to [`results/fair400_frames.txt`](./fair400_frames.txt).
- **Blind ground truth (annotated before running models):** [`results/fair400_truth.csv`](./fair400_truth.csv) and [`results/fair400_unsure.csv`](./fair400_unsure.csv).
  - **Ball-free frames:** `186 / 400` (`46.5%`, requirement `>= 20%`).
  - **Frames with `>= 1` ball:** `214 / 400` (`53.5%`), containing **`277` GT balls** (`114` `easy`, `163` `hard`).
  - **Frames with `>= 1` hard ball:** `124 / 400` (`31.0%`, requirement `>= 20%`).
  - **Doubtful (`unsure`) objects excluded from TP/FP:** `9` ambiguous objects across `8` frames (tiny background scraps under furniture / heavily gripper-blocked blurry white patches).
- **Matching rule:** Greedy 1-to-1 matching sorted by confidence descending, **`IoU >= 0.3`**. Any detection with `IoU >= 0.3` against an `unsure` box is ignored (neither TP nor FP). Executed with [`Dashboard/helpers/ball_detector.py`](../../../../Dashboard/helpers/ball_detector.py) (`BallDetector.detect`) interleaved across all 6 `(model, conf)` configurations per frame after warmup.

## 3. Overall Results Table

| model | conf | TP | FP | missed | precision | recall | F1 | F1 95% CI | ms/frame |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| v2.0 | 0.50 | 161 | 0 | 116 | 1.0000 | 0.5812 | **0.7352** | [0.6837, 0.7772] | 35.12 |
| v2.0 | 0.25 | 180 | 2 | 97 | 0.9890 | 0.6498 | **0.7843** | [0.7394, 0.8235] | 35.03 |
| v2.1 | 0.50 | 198 | 16 | 79 | 0.9252 | 0.7148 | **0.8065** | [0.7623, 0.8458] | 34.93 |
| v2.1 | 0.25 | 210 | 32 | 67 | 0.8678 | 0.7581 | **0.8092** | [0.7689, 0.8453] | 34.98 |
| v2.2 | 0.50 | 228 | 8 | 49 | 0.9661 | 0.8231 | **0.8889** | [0.8543, 0.9159] | 34.94 |
| v2.2 | 0.25 | 232 | 16 | 45 | 0.9355 | 0.8375 | **0.8838** | [0.8507, 0.9109] | 34.96 |

*(All three models share virtually identical CPU latency ~`34.9–35.1 ms/frame` mean, ~`34.7–34.9 ms/frame` median.)*

## 4. Verdict, Statistical Significance & Comparison to Earlier 60-Frame Test
- **Best model:** **`paperball-v2.2` at `conf=0.5`** (`F1 = 0.8889`, Precision `0.9661`, Recall `0.8231`, `8` FPs across 400 frames). Lowering `v2.2` to `conf=0.25` trades `4` additional true detections (`missed` `49 -> 45`) for `8` more false positives (`FP` `8 -> 16`), slightly lowering F1 to `0.8838`.
- **Bootstrap 95% CIs (`1,000` frame-level resamples, `seed=42`):**
  - `v2.2@0.5` **`[0.8543, 0.9159]`** is **strictly non-overlapping** with both `v2.1@0.25` `[0.7689, 0.8453]`, `v2.1@0.5` `[0.7623, 0.8458]`, `v2.0@0.25` `[0.7394, 0.8235]`, and `v2.0@0.5` `[0.6837, 0.7772]`.
  - Paired bootstrap F1 differences confirm zero ambiguity: `v2.2@0.5 - v2.1@0.5 = +0.0824` (`95% CI [+0.0529, +0.1164]`, `p <= 0.001`), `v2.2@0.5 - v2.0@0.25 = +0.1046` (`95% CI [+0.0723, +0.1392]`, `p <= 0.001`). By contrast, `v2.1` and `v2.0@0.25` overlap (`+0.0222`, `p = 0.132`).
  - **Conclusion:** **`v2.2`'s lead is completely real (`+0.082` to `+0.105` F1), NOT a training-overlap artifact.**
- **Comparison with earlier 60-frame test (`v2.2@0.5 F1 = 0.883`, `v2.0@0.25 F1 = 0.857`, `v2.1@0.5 F1 = 0.835`):**
  - `v2.2@0.5` holds steady (`0.883 -> 0.8889`) even with all `recording_1` frames and `+/-5` neighbors excluded.
  - `v2.0@0.25` drops from `0.857 -> 0.7843` and `v2.1@0.5` drops from `0.835 -> 0.8065` on the larger `400`-frame stratified suite because this benchmark contains a much higher share of hard conditions (`163` hard vs `114` easy balls, including distant `<=35px` balls, gripper occlusion, motion blur, and low light), where `v2.2` excels (`Hard Recall = 70.6%` vs `55.2%` for `v2.1@0.5` and `44.2%` for `v2.0@0.25`).

## 5. Easy vs. Hard Recall Breakdown (`IoU >= 0.3`)

| model | conf | Easy TP / 114 | Easy Recall | Hard TP / 163 | Hard Recall |
|---|---:|---:|---:|---:|---:|
| v2.0 | 0.50 | 101 / 114 | 0.8860 | 60 / 163 | 0.3681 |
| v2.0 | 0.25 | 108 / 114 | 0.9474 | 72 / 163 | 0.4417 |
| v2.1 | 0.50 | 108 / 114 | 0.9474 | 90 / 163 | 0.5521 |
| v2.1 | 0.25 | 109 / 114 | 0.9561 | 101 / 163 | 0.6196 |
| v2.2 | 0.50 | 113 / 114 | 0.9912 | 115 / 163 | 0.7055 |
| v2.2 | 0.25 | 113 / 114 | 0.9912 | 119 / 163 | 0.7301 |

## 6. Per-Session Breakdown (All 43 Active Sessions)

| Session | GT | v2.0@0.5 F1 (TP/FP/M) | v2.0@0.25 F1 (TP/FP/M) | v2.1@0.5 F1 (TP/FP/M) | v2.1@0.25 F1 (TP/FP/M) | v2.2@0.5 F1 (TP/FP/M) | v2.2@0.25 F1 (TP/FP/M) |
|---|---:|---|---|---|---|---|---|
| rec_20261124_234803 | 7 | 0.44 (2/0/5) | 0.44 (2/0/5) | 0.60 (3/0/4) | 0.83 (5/0/2) | 1.00 (7/0/0) | 1.00 (7/0/0) |
| rec_20261125_000537 | 4 | 0.86 (3/0/1) | 0.86 (3/0/1) | 1.00 (4/0/0) | 1.00 (4/0/0) | 1.00 (4/0/0) | 1.00 (4/0/0) |
| rec_20261125_002500 | 8 | 0.22 (1/0/7) | 0.22 (1/0/7) | 0.40 (2/0/6) | 0.40 (2/0/6) | 0.77 (5/0/3) | 0.77 (5/0/3) |
| rec_20261127_180356 | 5 | 0.89 (4/0/1) | 1.00 (5/0/0) | 1.00 (5/0/0) | 1.00 (5/0/0) | 1.00 (5/0/0) | 1.00 (5/0/0) |
| rec_20261127_190811 | 7 | 1.00 (7/0/0) | 1.00 (7/0/0) | 1.00 (7/0/0) | 1.00 (7/0/0) | 1.00 (7/0/0) | 1.00 (7/0/0) |
| rec_20261127_191035 | 7 | 1.00 (7/0/0) | 1.00 (7/0/0) | 0.78 (7/4/0) | 0.74 (7/5/0) | 1.00 (7/0/0) | 1.00 (7/0/0) |
| rec_20261127_204557 | 8 | 0.93 (7/0/1) | 1.00 (8/0/0) | 1.00 (8/0/0) | 0.94 (8/1/0) | 1.00 (8/0/0) | 1.00 (8/0/0) |
| rec_20261127_204850 | 8 | 1.00 (8/0/0) | 1.00 (8/0/0) | 1.00 (8/0/0) | 1.00 (8/0/0) | 1.00 (8/0/0) | 1.00 (8/0/0) |
| rec_20261127_232349 | 8 | 0.93 (7/0/1) | 1.00 (8/0/0) | 1.00 (8/0/0) | 1.00 (8/0/0) | 1.00 (8/0/0) | 1.00 (8/0/0) |
| rec_20261201_020146 | 17 | 0.64 (8/0/9) | 0.69 (9/0/8) | 0.69 (9/0/8) | 0.74 (10/0/7) | 0.97 (16/0/1) | 0.97 (16/0/1) |
| rec_20261201_020548 | 14 | 0.67 (7/0/7) | 0.73 (8/0/6) | 0.70 (8/1/6) | 0.75 (9/1/5) | 0.78 (9/0/5) | 0.78 (9/0/5) |
| rec_20261201_023857 | 11 | 0.95 (10/0/1) | 0.95 (10/0/1) | 0.95 (10/0/1) | 0.83 (10/3/1) | 1.00 (11/0/0) | 1.00 (11/0/0) |
| rec_20261201_032553 | 15 | 0.85 (11/0/4) | 0.85 (11/0/4) | 0.80 (10/0/5) | 0.77 (10/1/5) | 0.93 (13/0/2) | 0.93 (13/0/2) |
| rec_20261201_033413 | 26 | 0.73 (15/0/11) | 0.73 (15/0/11) | 0.89 (21/0/5) | 0.94 (23/0/3) | 0.94 (23/0/3) | 0.92 (23/1/3) |
| rec_20261202_022130 | 9 | 0.71 (5/0/4) | 0.80 (6/0/3) | 0.80 (6/0/3) | 0.75 (6/1/3) | 0.80 (6/0/3) | 0.80 (6/0/3) |
| rec_20261204_172131 | 6 | 0.29 (1/0/5) | 0.29 (1/0/5) | 0.80 (4/0/2) | 0.80 (4/0/2) | 1.00 (6/0/0) | 1.00 (6/0/0) |
| rec_20261204_182423 | 0 | no-ball (0/0/0) | no-ball (0/0/0) | no-ball (0/0/0) | no-ball (0/0/0) | no-ball (0/0/0) | no-ball (0/0/0) |
| rec_20261205_165114 | 2 | 0.00 (0/0/2) | 0.00 (0/1/2) | 0.67 (1/0/1) | 0.67 (1/0/1) | 0.00 (0/1/2) | 0.00 (0/1/2) |
| rec_20261205_165454 | 1 | 1.00 (1/0/0) | 1.00 (1/0/0) | 1.00 (1/0/0) | 1.00 (1/0/0) | 1.00 (1/0/0) | 1.00 (1/0/0) |
| rec_20261205_184649 | 0 | no-ball (0/0/0) | no-ball (0/0/0) | no-ball (0/0/0) | no-ball (0/0/0) | no-ball (0/0/0) | no-ball (0/0/0) |
| rec_20261205_215557 | 1 | 1.00 (1/0/0) | 1.00 (1/0/0) | 1.00 (1/0/0) | 1.00 (1/0/0) | 1.00 (1/0/0) | 1.00 (1/0/0) |
| rec_20261205_221106 | 0 | no-ball (0/0/0) | no-ball (0/0/0) | 0.00 (0/5/0) | 0.00 (0/6/0) | 0.00 (0/5/0) | 0.00 (0/5/0) |
| rec_20261205_224539 | 0 | no-ball (0/0/0) | no-ball (0/0/0) | 0.00 (0/2/0) | 0.00 (0/3/0) | 0.00 (0/2/0) | 0.00 (0/4/0) |
| rec_20261205_231502 | 5 | 0.75 (3/0/2) | 0.67 (3/1/2) | 0.75 (3/0/2) | 0.80 (4/1/1) | 1.00 (5/0/0) | 0.91 (5/1/0) |
| rec_20261205_233510 | 0 | no-ball (0/0/0) | no-ball (0/0/0) | no-ball (0/0/0) | no-ball (0/0/0) | no-ball (0/0/0) | no-ball (0/0/0) |
| rec_20261205_234827 | 3 | 0.80 (2/0/1) | 0.80 (2/0/1) | 1.00 (3/0/0) | 1.00 (3/0/0) | 1.00 (3/0/0) | 1.00 (3/0/0) |
| rec_20261206_001939 | 2 | 1.00 (2/0/0) | 1.00 (2/0/0) | 1.00 (2/0/0) | 0.80 (2/1/0) | 1.00 (2/0/0) | 1.00 (2/0/0) |
| rec_20261206_165647 | 3 | 0.50 (1/0/2) | 0.50 (1/0/2) | 0.50 (1/0/2) | 0.50 (1/0/2) | 0.50 (1/0/2) | 0.80 (2/0/1) |
| rec_20261206_182605 | 2 | 0.67 (1/0/1) | 0.67 (1/0/1) | 0.67 (1/0/1) | 0.67 (1/0/1) | 0.67 (1/0/1) | 0.67 (1/0/1) |
| rec_20261206_183122 | 6 | 0.80 (4/0/2) | 0.91 (5/0/1) | 0.60 (3/1/3) | 0.73 (4/1/2) | 0.91 (5/0/1) | 0.91 (5/0/1) |
| rec_20261206_185930 | 7 | 0.44 (2/0/5) | 1.00 (7/0/0) | 1.00 (7/0/0) | 0.93 (7/1/0) | 1.00 (7/0/0) | 1.00 (7/0/0) |
| rec_20261206_190611 | 6 | 0.91 (5/0/1) | 0.91 (5/0/1) | 0.92 (6/1/0) | 0.92 (6/1/0) | 1.00 (6/0/0) | 1.00 (6/0/0) |
| rec_20261206_191728 | 3 | 0.50 (1/0/2) | 0.50 (1/0/2) | 0.50 (1/0/2) | 0.50 (1/0/2) | 0.50 (1/0/2) | 0.50 (1/0/2) |
| rec_20261206_194329 | 4 | 0.40 (1/0/3) | 0.86 (3/0/1) | 0.67 (2/0/2) | 0.86 (3/0/1) | 0.86 (3/0/1) | 0.86 (3/0/1) |
| rec_20261206_194520 | 8 | 0.67 (4/0/4) | 0.67 (4/0/4) | 0.67 (4/0/4) | 0.62 (4/1/4) | 0.67 (4/0/4) | 0.62 (4/1/4) |
| rec_20261206_194755 | 4 | 0.67 (2/0/2) | 0.86 (3/0/1) | 0.75 (3/1/1) | 0.75 (3/1/1) | 0.86 (3/0/1) | 1.00 (4/0/0) |
| rec_20261207_005802 | 7 | 0.73 (4/0/3) | 0.83 (5/0/2) | 0.92 (6/0/1) | 0.86 (6/1/1) | 0.92 (6/0/1) | 0.86 (6/1/1) |
| rec_20261207_010128 | 6 | 0.50 (2/0/4) | 0.67 (3/0/3) | 0.50 (2/0/4) | 0.80 (4/0/2) | 0.91 (5/0/1) | 0.91 (5/0/1) |
| rec_20261207_011643 | 6 | 1.00 (6/0/0) | 1.00 (6/0/0) | 1.00 (6/0/0) | 1.00 (6/0/0) | 1.00 (6/0/0) | 1.00 (6/0/0) |
| rec_20261207_120448 | 15 | 0.33 (3/0/12) | 0.50 (5/0/10) | 0.70 (8/0/7) | 0.70 (8/0/7) | 0.70 (8/0/7) | 0.70 (8/0/7) |
| rec_20261207_121112 | 11 | 0.62 (5/0/6) | 0.62 (5/0/6) | 0.62 (5/0/6) | 0.67 (6/1/5) | 0.78 (7/0/4) | 0.78 (7/0/4) |
| rec_20261207_121406 | 11 | 0.71 (6/0/5) | 0.71 (6/0/5) | 0.86 (9/1/2) | 0.82 (9/2/2) | 0.84 (8/0/3) | 0.86 (9/1/2) |
| rec_20261207_133305 | 4 | 0.67 (2/0/2) | 0.67 (2/0/2) | 0.86 (3/0/1) | 0.86 (3/0/1) | 0.67 (2/0/2) | 0.75 (3/1/1) |

## 7. False Positives Breakdown & Complete List

### 7a. False Positives Grouped by Cause (at `conf=0.25` / `conf=0.5`)

| Cause | v2.0 (`@0.25` / `@0.5`) | v2.1 (`@0.25` / `@0.5`) | v2.2 (`@0.25` / `@0.5`) |
|---|---:|---:|---:|
| ArUco marker / white card | 0 / 0 | 2 / 2 | 1 / 0 |
| Duplicate/sub-part box on true ball | 0 / 0 | 16 / 7 | 2 / 0 |
| Floor pattern / glare | 0 / 0 | 2 / 0 | 1 / 0 |
| Floor pattern / shadow / gripper | 0 / 0 | 0 / 0 | 1 / 0 |
| Other object: crumpled plastic bag | 2 / 0 | 12 / 7 | 11 / 8 |

Key takeaway on FPs:
- At `conf=0.5`, **100% of `v2.2`'s 8 false positives** come from a single distractor class: a **crumpled blue plastic bag** seen at dark indoor edges. It produced **zero** FPs on floor patterns, ArUco markers, cardboard boxes, or duplicate sub-part boxes.
- **`v2.1`'s leading FP mode (15/32 at `0.25`, 8/16 at `0.5`)** is predicting a **duplicate sub-part box** on the upper-right crinkle of an already-detected paper ball.

### 7b. Every False Positive Instance (`conf >= 0.25`, `[0.5+]` noted)

| model | frame | score | `>0.5` | cause | description |
|---|---|---:|:---:|---|---|
| v2.0 | `rec_20261205_231502/f00131_t0032.64.jpg` | 0.4265 | no | Other object: crumpled plastic bag | Crumpled white/grey bag peeking at extreme right edge |
| v2.0 | `rec_20261205_165114/f00672_t0155.30.jpg` | 0.3119 | no | Other object: crumpled plastic bag | Crumpled blue polythene bag on dark floor |
| v2.1 | `rec_20261206_190611/f00021_t0005.25.jpg` | 0.8427 | yes | Duplicate/sub-part box on true ball | Secondary box on upper-left crinkle of already-detected ball |
| v2.1 | `rec_20261127_191035/f00107_t0025.92.jpg` | 0.8294 | yes | Duplicate/sub-part box on true ball | Secondary box on upper-right crinkle of already-detected ball |
| v2.1 | `rec_20261127_191035/f00154_t0036.88.jpg` | 0.8060 | yes | Duplicate/sub-part box on true ball | Secondary box on upper-right crinkle of already-detected ball |
| v2.1 | `rec_20261127_191035/f00170_t0040.45.jpg` | 0.7842 | yes | Duplicate/sub-part box on true ball | Secondary box on upper-right crinkle of already-detected ball |
| v2.1 | `rec_20261206_183122/f00428_t0100.42.jpg` | 0.7105 | yes | Duplicate/sub-part box on true ball | Secondary box on upper half of already-detected ball |
| v2.1 | `rec_20261127_191035/f00039_t0008.81.jpg` | 0.7008 | yes | Duplicate/sub-part box on true ball | Secondary box on upper-right crinkle of already-detected ball |
| v2.1 | `rec_20261201_020548/f00187_t0044.22.jpg` | 0.6860 | yes | Duplicate/sub-part box on true ball | Tighter sub-box (IoU=0.17 < 0.3) on close blurry ball |
| v2.1 | `rec_20261207_121406/f00355_t0140.06.jpg` | 0.6590 | yes | ArUco marker / white card | Left-edge white ArUco marker |
| v2.1 | `rec_20261206_194755/f00080_t0018.55.jpg` | 0.6544 | yes | ArUco marker / white card | White paper surface/corner beside dark gripper arm |
| v2.1 | `rec_20261205_221106/f01064_t0560.30.jpg` | 0.6363 | yes | Other object: crumpled plastic bag | Blue plastic bag on far-left corridor edge |
| v2.1 | `rec_20261205_224539/f01373_t1040.73.jpg` | 0.6272 | yes | Other object: crumpled plastic bag | Blue plastic bag on far-left corridor edge |
| v2.1 | `rec_20261205_224539/f01512_t1075.50.jpg` | 0.5628 | yes | Other object: crumpled plastic bag | Blue plastic bag on far-left corridor edge |
| v2.1 | `rec_20261205_221106/f01259_t0606.66.jpg` | 0.5416 | yes | Other object: crumpled plastic bag | Blue plastic bag on far-left corridor edge |
| v2.1 | `rec_20261205_221106/f00992_t0542.50.jpg` | 0.5162 | yes | Other object: crumpled plastic bag | Blue plastic bag on far-left corridor edge |
| v2.1 | `rec_20261205_221106/f00679_t0468.17.jpg` | 0.5104 | yes | Other object: crumpled plastic bag | Blue plastic bag on far-left corridor edge |
| v2.1 | `rec_20261205_221106/f00802_t0497.36.jpg` | 0.5032 | yes | Other object: crumpled plastic bag | Blue plastic bag on far-left corridor edge |
| v2.1 | `rec_20261201_023857/f00772_t0184.33.jpg` | 0.4989 | no | Duplicate/sub-part box on true ball | Secondary box on right crinkle of already-detected ball |
| v2.1 | `rec_20261207_121112/f00165_t0045.67.jpg` | 0.4912 | no | Floor pattern / glare | Bright hallway stair-railing glare below gripper-held ball |
| v2.1 | `rec_20261127_204557/f00283_t0063.66.jpg` | 0.4411 | no | Duplicate/sub-part box on true ball | Secondary box on upper half of already-detected ball |
| v2.1 | `rec_20261205_231502/f00131_t0032.64.jpg` | 0.4024 | no | Other object: crumpled plastic bag | Crumpled white/grey bag peeking at extreme right edge |
| v2.1 | `rec_20261207_121406/f00562_t0226.16.jpg` | 0.3640 | no | Duplicate/sub-part box on true ball | Top-left fragment (IoU=0.10 < 0.3) of already-detected held ball |
| v2.1 | `rec_20261206_185930/f00001_t0000.31.jpg` | 0.3604 | no | Duplicate/sub-part box on true ball | Secondary sub-box (IoU=0.25 < 0.3) on upper half of close ball |
| v2.1 | `rec_20261206_001939/f00525_t0132.41.jpg` | 0.3603 | no | Other object: crumpled plastic bag | Crumpled shiny silver/grey plastic bag inside open shelf |
| v2.1 | `rec_20261206_194520/f00071_t0016.92.jpg` | 0.3293 | no | Duplicate/sub-part box on true ball | Secondary box on upper tip of already-detected ball |
| v2.1 | `rec_20261201_023857/f00897_t0215.62.jpg` | 0.3174 | no | Duplicate/sub-part box on true ball | Secondary box on right crinkle of already-detected ball |
| v2.1 | `rec_20261205_224539/f01134_t0977.80.jpg` | 0.3039 | no | Other object: crumpled plastic bag | Blue plastic bag on far-left corridor edge |
| v2.1 | `rec_20261207_005802/f00174_t0041.06.jpg` | 0.2752 | no | Duplicate/sub-part box on true ball | Right peeking corner of gripper-occluded ball (IoU=0.11 < 0.3) |
| v2.1 | `rec_20261202_022130/f01191_t0296.45.jpg` | 0.2747 | no | Other object: crumpled plastic bag | Crumpled blue plastic bag at upper-left |
| v2.1 | `rec_20261201_032553/f01088_t0255.61.jpg` | 0.2617 | no | Duplicate/sub-part box on true ball | Secondary box on upper-right lobe of already-detected ball |
| v2.1 | `rec_20261201_023857/f00542_t0126.61.jpg` | 0.2611 | no | Duplicate/sub-part box on true ball | Secondary box on right crinkle of already-detected ball |
| v2.1 | `rec_20261205_221106/f00202_t0049.58.jpg` | 0.2589 | no | Other object: crumpled plastic bag | Blue cloth/polythene bag behind A4 box at left edge |
| v2.1 | `rec_20261127_191035/f00226_t0053.30.jpg` | 0.2508 | no | Floor pattern / glare | Dark grey marble floor pattern below distant ball |
| v2.2 | `rec_20261205_165114/f00672_t0155.30.jpg` | 0.8536 | yes | Other object: crumpled plastic bag | Crumpled blue polythene bag on dark floor |
| v2.2 | `rec_20261205_221106/f00679_t0468.17.jpg` | 0.7690 | yes | Other object: crumpled plastic bag | Blue plastic bag on far-left corridor edge |
| v2.2 | `rec_20261205_221106/f01064_t0560.30.jpg` | 0.7630 | yes | Other object: crumpled plastic bag | Blue plastic bag on far-left corridor edge |
| v2.2 | `rec_20261205_221106/f00992_t0542.50.jpg` | 0.7625 | yes | Other object: crumpled plastic bag | Blue plastic bag on far-left corridor edge |
| v2.2 | `rec_20261205_221106/f01259_t0606.66.jpg` | 0.7382 | yes | Other object: crumpled plastic bag | Blue plastic bag on far-left corridor edge |
| v2.2 | `rec_20261205_221106/f00802_t0497.36.jpg` | 0.7299 | yes | Other object: crumpled plastic bag | Blue plastic bag on far-left corridor edge |
| v2.2 | `rec_20261205_224539/f01194_t0993.53.jpg` | 0.5971 | yes | Other object: crumpled plastic bag | Blue plastic bag on far-left corridor edge |
| v2.2 | `rec_20261205_224539/f01134_t0977.80.jpg` | 0.5968 | yes | Other object: crumpled plastic bag | Blue plastic bag on far-left corridor edge |
| v2.2 | `rec_20261205_231502/f00131_t0032.64.jpg` | 0.4878 | no | Other object: crumpled plastic bag | Crumpled white/grey bag peeking at extreme right edge |
| v2.2 | `rec_20261205_224539/f01373_t1040.73.jpg` | 0.4585 | no | Other object: crumpled plastic bag | Blue plastic bag on far-left corridor edge |
| v2.2 | `rec_20261201_033413/f00714_t0166.80.jpg` | 0.4001 | no | Floor pattern / shadow / gripper | Wide spurious box covering marble floor and dark gripper strut |
| v2.2 | `rec_20261207_133305/f00006_t0016.25.jpg` | 0.3708 | no | ArUco marker / white card | Hallway ArUco marker on floor |
| v2.2 | `rec_20261205_224539/f01512_t1075.50.jpg` | 0.3569 | no | Other object: crumpled plastic bag | Blue plastic bag on far-left corridor edge |
| v2.2 | `rec_20261207_005802/f00174_t0041.06.jpg` | 0.3454 | no | Duplicate/sub-part box on true ball | Right peeking corner of gripper-occluded ball (IoU=0.11 < 0.3) |
| v2.2 | `rec_20261207_121406/f00826_t0334.39.jpg` | 0.2712 | no | Floor pattern / glare | Bright hallway railing glare at upper-left edge |
| v2.2 | `rec_20261206_194520/f00208_t0050.84.jpg` | 0.2641 | no | Duplicate/sub-part box on true ball | Lower edge fragment (IoU=0.29 < 0.3) of gripper-held ball |

## 8. Missed Balls Breakdown & Complete List

### 8a. Missed Balls Grouped by Cause

| Cause | v2.0@0.5 | v2.0@0.25 | v2.1@0.5 | v2.1@0.25 | v2.2@0.5 | v2.2@0.25 |
|---|---:|---:|---:|---:|---:|---:|
| Held in gripper / top-edge cropped | 24 | 24 | 23 | 23 | 23 | 23 |
| Occluded behind gripper arm | 15 | 15 | 12 | 10 | 12 | 11 |
| Far / small ball (<= ~35px) | 40 | 31 | 17 | 12 | 4 | 2 |
| Motion blur or dim lighting | 15 | 13 | 11 | 10 | 4 | 3 |
| Occluded by box or another ball | 5 | 5 | 5 | 4 | 4 | 4 |
| Close / frame-edge cropped | 4 | 3 | 5 | 3 | 1 | 1 |
| Clear unobstructed ball (easy) | 13 | 6 | 6 | 5 | 1 | 1 |

- Notice **`34` of `v2.2@0.25`'s `45` misses** (`75.6%`) occur **after the robot is already holding or right over the ball** (top-edge cropped in lifted gripper: `23`; hidden behind the black gripper servo arm: `11`)—situations where the pickup approach has already happened. For ground navigation (`<= ~35px` far balls + dim/blur + unobstructed balls), `v2.2@0.5` misses only **`9` balls total** across all `277` balls (`1` easy, `8` hard), compared to `32` for `v2.1@0.5` (`6` easy, `26` hard) and `68` for `v2.0@0.5` (`13` easy, `55` hard).

### 8b. Complete Missed Ball Listing Across All Models (`IoU >= 0.3`)

| frame | ball_id | difficulty | cause | note | missed by |
|---|---|---|---|---|---|
| `rec_20261124_234803/f00041_t0009.94.jpg` | b1 | hard | Motion blur or dim lighting | dim, close, bottom-right cropped | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261124_234803/f00063_t0015.08.jpg` | b1 | hard | Far / small ball (<= ~35px) | dim, far/small | v2.0@0.5, v2.0@0.25, v2.1@0.5 |
| `rec_20261124_234803/f00112_t0026.49.jpg` | b1 | hard | Motion blur or dim lighting | dim lighting | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261124_234803/f00418_t0098.81.jpg` | b1 | hard | Motion blur or dim lighting | dim lighting | v2.0@0.5, v2.0@0.25, v2.1@0.5 |
| `rec_20261124_234803/f00466_t0110.31.jpg` | b1 | hard | Motion blur or dim lighting | dim lighting | v2.0@0.5, v2.0@0.25 |
| `rec_20261125_000537/f00000_t0000.08.jpg` | b1 | easy | Clear unobstructed ball (easy) | clear ball | v2.0@0.5, v2.0@0.25 |
| `rec_20261125_002500/f00165_t0038.58.jpg` | b1 | hard | Motion blur or dim lighting | motion blur | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261125_002500/f00165_t0038.58.jpg` | b2 | hard | Motion blur or dim lighting | motion blur, right edge cropped | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261125_002500/f00346_t0080.98.jpg` | b1 | hard | Motion blur or dim lighting | dim, bottom-left cropped | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261125_002500/f00351_t0082.19.jpg` | b1 | hard | Motion blur or dim lighting | dim, bottom-left cropped | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261125_002500/f00439_t0102.98.jpg` | b2 | hard | Close / frame-edge cropped | right edge cropped | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261125_002500/f00577_t0135.52.jpg` | b1 | hard | Far / small ball (<= ~35px) | dim, far/small | v2.0@0.5, v2.0@0.25 |
| `rec_20261125_002500/f00577_t0135.52.jpg` | b2 | hard | Occluded by box or another ball | dim, far, partly occluded by front ball | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261127_180356/f00034_t0007.97.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small, right edge | v2.0@0.5 |
| `rec_20261127_204557/f00052_t0011.55.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5 |
| `rec_20261127_232349/f00114_t0029.61.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5 |
| `rec_20261201_020146/f00064_t0015.20.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261201_020146/f00131_t0030.16.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261201_020146/f00184_t0042.16.jpg` | b2 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261201_020146/f00290_t0066.22.jpg` | b2 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261201_020146/f00443_t0101.17.jpg` | b1 | easy | Clear unobstructed ball (easy) | clear ball | v2.1@0.5 |
| `rec_20261201_020146/f00443_t0101.17.jpg` | b2 | hard | Motion blur or dim lighting | far/motion blur | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261201_020146/f00530_t0121.05.jpg` | b2 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.1@0.5, v2.1@0.25 |
| `rec_20261201_020146/f00583_t0132.91.jpg` | b1 | hard | Motion blur or dim lighting | motion blur | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261201_020146/f00729_t0167.44.jpg` | b1 | easy | Clear unobstructed ball (easy) | clear ball | v2.0@0.5, v2.0@0.25 |
| `rec_20261201_020146/f00729_t0167.44.jpg` | b4 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25 |
| `rec_20261201_020548/f00040_t0009.12.jpg` | b1 | hard | Held in gripper / top-edge cropped | top edge held in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261201_020548/f00052_t0011.94.jpg` | b1 | hard | Held in gripper / top-edge cropped | top edge held in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261201_020548/f00151_t0035.11.jpg` | b1 | hard | Occluded behind gripper arm | partly occluded by gripper arm | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.2@0.5, v2.2@0.25 |
| `rec_20261201_020548/f00187_t0044.22.jpg` | b1 | hard | Close / frame-edge cropped | very close, blurry, bottom cropped | v2.0@0.5, v2.1@0.5, v2.1@0.25 |
| `rec_20261201_020548/f00283_t0067.56.jpg` | b2 | hard | Held in gripper / top-edge cropped | top edge held in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261201_020548/f00317_t0075.42.jpg` | b2 | hard | Occluded by box or another ball | far, partly occluded | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261201_020548/f00317_t0075.42.jpg` | b4 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25 |
| `rec_20261201_023857/f00087_t0019.69.jpg` | b4 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261201_032553/f00161_t0038.00.jpg` | b1 | hard | Held in gripper / top-edge cropped | top edge held in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261201_032553/f00256_t0060.16.jpg` | b3 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261201_032553/f00396_t0093.98.jpg` | b4 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261201_032553/f01088_t0255.61.jpg` | b1 | easy | Clear unobstructed ball (easy) | clear ball | v2.1@0.5, v2.1@0.25 |
| `rec_20261201_032553/f01168_t0274.05.jpg` | b1 | hard | Occluded behind gripper arm | partly occluded behind gripper arm | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261201_033413/f00133_t0030.62.jpg` | b4 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25 |
| `rec_20261201_033413/f00247_t0057.03.jpg` | b4 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25 |
| `rec_20261201_033413/f00393_t0091.19.jpg` | b4 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25 |
| `rec_20261201_033413/f00441_t0102.38.jpg` | b4 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25 |
| `rec_20261201_033413/f00617_t0144.36.jpg` | b4 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25 |
| `rec_20261201_033413/f00714_t0166.80.jpg` | b1 | hard | Occluded behind gripper arm | partly occluded behind arm | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261201_033413/f00714_t0166.80.jpg` | b2 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25, v2.1@0.5 |
| `rec_20261201_033413/f00882_t0205.34.jpg` | b1 | hard | Occluded behind gripper arm | partly occluded behind arm | v2.0@0.5, v2.0@0.25 |
| `rec_20261201_033413/f01014_t0235.36.jpg` | b1 | hard | Occluded behind gripper arm | partly occluded behind gripper arm | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261201_033413/f01184_t0275.25.jpg` | b1 | hard | Occluded behind gripper arm | partly occluded behind gripper arm | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261201_033413/f01305_t0304.12.jpg` | b1 | hard | Occluded behind gripper arm | partly occluded behind gripper arm | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.2@0.5, v2.2@0.25 |
| `rec_20261202_022130/f00057_t0013.30.jpg` | b1 | hard | Occluded behind gripper arm | partly occluded behind gripper arm | v2.0@0.5, v2.0@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261202_022130/f00481_t0111.12.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5 |
| `rec_20261202_022130/f01164_t0290.06.jpg` | b1 | hard | Held in gripper / top-edge cropped | top edge, motion blur in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261202_022130/f01191_t0296.45.jpg` | b1 | easy | Clear unobstructed ball (easy) | clear foreground ball | v2.1@0.5, v2.1@0.25 |
| `rec_20261202_022130/f01191_t0296.45.jpg` | b2 | hard | Occluded by box or another ball | partly occluded behind front ball | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261204_172131/f00511_t0144.77.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25 |
| `rec_20261204_172131/f00511_t0144.77.jpg` | b2 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25 |
| `rec_20261204_172131/f00599_t0166.92.jpg` | b1 | hard | Motion blur or dim lighting | far, motion blur | v2.0@0.5, v2.0@0.25 |
| `rec_20261204_172131/f00683_t0188.73.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small, near edge | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261204_172131/f00683_t0188.73.jpg` | b3 | hard | Far / small ball (<= ~35px) | very far/small | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261205_165114/f00043_t0010.84.jpg` | b1 | hard | Close / frame-edge cropped | close, bottom cropped | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261205_165114/f00106_t0026.23.jpg` | b1 | hard | Occluded behind gripper arm | partly occluded behind gripper arm | v2.0@0.5, v2.0@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261205_231502/f00177_t0045.45.jpg` | b1 | hard | Occluded by box or another ball | half hidden behind red box | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261205_231502/f00598_t0156.50.jpg` | b1 | hard | Close / frame-edge cropped | right edge near marker | v2.1@0.5 |
| `rec_20261205_231502/f00698_t0182.23.jpg` | b1 | hard | Motion blur or dim lighting | far, motion blur | v2.0@0.5, v2.0@0.25 |
| `rec_20261205_234827/f02644_t0921.03.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small near left edge | v2.0@0.5, v2.0@0.25 |
| `rec_20261206_165647/f00027_t0006.50.jpg` | b1 | hard | Occluded behind gripper arm | partly occluded behind gripper arm, bottom cropped | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261206_165647/f00196_t0046.17.jpg` | b1 | hard | Motion blur or dim lighting | very close, motion blur, bottom-left cropped | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5 |
| `rec_20261206_182605/f00235_t0055.56.jpg` | b1 | hard | Held in gripper / top-edge cropped | top edge held in gripper, blurry | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261206_183122/f00146_t0033.94.jpg` | b1 | hard | Held in gripper / top-edge cropped | top edge held in gripper, blurry | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261206_183122/f00492_t0115.03.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small | v2.1@0.5 |
| `rec_20261206_183122/f00562_t0132.55.jpg` | b1 | easy | Clear unobstructed ball (easy) | clear ball | v2.0@0.5, v2.1@0.5, v2.1@0.25 |
| `rec_20261206_185930/f00048_t0011.61.jpg` | b1 | hard | Motion blur or dim lighting | motion blur, far | v2.0@0.5 |
| `rec_20261206_185930/f00072_t0017.26.jpg` | b1 | easy | Clear unobstructed ball (easy) | clear ball | v2.0@0.5 |
| `rec_20261206_185930/f00081_t0019.48.jpg` | b1 | easy | Clear unobstructed ball (easy) | clear ball | v2.0@0.5 |
| `rec_20261206_185930/f00109_t0026.23.jpg` | b1 | easy | Clear unobstructed ball (easy) | clear ball | v2.0@0.5 |
| `rec_20261206_185930/f00157_t0037.56.jpg` | b1 | easy | Clear unobstructed ball (easy) | clear ball | v2.0@0.5 |
| `rec_20261206_190611/f00286_t0068.14.jpg` | b1 | easy | Clear unobstructed ball (easy) | clear ball | v2.0@0.5, v2.0@0.25 |
| `rec_20261206_191728/f00252_t0058.69.jpg` | b1 | hard | Occluded behind gripper arm | partly occluded behind gripper arm | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261206_191728/f00428_t0098.58.jpg` | b1 | hard | Held in gripper / top-edge cropped | held in gripper, motion blur | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261206_194329/f00137_t0031.84.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small near right edge | v2.0@0.5 |
| `rec_20261206_194329/f00156_t0036.26.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small near right edge | v2.0@0.5 |
| `rec_20261206_194329/f00188_t0043.89.jpg` | b1 | easy | Clear unobstructed ball (easy) | clear foreground ball | v2.1@0.5, v2.1@0.25 |
| `rec_20261206_194329/f00188_t0043.89.jpg` | b2 | hard | Occluded by box or another ball | partly occluded behind front ball | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.2@0.5, v2.2@0.25 |
| `rec_20261206_194520/f00208_t0050.84.jpg` | b1 | hard | Held in gripper / top-edge cropped | held in gripper, motion blur, dark | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261206_194520/f00274_t0066.34.jpg` | b1 | hard | Held in gripper / top-edge cropped | top edge held in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261206_194520/f00317_t0076.28.jpg` | b1 | hard | Held in gripper / top-edge cropped | top edge held in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261206_194520/f00342_t0082.00.jpg` | b1 | hard | Held in gripper / top-edge cropped | top edge held in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261206_194755/f00080_t0018.55.jpg` | b1 | hard | Occluded behind gripper arm | partly occluded behind gripper arm | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5 |
| `rec_20261206_194755/f00862_t0204.34.jpg` | b1 | easy | Clear unobstructed ball (easy) | clear ball | v2.0@0.5 |
| `rec_20261207_005802/f00174_t0041.06.jpg` | b1 | hard | Occluded behind gripper arm | mostly occluded behind gripper arm | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261207_005802/f00392_t0094.02.jpg` | b1 | easy | Clear unobstructed ball (easy) | clear ball | v2.0@0.5 |
| `rec_20261207_005802/f00628_t0148.08.jpg` | b1 | easy | Clear unobstructed ball (easy) | clear ball | v2.0@0.5, v2.0@0.25 |
| `rec_20261207_010128/f00520_t0123.53.jpg` | b1 | hard | Motion blur or dim lighting | right edge dim | v2.0@0.5, v2.1@0.5, v2.1@0.25 |
| `rec_20261207_010128/f00520_t0123.53.jpg` | b2 | hard | Far / small ball (<= ~35px) | far/small in front of ArUco marker | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.2@0.5, v2.2@0.25 |
| `rec_20261207_010128/f01007_t0237.47.jpg` | b1 | hard | Close / frame-edge cropped | close, bottom cropped | v2.1@0.5 |
| `rec_20261207_010128/f01488_t0348.47.jpg` | b1 | hard | Occluded behind gripper arm | partly occluded behind gripper arm | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261207_010128/f02137_t0500.06.jpg` | b1 | hard | Close / frame-edge cropped | left edge cropped | v2.0@0.5, v2.0@0.25 |
| `rec_20261207_120448/f00167_t0052.01.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25 |
| `rec_20261207_120448/f00167_t0052.01.jpg` | b2 | hard | Held in gripper / top-edge cropped | top edge held in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261207_120448/f00305_t0093.44.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small, near left edge | v2.0@0.5, v2.0@0.25 |
| `rec_20261207_120448/f00305_t0093.44.jpg` | b2 | hard | Held in gripper / top-edge cropped | top edge held in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261207_120448/f00343_t0220.78.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5 |
| `rec_20261207_120448/f00343_t0220.78.jpg` | b2 | hard | Held in gripper / top-edge cropped | top edge held in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261207_120448/f00459_t0254.89.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25 |
| `rec_20261207_120448/f00459_t0254.89.jpg` | b2 | hard | Held in gripper / top-edge cropped | top edge held in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261207_120448/f00508_t0265.98.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5 |
| `rec_20261207_120448/f00508_t0265.98.jpg` | b2 | hard | Held in gripper / top-edge cropped | top edge held in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261207_120448/f00570_t0283.06.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261207_120448/f00570_t0283.06.jpg` | b2 | hard | Held in gripper / top-edge cropped | top edge held in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261207_121112/f00165_t0045.67.jpg` | b1 | hard | Held in gripper / top-edge cropped | top edge held in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261207_121112/f00207_t0055.77.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small, right edge | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25 |
| `rec_20261207_121112/f00207_t0055.77.jpg` | b2 | hard | Held in gripper / top-edge cropped | top edge held in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261207_121112/f00274_t0083.09.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small | v2.1@0.5 |
| `rec_20261207_121112/f00274_t0083.09.jpg` | b2 | hard | Held in gripper / top-edge cropped | top edge held in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261207_121112/f00329_t0103.69.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25 |
| `rec_20261207_121112/f00329_t0103.69.jpg` | b2 | hard | Held in gripper / top-edge cropped | top edge held in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261207_121406/f00206_t0079.52.jpg` | b1 | hard | Held in gripper / top-edge cropped | top edge held in gripper | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261207_121406/f00457_t0186.98.jpg` | b1 | hard | Occluded behind gripper arm | heavily occluded behind gripper arm | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |
| `rec_20261207_121406/f00562_t0226.16.jpg` | b1 | hard | Held in gripper / top-edge cropped | held in gripper at top edge | v2.0@0.5, v2.0@0.25 |
| `rec_20261207_121406/f00616_t0248.75.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25 |
| `rec_20261207_121406/f00826_t0334.39.jpg` | b1 | easy | Clear unobstructed ball (easy) | clear ball | v2.0@0.5, v2.0@0.25 |
| `rec_20261207_121406/f01145_t0464.70.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small | v2.2@0.5 |
| `rec_20261207_133305/f00044_t0041.77.jpg` | b1 | hard | Far / small ball (<= ~35px) | far/small | v2.0@0.5, v2.0@0.25, v2.2@0.5 |
| `rec_20261207_133305/f00088_t0063.91.jpg` | b1 | easy | Clear unobstructed ball (easy) | clear ball | v2.0@0.5, v2.0@0.25, v2.1@0.5, v2.1@0.25, v2.2@0.5, v2.2@0.25 |

## 9. Deliverables Written Under `results/`
- [`results/fair400_exclusions.txt`](./fair400_exclusions.txt) — Step 1 exclusion counts (`843` excluded frames + audit of other dataset folders)
- [`results/fair400_frames.txt`](./fair400_frames.txt) — 400 stratified test frame paths (`seed=42`)
- [`results/fair400_truth.csv`](./fair400_truth.csv) — Blind visually verified bounding boxes (`277` balls across `214` positive frames, `186` ball-free frames)
- [`results/fair400_unsure.csv`](./fair400_unsure.csv) — `9` ambiguous objects excluded from TP/FP
- [`results/fair400_detections.csv`](./fair400_detections.csv) — Raw per-frame `BallDetector` predictions for all 3 models at `conf=0.5` and `0.25`
- [`results/fair400_report.md`](./fair400_report.md) — This full report
