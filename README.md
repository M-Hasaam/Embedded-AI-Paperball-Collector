# Embedded AI Paperball Collector

*(formerly "Autonomous Litter Collector" / LitterVision)*

An embedded robot that **finds crumpled paper balls on the floor, drives to them, picks them up with a servo arm and brings them back**.
A YOLO11n detector looks through the robot's Wi-Fi camera, a PC dashboard turns what it sees into distances and drive commands, and an
ESP32-S3 car with a 4-servo arm does the picking. The detector is trained and evaluated in this repository, and also runs in a browser and on
an Android phone. Litter in general is the longer-term goal.

**Try it:** [project site](https://m-hasaam.github.io/Embedded-AI-Paperball-Collector/) · [paper-ball detector in your browser](https://m-hasaam.github.io/Embedded-AI-Paperball-Collector/paperball-test/) ·
[demo video](https://m-hasaam.github.io/Embedded-AI-Paperball-Collector/demo/) ·
[obstacle finder](https://m-hasaam.github.io/Embedded-AI-Paperball-Collector/paperball-test/arena.html)

<p align="center">
  <img src="docs/images/robot-labeled.jpg" alt="The Paperball Collector robot with every part labelled">
</p>

## See it work

<p align="center">
  <a href="https://m-hasaam.github.io/Embedded-AI-Paperball-Collector/demo/"><img src="docs/images/demo.gif" alt="Demo: the robot drives to a paper ball, picks it up and carries it to the drop point (4x speed)"></a>
</p>

<p align="center"><em>The robot drives to a paper ball, picks it up and carries it to the drop point (shown at 4x speed).</em></p>

<p align="center">
  <a href="https://m-hasaam.github.io/Embedded-AI-Paperball-Collector/demo/"><b>&#9654; Watch the full demo video in high resolution (7 min)</b></a><br>
  <sub>or open the <a href="https://github.com/M-Hasaam/Embedded-AI-Paperball-Collector/blob/master/docs/videos/final/paperball-collector-demo.mp4">video file on GitHub</a> (720 x 1280, 28 MB)</sub>
</p>

## Contents

[See it work](#see-it-work) · [The robot](#the-robot) · [How it works](#how-it-works) · [Gallery](#gallery) · [What the camera sees](#what-the-camera-sees) · [Arm upgrade: MG996R servos](#arm-upgrade-mg996r-servos) ·
[Gripper upgrade: longer jaws, higher ratio](#gripper-upgrade-longer-jaws-higher-ratio) · [Obstacle detection and the arena graph](#obstacle-detection-and-the-arena-graph) · [What the software does](#what-the-software-does) ·
[Quick start](#quick-start) · [Paper-ball detector: results](#paper-ball-detector-results) · [Dataset](#dataset-trainingpaper_ball_detectordataset) ·
[Train, evaluate, export](#train-evaluate-export) · [Repository layout](#repository-layout) · [Licences](#licences)

## The robot

| Part | What it does |
|---|---|
| **ESP32-S3** core controller | Runs the car: Bluetooth LE link to the dashboard, wheels, 4 arm servos, sensors (`Embedded/esp32-s3/AI_Car/`) |
| **ESP-CAM** module | Wi-Fi camera bridge; its pictures go to the PC where the YOLO11n model finds the ball (`Embedded/esp32/WifiBridge/`) |
| 4WD chassis + **L298N** motor driver | Drives the car |
| **Optical wheel encoders** | Count wheel turns, so drives and turns are measured by the car itself |
| **MPU-6050** gyro / accelerometer | Heading for turns and a tilt reading |
| **HC-SR04** ultrasonic sensor | Distance to obstacles in front |
| **VL53L0X** laser time-of-flight sensor | On the gripper: tells whether a ball is between the claws |
| **Robotic arm** with **MG996R** servos | Reaches the floor and lifts the ball ([arm upgrade](#arm-upgrade-mg996r-servos)) |
| **MG90** micro servo + serrated claws | The gripper ([gripper upgrade](#gripper-upgrade-longer-jaws-higher-ratio)) |
| Dual 2S lithium battery packs | Power for the car and the servos |

## How it works

<p align="center">
  <img src="docs/images/system-diagram.png" alt="System diagram: the camera streams frames over Wi-Fi to the PC dashboard, which commands the ESP32-S3 car over Bluetooth LE">
</p>

## Gallery

<p align="center">
  <img src="docs/images/robot-with-shell.jpg" alt="The finished robot in its paper shell: side, front and rear views">
</p>

<p align="center">
  <img src="docs/images/robot-chassis.jpg" alt="The bare chassis without the shell: front, both sides and the top view">
</p>

## What the camera sees

The model runs on every camera frame. For each paper ball it draws a box and reports a **confidence** and a **floor distance**, worked out from
where the bottom of the box meets the floor in the picture (calibrated against measured distances, `Dashboard/calibration/ball_calibration.json`).
The coloured lines are the calibrated distances (60, 40, 30 and 20 cm) and the dashed line in the middle is the **centre / grab line**: the car
turns until the ball is on it and drives until the ball reaches the grab distance, then the pick-up move runs.

<p align="center">
  <img src="docs/images/esp-cam-distance-view.jpg" alt="The ESP-CAM's view: a paper ball detected at 92 % and 22.9 cm, with distance lines and the centre line">
</p>

## Arm upgrade: MG996R servos

> **Download the laser-cut arm:** the finished **MeArm V2.0 for MG996R** (3 mm acrylic, one 300 x 200 mm sheet, cut files, STL gripper parts and build notes) is on the
> [**MeArm V2.0 release page**](https://github.com/M-Hasaam/Embedded-AI-Paperball-Collector/releases/tag/mearm-v2.0-mg996r). It is based on the MeArm by Phenoptix (MeArm.io) and shared under CC BY-SA 4.0.

<p align="center">
  <a href="https://github.com/M-Hasaam/Embedded-AI-Paperball-Collector/releases/tag/mearm-v2.0-mg996r">
    <img src="docs/MeArm/V2.0-Upgraded/MeArmV2.0-numbered.png" alt="The MeArm V2.0 laser-cut sheet for MG996R servos, with part numbers" width="760">
  </a>
</p>

The arm started as a MeArm built for small MG90-size servos. Its joints are now driven by **MG996R** servos, which are much stronger but
bigger, so the laser-cut plates were redrawn for them (`docs/MeArm/V2.0-Upgraded/MG996R/`):

| | MG90 (before) | MG996R (after) |
|---|---|---|
| Servo body | 22.5 x 12.0 mm | 40.9 x 20.0 mm |
| Opening in side plates 12 and 4 | 23.0 x 12.4 mm | **41.4 x 20.4 mm** (same clearance as before) |
| Plate 12 | 60.0 x 52.7 mm | 63.5 x 54.7 mm |
| Gear height above the base slots | 23.8 mm | 25.8 mm (part 8's pivot hole raised 2 mm to match) |
| Plates needed apart | | 53.2 mm (the bodies reach 5.6 mm deeper on each side) |

The arm geometry is unchanged: the gear centre to the linkage pivot is still 36.15 x 16.90 mm. Part 4 is turned base-down, and parts 8 and 20 gained
washers. The screw spacing (49.5 x 10 mm) is taken from the datasheet, so check it with calipers before cutting. Files: `MeArm-MG996R-parts-12-and-4.dxf` (only the changed plates) in `docs/MeArm/V2.0-Upgraded/MG996R/`, full V2.0 sheet in [`docs/MeArm/V2.0-Upgraded/`](docs/MeArm/README.md), datasheets in `docs/servos/`.

<p align="center">
  <img src="docs/MeArm/V2.0-Upgraded/MG996R/MeArm-MG996R-before-after.png" alt="MeArm side plates 12 and 4 and part 8, redrawn for MG996R servos: before (MG90) and after">
</p>

The [full drawing](docs/MeArm/V2.0-Upgraded/MG996R/MeArmV1.0-MG996R-preview.png) also has the servo datasheet sizes and the measured checks.

**Files to cut:** [`docs/MeArm/V2.0-Upgraded/`](docs/MeArm/README.md) (`MeArmV2.0.dxf`) has the updated MeArm V2.0 sheet combining the MG996R plates, the 2.5:1 gripper gears, and both the small and long 4 to 8 cm jaws. The cut file has no part numbers (they used to be cut into the parts); a numbered picture (`MeArmV2.0-numbered.png`) is next to it.

## Gripper upgrade: longer jaws, higher ratio

The first gripper had **short jaws and a low gear ratio**: the claws reached only 37 mm from their pivots, so a 6 to 8 cm paper ball was just
pushed away, and the servo moved the jaws through a small angle with little force. Two changes fixed that. Both were designed and checked in
Blender (`docs/MeArm/V2.0-Upgraded/gripper/gears/`, `docs/MeArm/V2.0-Upgraded/gripper/jaws/`):

<p align="center">
  <img src="docs/MeArm/V2.0-Upgraded/gripper/jaws/gripper_upgrade.gif" alt="Animation: the original gripper cannot reach a 6 cm ball, the upgraded gripper holds it">
</p>

In the animation the original jaws only reach the near edge of the ball and push it away as they close (the ball is put back before the loop restarts); the new jaws reach round it and hold it.

| | Before | After |
|---|---|---|
| Gears | original pair, jaws turn about 0.8 degrees per servo degree (about 1.25:1) | **10-tooth servo gear + 25-tooth jaw gear, 2.5:1**: the jaws' whole travel uses the servo's full 0 to 180 degrees, with about **twice the force** |
| Jaw reach (tips from the pivots) | 37 mm | **60 mm** (the `4to8cm` pair) |
| Jaw shape | short | long and shallow, **saw teeth** on the inner face (1.3 mm deep, steep side facing back so the ball cannot slide out) |
| Balls | only just holds 4 cm, too short for 6 and 8 cm | **holds 4 to 8 cm** |
| Servo | MG90 | MG90 (unchanged) |

**The closing angle must match the ball.** Open to servo 40 to 60, then close to:

| Ball | 4 cm | 5 cm | 6 cm | 7 cm | 8 cm |
|---|---|---|---|---|---|
| Close to (servo angle) | 154 | 140 | 128 | 118 | 110 |

Closing further than the ball allows would stall and damage the servo, so close slowly (about 100 degrees per second); the firmware's overload guard backs off
if the jaws stop. Parts are laser-cut or 3D-printed from `docs/MeArm/V2.0-Upgraded/gripper/jaws/files/` and `docs/MeArm/V2.0-Upgraded/gripper/gears/files/`. The fit tests, load figures and fitting steps
are in [docs/MeArm/V2.0-Upgraded/gripper/jaws](docs/MeArm/V2.0-Upgraded/gripper/jaws/README.md) and [docs/MeArm/V2.0-Upgraded/gripper/gears](docs/MeArm/V2.0-Upgraded/gripper/gears/README.md). The grip figures come from the
Blender model (rigid balls, a level gripper), so real paper balls on the car are the final test. Open
`docs/MeArm/V2.0-Upgraded/gripper/jaws/gripper_jaws_4to8cm.blend` to drag the jaws open and closed on 4, 6 and 8 cm balls yourself.

<p align="center">
  <img src="docs/MeArm/V2.0-Upgraded/gripper/jaws/sizes_4to8cm.png" alt="The 4 to 8 cm jaws (top) and the original jaws (bottom) on 4, 6 and 8 cm balls">
</p>

## Obstacle detection and the arena graph

The robot works inside an arena: a rectangle marked on the floor with tape, with obstacles on it. The obstacle finder is **not a neural network**.
It is classical computer vision (OpenCV, `Dashboard/helpers/arena.py`, `arena_obstacles.py`, `arena_graph.py`) that compares two photos of the same floor:

1. **Photo of the empty floor** and **photo with the obstacles**, each taken with all 4 tape corners in view.
2. **Find the corners** (black or coloured tape, ArUco markers, or corners clicked by hand) and **flatten each photo into a top view** (3 pixels per cm), so
   the two photos need not be taken from exactly the same spot.
3. **Compare the two top views.** Pixels that changed are obstacles. Glare from ceiling lights that only moves between the photos is ignored, thin
   differences from tile joints that did not line up are dropped, and white obstacles are told apart from glare by their crisp outline. Each obstacle gets a rectangle,
   its centre and its size in cm (here: 56 x 39, 51 x 41 and 21 x 15 cm).
4. **Build a graph over the floor** (`arena_graph.py`): nodes every 20 cm (adjustable), kept only where the car's 35 x 16 cm body fits with 3 cm to spare, joined to
   their neighbours in 8 or 4 directions. Each node also says whether the car may **turn** there. The car's routes, detours and the "pick a ball from the other side" move run over this graph.

<p align="center">
  <img src="docs/images/arena-obstacle-graph.jpg" alt="From two photos to the graph: the empty floor, the floor with obstacles, the flattened top views compared, and the graph of where the car fits">
</p>

The picture above is made by the program itself from the demo photos (`Web_Pages/Web_Demo/assets/arena-empty.jpg` and `arena-obstacles.jpg`, a 180 x 300 cm area; people were
edited out of the photos). Here it found 3 obstacles and a graph of 83 nodes and 212 edges (71 nodes where the car can turn); 29 places were left out because the car does not fit. Reproduce it with:

```bash
python Dashboard/arena_extract.py Web_Pages/Web_Demo/assets/arena-obstacles.jpg --empty Web_Pages/Web_Demo/assets/arena-empty.jpg
```

You can also try it with your own photos in the browser: the [obstacle finder](https://m-hasaam.github.io/Embedded-AI-Paperball-Collector/paperball-test/arena.html)
runs the same code in the page with Pyodide, and nothing leaves your device. A top view is only true at floor level, so something tall is drawn stretched away from
the camera and its rectangle reaches further than the floor it stands on.

## What the software does

**Collect** is the main program: press one button and the robot searches for paper balls, drives to each one, picks it up and carries it to a drop point.

* **Sees and measures.** The YOLO11n model runs on the camera frames; each box gives a left/right offset and a floor distance
  (`helpers/ball_detector.py`, `ball_distance.py`).
* **Approaches and picks.** The car turns to centre the ball, drives in short hops until it is at the grab spot, then replays a recorded pick-up move
  (`ball_approach.py`, `grab_spot.py`). The gripper sensor confirms the pick.
* **Brings the ball back.** It drives to the drop point (or the start), turns, and releases (`ball_delivery.py`).
* **Records moves.** The *Moves* window records arm and car steps (arm angles, straight drives, turns, waits), replays them and saves them as JSON (`Dashboard/moves/`).
* **Knows its arena.** The arena is a rectangle marked with coloured tape. From two photos (empty and with obstacles) the program finds the corners and the
  obstacles and builds a graph over the floor where the car fits; routes, detours around obstacles, and picking a ball from another side
  when it sits beside one all run over that graph. Wall **ArUco markers** and a drop point help the car find its position. It remembers which floor it
  has already searched and which search points it skipped (`arena*.py`, `search_memory.py`, `wall_markers.py`).
* **Edits the arena in a browser.** The [obstacle finder](https://m-hasaam.github.io/Embedded-AI-Paperball-Collector/paperball-test/arena.html) runs the same
  code in the page (no picture leaves the device) and lets you add, remove, grow and redraw obstacle boxes.
* **Calibrates itself.** Camera distances, wheel sizes, car speed and the grab spot are measured with built-in routines and kept as JSON in
  `Dashboard/calibration/`.
* **Protects the hardware.** Per-servo angle limits, an elbow limit that depends on the shoulder angle, a servo overload guard, a distance alarm,
  and filters for encoder noise and sensor dropouts in the firmware.
* **Runs without the robot.** `python Dashboard/dashboard.py --sim` puts a pretend car and camera in place of Bluetooth and the Wi-Fi camera.
* **Tested.** Over 1,100 automatic tests (`python -m unittest discover -s Dashboard/tests`), run on every push by GitHub Actions.

## Quick start

```bash
pip install -r Dashboard/requirements.txt
python Dashboard/dashboard.py          # the real car and camera
python Dashboard/dashboard.py --sim    # a simulated car and camera, no hardware needed
```

The dashboard connects to the car over Bluetooth LE and to the camera bridge over Wi-Fi. Wiring is in `Embedded/esp32/WifiBridge/WIRING.md`, and the
calibration files are explained in `Dashboard/calibration/README.md`.

## Paper-ball detector in your browser

**https://m-hasaam.github.io/Embedded-AI-Paperball-Collector/paperball-test/**

Open it on a phone (Safari or Chrome), tap *Start camera* and point it at a paper ball, then at things that are not paper balls
(other balls, socks, bags, white walls). The model runs **inside your browser, on your device**; nothing is uploaded. "Pick photo"
tests a single picture and the slider shows weaker detections. It lets you switch between v2.2, v2.1 and v2.0. Source: [Web_Pages/Web_Demo/](Web_Pages/Web_Demo/).

## Paper-ball detector: results

**Current model: v2.2** ([release](https://github.com/M-Hasaam/Embedded-AI-Paperball-Collector/releases/tag/v2.2), `roboflow-paperball-v2.2.pt` / `.onnx`), used by the dashboard at confidence 0.5.

**Test on the car's own camera (400 frames).** The three models were run on 400 frames of the ESP32-CAM recordings (277 balls, 186 frames without a ball; the balls were marked by looking at each frame, and no second person has checked them yet, so a few may be wrong). The 87 pictures
v2.2 trained on and every frame within 5 frame numbers of them were left out. v2.2 is best, and its confidence interval does not overlap the others:

| Model | conf | Precision | Recall | F1 (95% interval) | False boxes |
|---|---|---|---|---|---|
| **v2.2** | 0.5 | 0.966 | 0.823 | **0.889** (0.854 to 0.916) | 8 |
| v2.1 | 0.25 | 0.868 | 0.758 | 0.809 (0.769 to 0.845) | 32 |
| v2.0 | 0.25 | 0.989 | 0.650 | 0.784 (0.739 to 0.824) | 2 |

All three need about 35 ms per frame. Known weaknesses of v2.2: it draws a box on a crumpled blue plastic bag at dark corridor edges (all 8 of its false boxes), and it misses
most balls held at the top of the picture inside the gripper. The test frames come from the same recording sessions v2.2 trained on, not from a new room. The report, the truth list (made by looking at the frames) and the list of left-out frames are in
`Training/paper_ball_detector/results/v2.2/` (`fair400_*`).

**The v2.1 results below** ([release](https://github.com/M-Hasaam/Embedded-AI-Paperball-Collector/releases/tag/v2.1), `roboflow-paperball.pt` / `.onnx`)
YOLO11n fine-tuned on 817 training pictures: the cleaned Roboflow set, 271 pictures **without** paper balls, low-angle floor frames, real desk frames
and 120 synthetic "paper ball pasted onto other-ball backgrounds" pictures (see the dataset below). Early stopping ended training at epoch 64
(best epoch 34). Scores on pictures the model never trained on:

| Set | Pictures | Precision | Recall | mAP50 | mAP50-95 |
|---|---|---|---|---|---|
| valid | 124 | 0.988 | 0.996 | 0.995 | 0.750 |
| test1 (same kind as the training data) | 25 | 0.966 | 1.000 | 0.995 | 0.814 |
| test2 (real ESP32-CAM, hand-labelled) | 23 | 0.956 | 0.956 | 0.983 | 0.731 |
| lowcam_front (low-angle floor camera) | 29 | 1.000 | 0.964 | 0.965 | 0.756 |
| agilex_desk (desk frames, automatic labels) | 11 | 0.995 | 1.000 | 0.995 | 0.752 |

**False detections.** On 48 held-out pictures with no paper ball (balls, round food, bags, floors, walls) at confidence 0.25: **v1 gave false boxes on 38 of 48,
v2.1 on 2 of 48** (0 at confidence 0.5).

**Real-world test.** The formal test sets look like the training data and are almost saturated, so they hide how a model behaves on a floor it has not seen.
In a phone test with three paper balls on a floor the models had not seen: v2.1 found all three (0.85, 0.81, 0.78), v1 found all three but also drew boxes on the
floor pattern, and v2.0 found none. In the browser test page on the phone, v2.1 also found all three balls on two different floors, with no false boxes.

Predictions (green = label, red = model):

<p align="center">
  <img src="Training/paper_ball_detector/results/v2.1/test2.png" alt="test2 predictions">
</p>
<p align="center">
  <img src="Training/paper_ball_detector/results/v2.1/test1.png" alt="test1 predictions">
</p>
<p align="center">
  <img src="Training/paper_ball_detector/results/v2.1/lowcam_front.png" alt="lowcam_front predictions">
</p>

**Limitations.** The test sets are small, so the scores cannot separate close models; the real-world result comes from a few phone pictures, not a test set;
v2.1's box-tightness scores (mAP50-95) on test2 and lowcam_front are lower than v2.0's; agilex_desk labels are automatic.
Collecting real-camera pictures on several floors, including ones without a paper ball, is the next step. Scores, sheets and the per-epoch log are in
`Training/paper_ball_detector/results/v2.1/`.

**Earlier versions**
* **v2.0** ([release](https://github.com/M-Hasaam/Embedded-AI-Paperball-Collector/releases/tag/v2.0)): same data without the 120 synthetic pictures (697 training pictures, 80 epochs).
  Tighter boxes on the formal tests (test2 mAP50-95 0.855) and 1 false picture out of 48, but it missed every ball in the real-world test, so it is **superseded by v2.1**
  (`results/v2.0/`). Selectable in the browser test page.
* **v2.2** (`roboflow-paperball-v2.2.pt` / `.onnx`, now the current model, see above): v2.1's data plus 87 hand-checked pictures from the car's own camera
  (`dataset/*/recording_1`, one marble floor). Better than v2.1 on valid, test1, test2 and lowcam_front, worse on agilex_desk
  (an extra box on a white object) and on test2 recall; `results/v2.2/`. It is the model the dashboard uses, because it won the test on the car's own camera below.
* **v1.0** ([release](https://github.com/M-Hasaam/Embedded-AI-Paperball-Collector/releases/tag/v1.0)): the Roboflow set only (248 train / 30 valid),
  mAP50 0.995 valid / 0.939 test1 / 0.915 test2 on the original, uncorrected test sets (`results/v1/`). It boxed other white or bright surfaces.

## Dataset (`Training/paper_ball_detector/dataset/`)

Layout: `dataset/{train,valid,test}/<source>/{images,labels}`, YOLO format, one class (`paper`). `data.yaml` lists the real data,
`data_with_confusion.yaml` adds the synthetic pictures to training only. Licences and notes: `dataset/SOURCES/`.

| Source | train | valid | test | What it is |
|---|---|---|---|---|
| `normal` / `test1` | 248 | 30 | 25 | cleaned Roboflow "paper" set (internet and phone photos), CC BY 4.0 |
| `negative` | 271 | 48 | - | pictures **without** paper balls (empty labels): balls, round food, bags, floors, walls...; Open Images (CC BY 2.0) and Hugging Face Sports-Balls (CC0) |
| `lowcam_front` | 140 | 30 | 29 | low-angle floor frames, Roboflow project paper-ball-detection, CC BY 4.0, split in blocks of consecutive frames |
| `agilex_desk` | 38 | 16 | 11 | real desk frames from the robot dataset agilex_gather_paper_ball (Apache-2.0); **automatic labels** (background subtraction), split by episode |
| `confusion` | 120 | 24 | - | **synthetic**: real paper balls pasted onto other-ball backgrounds; training only, never test data |
| `test2` | - | - | 23 | real ESP32-CAM pictures, labelled by hand; the main score for the real camera |

Test sets are never used for training. A zip of the whole folder (`dataset.zip`, for the Colab notebook) is built locally and not committed.

## Train, evaluate, export

All in `Training/paper_ball_detector/`:

| Task | How |
|---|---|
| Train on Colab (GPU) | `train_paperball_colab.ipynb`; upload `dataset.zip`; set `USE_CONFUSION` to `False` or `True` |
| Train locally | `python train_roboflow.py [--epochs 25] [--device cpu]` (needs ultralytics, torch, onnx) |
| Score a model | `python evaluate_on_camera.py --set all` (test1, test2, lowcam_front, agilex_desk) |
| Put a model in the Android app | `python export_model.py --weights roboflow-paperball.pt --install` |
| Rebuild data | `fetch_negatives.py`, `fetch_hf_balls.py`, `make_confusion.py`, `import_agilex.py` |
| Try the model in the browser | replace the `.onnx` in `Web_Pages/Web_Demo/` with the new export, push |

## Repository layout

```
Embedded/              firmware
  esp32/WifiBridge/    ESP32 camera bridge firmware + PC viewers (camera_yolo, camera_distance, camera_serial)
  esp32-s3/AI_Car/     ESP32-S3 car (BLE, 4 servos): AI_Car.ino and control_car.py
  Other/               older Arduino sketches and the ESP32-CAM web server
Dashboard/             the PC program (python Dashboard/dashboard.py)
  dashboard.py         PC dashboard: camera (ESP32 Wi-Fi bridge) + car (ESP32-S3 over Bluetooth LE)
  helpers/             the modules dashboard.py imports: moves.py (record and replay arm and car steps), ball_detector.py
                       (the trained paper-ball model on the camera picture), paths.py (where everything lives); Collect (drive
                       to a ball, pick it up, bring it back to the start and release it): ball_distance.py, grab_spot.py,
                       ball_approach.py, ball_delivery.py
  data/                what the dashboard writes (the car's address, the servo memory, the logs, data/recordings/ = the Record
                       button's camera frames); not kept in git
  calibration/         every calibration as JSON, kept in git: the camera distances, the grab spot, the floor level, the path
                       settings, the car's size and speed, ... (see its README)
  moves/               recorded arm and car moves (JSON), made in the dashboard's Moves window
  tests/               the automatic tests (python -m unittest discover -s Dashboard/tests)
Training/
  paper_ball_detector/ dataset, trainer, Colab notebook, evaluation, export, results, trained model
Web_Pages/             the pages published with GitHub Pages
  Landing_Page/        project landing page at the site root
  Web_Demo/            browser paper-ball detector and obstacle finder (/paperball-test/)
  Demo_Page/           full demo video page (/demo/)
docs/
  images/              the labelled robot photo, the gallery, the camera view and the arena figure used in this README
  MeArm/               the robot arm: V1.0-Original/ (MeArm V1.0), V2.0-Upgraded/ (full sheet, MG996R/ plates,
                       and gripper/: jaws/, gears/, original/, cut-sheet/, other-jaws-unused/)
  servos/              MG90 and MG996R datasheets
  superpowers/         design notes and plans for each feature
```

## Android app

The Android app (Kotlin, Compose, CameraX, LiteRT; runs the model on the phone) now lives on the **`mobile-app`** branch, in its
`Mobile_app/` folder, and is no longer part of `master`. Check that branch out and open the folder in Android Studio.
`export_model.py --install` and `camera_yolo.py` still point at `Mobile_app/app/src/main/assets/` and only work with that branch checked out.

## Licences

Code in this repository: see the repository owner. Models fine-tuned from Ultralytics YOLO11 are **AGPL-3.0**. Data: Roboflow Universe
sets are CC BY 4.0 (credit the authors if you share the data or models), Open Images pictures CC BY 2.0, Sports-Balls CC0,
agilex_gather_paper_ball Apache-2.0. Per-source notes are in `Training/paper_ball_detector/dataset/SOURCES/`.
