# Embedded AI Paperball Collector

*(formerly "Autonomous Litter Collector" / LitterVision)*

An AI-based embedded robot that finds **crumpled paper balls on the floor**: a YOLO11n detector runs on a phone or in a browser, and the robot hardware
is an ESP32-CAM / ESP32 Wi-Fi camera bridge, an ESP32-S3 car with a servo arm, PC tools and an Android app. The detector is trained and evaluated in
this repository; litter in general is the longer-term goal.

## Try the paper-ball detector in your browser

**https://m-hasaam.github.io/Embedded-AI-Paperball-Collector/paperball-test/**

Open it on a phone (Safari or Chrome), tap *Start camera* and point it at a paper ball, then at things that are not paper balls
(other balls, socks, bags, white walls). The model runs **inside your browser, on your device**; nothing is uploaded. "Pick photo"
tests a single picture and the slider shows weaker detections. It lets you switch between v2.1, v2.2 and v2.0. Source: [Web_Demo/](Web_Demo/).

## Paper-ball detector: results

**Current model: v2.1** ([release](https://github.com/M-Hasaam/Embedded-AI-Paperball-Collector/releases/tag/v2.1), `roboflow-paperball.pt` / `.onnx`).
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

![test2 predictions](Training/paper_ball_detector/results/v2.1/test2.png)
![test1 predictions](Training/paper_ball_detector/results/v2.1/test1.png)
![lowcam_front predictions](Training/paper_ball_detector/results/v2.1/lowcam_front.png)

**Limitations.** The test sets are small, so the scores cannot separate close models; the real-world result comes from a few phone pictures, not a test set;
v2.1's box-tightness scores (mAP50-95) on test2 and lowcam_front are lower than v2.0's; agilex_desk labels are automatic.
Collecting real-camera pictures on several floors, including ones without a paper ball, is the next step. Scores, sheets and the per-epoch log are in
`Training/paper_ball_detector/results/v2.1/`.

**Earlier versions**
* **v2.0** ([release](https://github.com/M-Hasaam/Embedded-AI-Paperball-Collector/releases/tag/v2.0)): same data without the 120 synthetic pictures (697 training pictures, 80 epochs).
  Tighter boxes on the formal tests (test2 mAP50-95 0.855) and 1 false picture out of 48, but it missed every ball in the real-world test, so it is **superseded by v2.1**
  (`results/v2.0/`). Selectable in the browser test page.
* **v2.2** (`roboflow-paperball-v2.2.pt` / `.onnx`, not the current model): v2.1's data plus 87 hand-checked pictures from the car's own camera
  (`dataset/*/recording_1`, one marble floor). Better than v2.1 on valid, test1, test2 and lowcam_front, worse on agilex_desk
  (an extra box on a white object) and on test2 recall; `results/v2.2/`. Selectable in the browser test page only, until it is tested on the
  floor of the demo.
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
| Try the model in the browser | replace the `.onnx` in `Web_Demo/` with the new export, push |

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
Web_Demo/              the browser test page (published with GitHub Pages)
docs/
  MeArm-with-MG996R/   robot-arm drawings and datasheets
```

## Android app

The Android app (Kotlin, Compose, CameraX, LiteRT; runs the model on the phone) now lives on the **`mobile-app`** branch, in its
`Mobile_app/` folder, and is no longer part of `master`. Check that branch out and open the folder in Android Studio.
`export_model.py --install` and `camera_yolo.py` still point at `Mobile_app/app/src/main/assets/` and only work with that branch checked out.

## Licences

Code in this repository: see the repository owner. Models fine-tuned from Ultralytics YOLO11 are **AGPL-3.0**. Data: Roboflow Universe
sets are CC BY 4.0 (credit the authors if you share the data or models), Open Images pictures CC BY 2.0, Sports-Balls CC0,
agilex_gather_paper_ball Apache-2.0. Per-source notes are in `Training/paper_ball_detector/dataset/SOURCES/`.
