"""The simulation's camera and ball detector: they stand where CameraWorker and DetectorWorker stand, and say where the balls of
the pretend world would appear in the picture. No model runs: the boxes come straight from where the balls are. They work when
asked (no threads of their own), on the clock the dashboard uses."""
import math
import random
import threading
import time

import cv2
import numpy as np

from helpers.ball_detector import Detection, DetectionResult, DetectorWorker
from helpers.goal_area import forward

WIDTH, HEIGHT = 640, 480
HORIZON_FRAC, BELOW_CM = 0.25, 7.7           # a ball `ahead` cm away stands 7.7 / ahead of the picture below the floor's far edge
SIDE_PX_CM = 3500.0                          # and its box is this many pixels / ahead on a side
NEAREST_CM = 6.0
MISSED = 0.05                                # an imperfect camera misses a ball in one result out of twenty
FRAME_S, RESULT_S = 0.1, 0.2


def _places(world):
    """(ahead cm, x across the picture, bottom down the picture) of every ball in view, farthest first."""
    fov, reach = world.dims.fov, world.dims.camera_range
    focal = 0.5 / math.tan(math.radians(fov) / 2.0)
    fx, fy = forward(world.h)
    lx, ly = forward(world.h + 90.0)
    cx, cy = world.ahead(world.dims.camera)
    out = []
    for bx, by in list(world.balls):
        ahead = (bx - cx) * fx + (by - cy) * fy
        if ahead < NEAREST_CM or math.hypot(bx - cx, by - cy) > reach:
            continue
        across = 0.5 - focal * ((bx - cx) * lx + (by - cy) * ly) / ahead
        if 0.0 <= across <= 1.0:
            out.append((ahead, across, HORIZON_FRAC + BELOW_CM / ahead))
    return sorted(out, reverse=True)


def detections(world, rng, width=WIDTH, height=HEIGHT):
    """[Detection] for the balls in view, best first, as the model would report them."""
    found = []
    for ahead, across, bottom in _places(world):
        if not world.perfect:
            if rng.random() < MISSED:
                continue
            across += rng.uniform(-1.5, 1.5) / width
            bottom += rng.uniform(-0.002, 0.002)
        half = SIDE_PX_CM / ahead / 2.0
        y2 = min(bottom * height, height)
        x1, x2 = max(across * width - half, 0.0), min(across * width + half, width)
        found.append(Detection(0.9, int(round(x1)), int(round(max(y2 - 2 * half, 0.0))), int(round(x2)), int(round(y2))))
    return found[::-1]


class SimCamera:
    def __init__(self, world):
        self.world = world
        self.host, self.port = "simulation", 0
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.rotate = None
        self.recorder = None
        self.last_jpeg = None                    # nothing to save or record: these are not photographs
        self.connected, self.message = True, "Simulated camera"
        self.fps, self.link_kbps = 1.0 / FRAME_S, 0.0
        self.frame_id = 0
        self._frame, self._at = None, None

    def start(self):
        pass

    def snapshot(self):
        now = time.monotonic()
        if self._at is None or now - self._at >= FRAME_S:
            self._at, self.frame_id, self._frame = now, self.frame_id + 1, self._draw()
        return self.frame_id, self._frame

    def _draw(self):
        picture = np.empty((HEIGHT, WIDTH, 3), np.uint8)
        horizon = int(HORIZON_FRAC * HEIGHT)
        picture[:horizon], picture[horizon:] = (52, 60, 72), (112, 98, 84)
        for ahead, across, bottom in _places(self.world):
            radius = max(int(SIDE_PX_CM / ahead / 2.0), 2)
            centre = (int(across * WIDTH), int(bottom * HEIGHT) - radius)
            cv2.circle(picture, centre, radius, (232, 232, 228), -1, cv2.LINE_AA)
            cv2.circle(picture, centre, radius, (170, 170, 166), 1, cv2.LINE_AA)
        cv2.putText(picture, "SIMULATION", (WIDTH - 150, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 210, 0), 1, cv2.LINE_AA)
        return picture


class SimDetector(DetectorWorker):
    def __init__(self, world, camera=None):
        super().__init__(camera)                 # detect_now() still runs the real model, for the photo test
        self.world = world
        self.random = random.Random(world.random.random())
        self._number = 0
        self._made = None

    def start(self):
        pass

    def _look(self):
        now = time.monotonic()
        if not self.enabled or (self._made is not None and now - self._made < RESULT_S):
            return
        self._made = now
        self._number = max(self._number + 1, getattr(self.camera, "frame_id", 0))
        found = detections(self.world, self.random)
        self._result = (self._number, found, 1.0)
        self._full = DetectionResult(self._number, found, 1.0, now, WIDTH, HEIGHT)

    def latest(self):
        self._look()
        return self._result

    def latest_frame(self):
        self._look()
        return self._full
