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
from helpers import wall_markers
from helpers.sim_world import BOX_MARKER_CM, BOX_SIDE_CM

WIDTH, HEIGHT = 640, 480
HORIZON_FRAC, BELOW_CM = 0.25, 7.7           # a ball `ahead` cm away stands 7.7 / ahead of the picture below the floor's far edge
SIDE_PX_CM = 3500.0                          # and its box is this many pixels / ahead on a side
NEAREST_CM = 6.0
MISSED = 0.05                                # an imperfect camera misses a ball in one result out of twenty
FRAME_S, RESULT_S = 0.1, 0.2
FAR_DOT_PX = 3                               # a ball is never drawn smaller than this in radius
BLOCK_PX_CM = 5000.0                         # an obstacle's side is drawn this many pixels / ahead high
BLOCK_SIDE, BLOCK_EDGE = (150, 78, 52), (210, 130, 90)
TEMP_SIDE, TEMP_EDGE = (210, 150, 34), (245, 195, 65)
GOAL_CORNERS = 72                            # the goal circle in the picture is drawn with this many
GOAL_FILL, GOAL_EDGE, GOAL_STRENGTH = (40, 150, 70), (63, 185, 80), 0.6       # RGB, as on the map; the floor shows through


def _places(world, reach):
    """(ahead cm, x across the picture, bottom down the picture) of every ball in view no farther than `reach`, farthest first."""
    fov = world.dims.fov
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
        if 0.0 <= across <= 1.0 and not world.hidden((cx, cy), (bx, by)):
            out.append((ahead, across, HORIZON_FRAC + BELOW_CM / ahead))
    return sorted(out, reverse=True)


def goal_outline(world, width=WIDTH, height=HEIGHT):
    """The corners, in picture pixels, of the part of the goal circle's floor that lies ahead of the camera; empty when none of
    it does (or there is no goal)."""
    goal = world.goal
    if goal is None:
        return []
    focal = 0.5 / math.tan(math.radians(world.dims.fov) / 2.0)
    fx, fy = forward(world.h)
    lx, ly = forward(world.h + 90.0)
    cx, cy = world.ahead(world.dims.camera)
    edge = []                                     # (ahead, left) of points round the circle, as the camera is placed
    for i in range(GOAL_CORNERS):
        angle = 2.0 * math.pi * i / GOAL_CORNERS
        dx, dy = goal.x + goal.radius * math.cos(angle) - cx, goal.y + goal.radius * math.sin(angle) - cy
        edge.append((dx * fx + dy * fy, dx * lx + dy * ly))
    seen = []                                     # cut off where the floor comes nearer than the camera can show
    for (a1, l1), (a2, l2) in zip(edge, edge[1:] + edge[:1]):
        if a1 >= NEAREST_CM:
            seen.append((a1, l1))
        if (a1 >= NEAREST_CM) != (a2 >= NEAREST_CM):
            t = (NEAREST_CM - a1) / (a2 - a1)
            seen.append((NEAREST_CM, l1 + t * (l2 - l1)))
    return [(int(round((0.5 - focal * left / ahead) * width)), int(round((HORIZON_FRAC + BELOW_CM / ahead) * height)))
            for ahead, left in seen]


def _faces_for(world, blocks, width=WIDTH, height=HEIGHT):
    """[(how far ahead, corners in picture pixels)] of the upright sides of `blocks` in front of the camera."""
    focal = 0.5 / math.tan(math.radians(world.dims.fov) / 2.0)
    fx, fy = forward(world.h)
    lx, ly = forward(world.h + 90.0)
    cx, cy = world.ahead(world.dims.camera)
    faces = []
    for corners in list(blocks):
        seen = [((x - cx) * fx + (y - cy) * fy, (x - cx) * lx + (y - cy) * ly) for x, y in corners]
        for (a1, l1), (a2, l2) in zip(seen, seen[1:] + seen[:1]):
            if a1 < NEAREST_CM and a2 < NEAREST_CM:
                continue
            if a1 < NEAREST_CM or a2 < NEAREST_CM:                      # cut off what is too near to be shown
                t = (NEAREST_CM - a1) / (a2 - a1)
                cut = (NEAREST_CM, l1 + t * (l2 - l1))
                (a1, l1), (a2, l2) = (cut, (a2, l2)) if a1 < NEAREST_CM else ((a1, l1), cut)
            floor = [(int((0.5 - focal * left / ahead) * width), int((HORIZON_FRAC + BELOW_CM / ahead) * height), ahead)
                     for ahead, left in ((a1, l1), (a2, l2))]
            (x1, y1, d1), (x2, y2, d2) = floor
            faces.append(((a1 + a2) / 2.0, [(x1, y1), (x2, y2), (x2, y2 - int(BLOCK_PX_CM / d2)), (x1, y1 - int(BLOCK_PX_CM / d1))]))
    return faces


def block_faces(world, width=WIDTH, height=HEIGHT):
    """[(how far ahead, corners in picture pixels)] of the upright sides of every obstacle in front of the camera, farthest first."""
    return sorted(_faces_for(world, world.obstacles, width, height), key=lambda face: -face[0])


def _face_texture(marker_id, side_px=240):
    """A side of the goal box seen square on: the marker with its white border."""
    face = np.full((side_px, side_px), 245, np.uint8)
    inner = int(round(side_px * BOX_MARKER_CM / BOX_SIDE_CM))
    edge = (side_px - inner) // 2
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    face[edge:edge + inner, edge:edge + inner] = cv2.aruco.generateImageMarker(dictionary, marker_id, inner)
    return cv2.cvtColor(face, cv2.COLOR_GRAY2RGB)


def box_sides(world, width=WIDTH, height=HEIGHT):
    """[(how far ahead, corners in picture pixels: top left, top right, bottom right, bottom left; marker id)] of the goal box's
    sides the camera sees."""
    if world.box is None:
        return []
    focal = 0.5 / math.tan(math.radians(world.dims.fov) / 2.0)
    fx, fy = forward(world.h)
    lx, ly = forward(world.h + 90.0)
    cx, cy = world.ahead(world.dims.camera)
    bx, by = world.box[:2]
    out = []
    for left, right, marker in world.box_faces():
        mx, my = (left[0] + right[0]) / 2.0, (left[1] + right[1]) / 2.0
        if (mx - bx) * (cx - mx) + (my - by) * (cy - my) <= 0:
            continue                                                  # this side faces away from the camera
        seen = []
        for x, y in (left, right):
            ahead, side = (x - cx) * fx + (y - cy) * fy, (x - cx) * lx + (y - cy) * ly
            if ahead >= NEAREST_CM:
                floor = (HORIZON_FRAC + BELOW_CM / ahead) * height
                seen.append(((0.5 - focal * side / ahead) * width, floor - BOX_SIDE_CM * focal * width / ahead, floor, ahead))
        if len(seen) == 2:
            (x1, top1, low1, d1), (x2, top2, low2, d2) = seen
            out.append(((d1 + d2) / 2.0, [(x1, top1), (x2, top2), (x2, low2), (x1, low1)], marker))
    return out


def _paint_side(picture, corners, marker):
    texture = _face_texture(marker)
    s = texture.shape[0] - 1
    matrix = cv2.getPerspectiveTransform(np.float32([(0, 0), (s, 0), (s, s), (0, s)]), np.float32(corners))
    size = (picture.shape[1], picture.shape[0])
    warped = cv2.warpPerspective(texture, matrix, size, flags=cv2.INTER_LINEAR)
    mask = cv2.warpPerspective(np.full(texture.shape[:2], 255, np.uint8), matrix, size) > 127
    picture[mask] = warped[mask]


def _paint_markers(picture, world):
    """The upright wall markers ahead, farthest first, each drawn at the size wall_markers will take its distance from."""
    focal = WIDTH / 2.0 / math.tan(math.radians(world.dims.fov) / 2.0)
    fx, fy = forward(world.h)
    lx, ly = forward(world.h + 90.0)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    seen = [((x - world.x) * fx + (y - world.y) * fy, (x - world.x) * lx + (y - world.y) * ly, number)
            for number, (x, y) in list(world.markers.items())]
    for centre_ahead, left, number in sorted(seen, reverse=True):
        # (the real camera's reading is trimmed and offset: the pretend marker is drawn to come out at the true distance)
        ahead = centre_ahead + wall_markers.TRIM_CM - wall_markers.CAMERA_AHEAD_CM
        if ahead < NEAREST_CM + wall_markers.TRIM_CM or centre_ahead > wall_markers.FARTHEST_CM:
            continue
        side = int(round(focal * wall_markers.MARKER_CM / ahead))
        if not 12 <= side <= HEIGHT // 2:
            continue
        edge = side // 6 + 1
        card = np.full((side + 2 * edge, side + 2 * edge), 255, np.uint8)
        card[edge:edge + side, edge:edge + side] = cv2.aruco.generateImageMarker(dictionary, number, side)
        x = int(round(WIDTH / 2.0 - focal * left / ahead - card.shape[1] / 2.0))
        y = max(int(HORIZON_FRAC * HEIGHT) - card.shape[0] // 2, 0)
        x0, x1 = max(x, 0), min(x + card.shape[1], WIDTH)
        if x1 > x0:
            picture[y:y + card.shape[0], x0:x1] = card[:, x0 - x:x1 - x, None]


def detections(world, rng, width=WIDTH, height=HEIGHT):
    """[Detection] for the balls in view, best first, as the model would report them."""
    found = []
    for ahead, across, bottom in _places(world, world.dims.camera_range):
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
        outline = goal_outline(self.world)
        if outline:                                              # painted on the floor, under the balls
            corners = [np.array(outline, np.int32)]
            painted = picture.copy()
            cv2.fillPoly(painted, corners, GOAL_FILL, cv2.LINE_AA)
            picture = cv2.addWeighted(painted, GOAL_STRENGTH, picture, 1.0 - GOAL_STRENGTH, 0)
            cv2.polylines(picture, corners, True, GOAL_EDGE, 2, cv2.LINE_AA)
        _paint_markers(picture, self.world)
        standing = ([(ahead, face, None, False) for ahead, face in _faces_for(self.world, self.world.obstacles)]
                    + [(ahead, face, None, True) for ahead, face in _faces_for(self.world, getattr(self.world, "temp_obstacles", ()))]
                    + [(ahead, face, marker, False) for ahead, face, marker in box_sides(self.world)])
        for _ahead, face, marker, temp in sorted(standing, key=lambda thing: -thing[0]):
            if marker is not None:
                _paint_side(picture, face, marker)
                continue
            corners = [np.array(face, np.int32)]
            cv2.fillPoly(picture, corners, TEMP_SIDE if temp else BLOCK_SIDE, cv2.LINE_AA)
            cv2.polylines(picture, corners, True, TEMP_EDGE if temp else BLOCK_EDGE, 1, cv2.LINE_AA)
        # every ball in view is in the picture, also those too far off for the detector: it just puts no box round them
        for ahead, across, bottom in _places(self.world, math.inf):
            radius = max(int(SIDE_PX_CM / ahead / 2.0), FAR_DOT_PX)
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
