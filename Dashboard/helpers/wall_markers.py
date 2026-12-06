"""Corrects where the car thinks it is from printed markers standing at known places round the arena. No screen or Bluetooth
code.

The gyro's heading is believed. A marker's height in the car camera's picture says how far ahead it is, and where it is across
the picture says how far to the side: from the marker's known place that gives the camera's, and so the car's. Only taken while
the car stands still.

Places in the layout file are arena cm (x to the right from the near left corner, y away from it), as in arena.py."""
import json
import math
import statistics
from pathlib import Path

import cv2

MARKER_CM = 7.8                       # the black square as printed (the PDF says 8; this printout measures 7.8)
CAMERA_AHEAD_CM = 14.0                # the lens ahead of the car's middle, by ruler (car_dims says 18: the ball distances were fitted with that)
TRIM_CM = 8.0                         # taken off a marker's distance: on the car it put itself this far behind
OUT_CM = 10.0                         # the usual layout stands the markers this far outside the tape
FARTHEST_CM, LEAST_PX = 220.0, 18.0   # beyond this, or smaller than this, a marker's size says too little
DISAGREE_CM = 25.0                    # two markers in one picture putting the car this far apart: neither is believed


def usual_layout(width, length):
    """{id: (x, y)}: 10 near left, 11 far left, 12 far right, 13 near right. Others (14, 15) are only placed by hand."""
    left, right, near, far = -OUT_CM, width + OUT_CM, -OUT_CM, length + OUT_CM
    return {10: (left, near), 11: (left, far), 12: (right, far), 13: (right, near)}


def load_layout(path, width, length):
    """({id: (x, y)}, note). A missing file is written with the usual layout, to be corrected with measured places."""
    path = Path(path)
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        markers = {int(k): (float(v[0]), float(v[1])) for k, v in data["markers"].items()}
        size = (float(data["width"]), float(data["length"]))
    except FileNotFoundError:
        markers = usual_layout(width, length)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps({"width": width, "length": length, "markers": markers}, indent=2) + "\n", encoding="utf-8")
        return markers, f"wrote the usual places to {path.name}: put the markers there"
    except (OSError, ValueError, KeyError, TypeError, IndexError):
        return {}, f"{path.name} cannot be read"
    if abs(size[0] - width) > 1 or abs(size[1] - length) > 1:
        return {}, f"{path.name} was made for a {size[0]:g} x {size[1]:g} cm arena: delete or edit it"
    return markers, ""


def see(rgb):
    """[(id, height in pixels, middle across in pixels)] of the markers in the picture."""
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    outlines, ids, _ = detector.detectMarkers(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
    out = []
    for outline, number in zip(outlines, [] if ids is None else ids.ravel()):
        top_left, top_right, bottom_right, bottom_left = outline.reshape(4, 2)
        height = float((bottom_left[1] - top_left[1] + bottom_right[1] - top_right[1]) / 2.0)
        out.append((int(number), height, float(outline.reshape(4, 2)[:, 0].mean())))
    return out


def save_layout(path, width, length, markers):
    Path(path).write_text(json.dumps({"width": width, "length": length, "markers": markers}, indent=2) + "\n", encoding="utf-8")


def sight(seen, number, picture_width, fov_deg, camera_ahead_cm=CAMERA_AHEAD_CM):
    """(cm ahead of the car's middle, cm to the right) of one marker, or None when it is not in the picture."""
    focal = picture_width / 2.0 / math.tan(math.radians(fov_deg / 2.0))
    for found, height, across in seen:
        if found == number and height >= LEAST_PX:
            ahead = focal * MARKER_CM / height
            return ahead - TRIM_CM + camera_ahead_cm, (across - picture_width / 2.0) * ahead / focal
    return None


def car_place(seen, picture_width, heading, markers, fov_deg, camera_ahead_cm):
    """((x, y) of the car, [ids used]) in the same frame as `markers` and `heading` (degrees, + = left, 0 = +y), or None."""
    focal = picture_width / 2.0 / math.tan(math.radians(fov_deg / 2.0))
    h = math.radians(heading)
    ahead_x, ahead_y, right_x, right_y = -math.sin(h), math.cos(h), math.cos(h), math.sin(h)
    places = []
    for number, height, across in seen:
        if number not in markers or height < LEAST_PX:
            continue
        ahead = focal * MARKER_CM / height
        if ahead > FARTHEST_CM:
            continue
        right = (across - picture_width / 2.0) * ahead / focal
        mx, my = markers[number]
        ahead_of_car = ahead - TRIM_CM + camera_ahead_cm
        places.append((mx - ahead_of_car * ahead_x - right * right_x, my - ahead_of_car * ahead_y - right * right_y,
                       1.0 / ahead ** 2, number))
    if not places or any(math.dist(a[:2], b[:2]) > DISAGREE_CM for a in places for b in places):
        return None
    total = sum(p[2] for p in places)
    return (sum(p[0] * p[2] for p in places) / total, sum(p[1] * p[2] for p in places) / total), [p[3] for p in places]


class Fixer:
    """One correction for each time the car stands still."""

    STILL_S, PICTURES = 0.4, 3
    NOTHING_S, MOST_S = 1.2, 2.2       # a path waits this long at a node when no marker is read, and at most
    LEAST_CM, MOST_CM = 3.0, 80.0      # smaller is not worth moving for; larger is refused (the markers' places must be measured: a wrong place gives a wrong jump)

    def __init__(self):
        self._since, self._seen, self._frame, self._done = None, [], None, False
        self._key, self._held_from = None, 0.0

    def hold(self, now, key):
        """True while a car about to leave a node (`key` says which) should keep standing, for update() to look."""
        if key != self._key:
            self._key, self._held_from = key, now
            return True
        waited = now - self._held_from
        return not self._done and waited < (self.MOST_S if self._seen else self.NOTHING_S)

    def update(self, now, still, here, frame_id, measure):
        """here: where the car is thought to be. measure(): car_place's answer for the newest picture.
        Returns (new place or None, message or None)."""
        if not still:
            self._since, self._seen, self._done = None, [], False
            return None, None
        if self._since is None:
            self._since = now
        if self._done or now - self._since < self.STILL_S or frame_id == self._frame:
            return None, None
        self._frame = frame_id
        found = measure()
        if found is None:
            return None, None
        self._seen.append(found)
        if len(self._seen) < self.PICTURES:
            return None, None
        self._done = True
        place = tuple(statistics.median(f[0][i] for f in self._seen) for i in (0, 1))
        ids = ", ".join(str(i) for i in sorted({i for f in self._seen for i in f[1]}))
        off = math.dist(place, here)
        if off > self.MOST_CM:
            return None, f"marker {ids} puts the car {off:.0f} cm away: not believed (check the marker places)"
        if off < self.LEAST_CM:
            return None, f"marker {ids}: position agrees ({off:.0f} cm)"
        return place, f"marker {ids}: position corrected by {off:.0f} cm"
