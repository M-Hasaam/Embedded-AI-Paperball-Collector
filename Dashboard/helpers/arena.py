"""Finds the floor rectangle marked at its 4 corners in a photo and flattens it to a top-down picture measured in cm.
No screen or Bluetooth code.

Corners come either from L-shaped pieces of dark tape or from printed ArUco markers. Everywhere here the 4 corners are in
the order far left, far right, near right, near left. Floor places are (x, y) in cm: x to the right from the near left
corner, y away from the camera."""
from itertools import combinations

import cv2
import numpy as np

DARK = 80                       # grey below this is tape
FAINT = 105                     # far-off thin tape can look this light
SIZE_PART = (1.5e-5, 4e-3)      # a tape corner covers between these parts of the picture
MOST_FILL = 0.65                # an L leaves much of its outline empty (small, thick-armed ones reach 0.64)
RING_BRIGHT = 120               # the floor round a tape corner is lighter than this (median grey)
ARM_COVER = 0.8                 # this much of each arm's side is tape
ARM_OFF_DEG = 20.0              # an arm may point this far off the edge to the next corner (tape is stuck by hand)
MOST_CANDIDATES = 30
SAME_PX = 8.0                   # two L shapes with corners this close are the same piece of tape
MARKER_IDS = (0, 1, 2, 3)       # far left, far right, near right, near left
MARKER_DICT = cv2.aruco.DICT_4X4_50


class ArenaNotFound(Exception):
    pass


def _gray(image):
    return image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)


def _unit(v):
    return v / np.linalg.norm(v)


def _tape_corner(points, dark, gray):
    """(corner, [arm direction, arm direction]) if the blob of `points` is an L of tape on a light floor, else None."""
    hull = cv2.convexHull(points)
    hull_area = cv2.contourArea(hull)
    if hull_area <= 0 or len(points) / hull_area > MOST_FILL:
        return None

    x, y, w, h = cv2.boundingRect(points)
    pad = max(6, max(w, h) // 5)
    x0, y0 = max(x - pad, 0), max(y - pad, 0)
    around = gray[y0:y + h + pad, x0:x + w + pad]
    floor = around[around >= DARK]
    if floor.size == 0 or np.median(floor) < RING_BRIGHT:
        return None

    outline = cv2.approxPolyDP(hull, 2.0, True).reshape(-1, 2).astype(float)
    if len(outline) < 3:
        return None
    # the biggest triangle on the outline: the corner of the L and the ends of its two arms
    triangle = max(combinations(outline, 3),
                   key=lambda t: cv2.contourArea(np.float32(t)))
    triangle = np.array(triangle)
    middle = triangle.mean(axis=0)
    thick = cv2.dilate(dark[y0:y + h + pad, x0:x + w + pad], np.ones((5, 5), np.uint8))

    def cover(a, b):
        steps = np.linspace(0.12, 0.88, 40)[:, None]
        line = a + (b - a) * steps
        line += (middle - line) * 0.06 - (x0, y0)
        col = np.clip(line[:, 0].round().astype(int), 0, thick.shape[1] - 1)
        row = np.clip(line[:, 1].round().astype(int), 0, thick.shape[0] - 1)
        return np.count_nonzero(thick[row, col]) / len(line)

    sides = [cover(triangle[(i + 1) % 3], triangle[(i + 2) % 3]) for i in range(3)]  # side i is opposite point i
    elbow = int(np.argmin(sides))
    others = [i for i in range(3) if i != elbow]
    # the two sides that meet at the elbow are tape, the side across from it is mostly floor
    if min(sides[i] for i in others) < ARM_COVER or sides[elbow] >= ARM_COVER:
        return None
    corner = triangle[elbow]
    return corner, [_unit(triangle[i] - corner) for i in others]


def _tape_candidates(gray):
    """The L shapes of tape seen, biggest first. Looked for twice: black tape, and up to grey for faint far-off tape."""
    dark = (gray < DARK).astype(np.uint8) * 255
    least, most = (part * gray.size for part in SIZE_PART)
    found = []
    faint = (gray < FAINT).astype(np.uint8) * 255
    for mask in (dark, faint):
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
        for i in range(1, count):
            x, y, w, h, area = stats[i]
            if not least <= area <= most:
                continue
            rows, cols = np.nonzero(labels[y:y + h, x:x + w] == i)
            points = np.column_stack((cols + x, rows + y)).astype(np.int32)
            candidate = _tape_corner(points, mask, gray)
            if candidate is not None and all(np.linalg.norm(candidate[0] - seen[0]) > SAME_PX for _, seen in found):
                found.append((area, candidate))
    found.sort(key=lambda item: -item[0])
    return [candidate for _, candidate in found[:MOST_CANDIDATES]]


def _order(points):
    """Indices of 4 points as far left, far right, near right, near left."""
    by_y = np.argsort(points[:, 1])
    far = sorted(by_y[:2], key=lambda i: points[i, 0])
    near = sorted(by_y[2:], key=lambda i: points[i, 0])
    return [far[0], far[1], near[1], near[0]]


def _arms_fit(quad):
    """The worst angle in degrees between a tape arm and the edge it should lie along, over the 4 corners."""
    worst = 0.0
    for i, (corner, arms) in enumerate(quad):
        edges = [_unit(quad[(i + step) % 4][0] - corner) for step in (1, -1)]

        def off(arm, edge):
            return np.degrees(np.arccos(np.clip(arm @ edge, -1.0, 1.0)))

        worst = max(worst, min(max(off(arms[0], edges[0]), off(arms[1], edges[1])),
                               max(off(arms[0], edges[1]), off(arms[1], edges[0]))))
    return worst


def find_tape_corners(image):
    """The 4 tape corners: of all L shapes seen, the biggest rectangle whose arms all point along its edges."""
    candidates = _tape_candidates(_gray(image))
    best, best_area = None, 0.0
    for four in combinations(candidates, 4):
        points = np.array([c[0] for c in four])
        quad = [four[i] for i in _order(points)]
        corners = np.array([c[0] for c in quad], dtype=np.float32)
        area = cv2.contourArea(corners)
        if area > best_area and cv2.isContourConvex(corners) and _arms_fit(quad) <= ARM_OFF_DEG:
            best, best_area = corners, area
    if best is None:
        raise ArenaNotFound(f"no 4 tape corners make a rectangle ({len(candidates)} L shapes seen)")
    return best


def find_aruco_corners(image):
    """The centres of ArUco markers 0-3 (far left, far right, near right, near left)."""
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(MARKER_DICT))
    outlines, ids, _ = detector.detectMarkers(_gray(image))
    seen = {} if ids is None else {int(i): o.reshape(4, 2).mean(axis=0) for i, o in zip(ids.ravel(), outlines)}
    missing = [i for i in MARKER_IDS if i not in seen]
    if missing:
        raise ArenaNotFound(f"ArUco markers not seen: {missing}")
    return np.array([seen[i] for i in MARKER_IDS], dtype=np.float32)


def marker_image(marker_id, side_px=600):
    """A printable marker with the white border it needs round it."""
    marker = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(MARKER_DICT), marker_id, side_px)
    return cv2.copyMakeBorder(marker, *[side_px // 6] * 4, cv2.BORDER_CONSTANT, value=255)


class Arena:
    def __init__(self, corners, width_cm=180.0, length_cm=300.0):
        self.corners = np.asarray(corners, dtype=np.float32).reshape(4, 2)
        self.width_cm, self.length_cm = float(width_cm), float(length_cm)
        floor = np.float32([[0, length_cm], [width_cm, length_cm], [width_cm, 0], [0, 0]])
        self._to_floor = cv2.getPerspectiveTransform(self.corners, floor)
        self._to_picture = np.linalg.inv(self._to_floor)

    def to_floor(self, pixel):
        """Where on the floor (cm) the picture's pixel is. Only true for things lying flat on the floor."""
        return tuple(cv2.perspectiveTransform(np.float64([[pixel]]), self._to_floor)[0, 0])

    def to_picture(self, place):
        return tuple(cv2.perspectiveTransform(np.float64([[place]]), self._to_picture)[0, 0])

    def top_view(self, image, px_per_cm=3.0):
        """The rectangle seen from straight above, far edge at the top."""
        w, h = round(self.width_cm * px_per_cm), round(self.length_cm * px_per_cm)
        flat = np.float32([[0, 0], [w, 0], [w, h], [0, h]])
        return cv2.warpPerspective(image, cv2.getPerspectiveTransform(self.corners, flat), (w, h))
