"""Finds the floor rectangle marked at its 4 corners in a photo and flattens it to a top-down picture measured in cm.
No screen or Bluetooth code.

Corners come from L-shaped pieces of dark or red tape, from printed ArUco markers, or from 4 places picked by hand. Everywhere here the 4 corners are in
the order far left, far right, near right, near left. Floor places are (x, y) in cm: x to the right from the near left
corner, y away from the camera."""
from itertools import combinations

import cv2
import numpy as np

DARK = 80                       # grey below this is tape
FAINT = 105                     # far-off thin tape can look this light
SIZE_PART = (1.5e-5, 4e-3)      # a tape corner covers between these parts of the picture
MOST_FILL = 0.75                # an L leaves much of its outline empty (small, thick-armed ones reach 0.72)
RING_BRIGHT = 100               # the floor round a tape corner is lighter than this (median grey; tiles can be mid grey)
SMALL_PX = 40                   # an L whose longer side is under this many pixels is small: its arms are 2-4 px thick
ARM_COVER = 0.8                 # this much of each arm's side is tape
ARM_OFF_DEG = 25.0              # an arm may point this far off the edge to the next corner (tape is stuck by hand)
LOCAL_KERNEL = 41               # tape is thinner than half this many pixels: the median of this much floor leaves it out
LOCAL_DROP = 45                 # tape is at least this much darker than the floor round it (grey levels)
LOCAL_TOP = 120                 # and is dark itself
NEAR_WIDER = 1.1               # the near edge of the floor rectangle is at least this much longer than the far edge
MOST_CANDIDATES = 60
# coloured tape, by hue (0-179, as OpenCV has it): the stretches of hue each colour covers
COLOURS = {"red": ((0, 10), (170, 179)), "orange": ((11, 22),), "yellow": ((23, 35),), "green": ((40, 85),),
           "blue": ((95, 130),), "purple": ((131, 160),)}
TAPE_SAT = 90                   # and at least this colourful: a grey or a pale floor is not
TAPE_VAL = 60                   # and at least this bright: a dark brown is not
PICK_HUE = 12                   # a picked colourful colour: this much hue either side of it (hue is a circle of 180)
PICK_VAL_PART = 0.45            # and at least this part as colourful and as bright as the one picked
PICK_GREY = 45                  # a picked grey (black, white, silver tape): this much lighter or darker, and not colourful
PICK_GREY_SAT = 90
COLOURFUL = 70                  # a picked colour with this much saturation counts as a colour, below it as a grey
SAME_PX = 8.0                   # two L shapes with corners this close are the same piece of tape
MARKER_IDS = (0, 1, 2, 3)       # far left, far right, near right, near left
MARKER_DICT = cv2.aruco.DICT_4X4_50


class ArenaNotFound(Exception):
    pass


def _gray(image):
    return image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)


def _unit(v):
    return v / np.linalg.norm(v)


def _tape_corner(points, dark, gray, on_light=True):
    """(corner, [arm direction, arm direction]) if the blob of `points` is an L of tape, else None. Dark tape is only taken
    on a light floor (on_light); coloured tape is taken on any floor."""
    hull = cv2.convexHull(points)
    hull_area = cv2.contourArea(hull)
    if hull_area <= 0 or len(points) / hull_area > MOST_FILL:
        return None

    x, y, w, h = cv2.boundingRect(points)
    pad = max(6, max(w, h) // 5)
    x0, y0 = max(x - pad, 0), max(y - pad, 0)
    around = gray[y0:y + h + pad, x0:x + w + pad]
    if on_light:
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
    smear = 3 if max(w, h) < SMALL_PX else 5            # a thick smear would fill the gap between the arms of a small L
    thick = cv2.dilate(dark[y0:y + h + pad, x0:x + w + pad], np.ones((smear, smear), np.uint8))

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


def _colour_mask(image, colour):
    """White where the colour is the tape's: any floor, light or black-tiled, has no such colour."""
    hue, sat, val = cv2.split(cv2.cvtColor(image, cv2.COLOR_BGR2HSV))
    near = np.zeros(hue.shape, bool)
    for low, high in COLOURS[colour]:
        near |= (hue >= low) & (hue <= high)
    tape = near & (sat >= TAPE_SAT) & (val >= TAPE_VAL)
    return cv2.morphologyEx(tape.astype(np.uint8) * 255, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))


def _picked_mask(image, bgr):
    """White where the colour is near the one picked (blue, green, red as OpenCV orders them) from a photo of the tape."""
    hue0, sat0, val0 = (int(v) for v in cv2.cvtColor(np.uint8([[[int(c) for c in bgr]]]), cv2.COLOR_BGR2HSV)[0, 0])
    hue, sat, val = (plane.astype(np.int16) for plane in cv2.split(cv2.cvtColor(image, cv2.COLOR_BGR2HSV)))
    if sat0 >= COLOURFUL:
        apart = np.abs(hue - hue0)
        near = (np.minimum(apart, 180 - apart) <= PICK_HUE) & (sat >= max(50, sat0 * PICK_VAL_PART)) \
            & (val >= max(40, val0 * PICK_VAL_PART))
    else:
        near = (np.abs(val - val0) <= PICK_GREY) & (sat <= PICK_GREY_SAT)
    return cv2.morphologyEx(near.astype(np.uint8) * 255, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))


def _tape_candidates(gray, masks=None):
    """The L shapes of tape seen, biggest first. Looked for twice: black tape, and up to grey for faint far-off tape. `masks`
    (red tape) replaces that: the tape is then the white of the mask, on a floor of any colour."""
    on_light = masks is None
    if masks is None:
        # a dark tile beside the tape would join it into one big blob: tape is also looked for as thin and darker than its floor
        around = cv2.medianBlur(gray, LOCAL_KERNEL).astype(np.int16)
        thin = ((around - gray > LOCAL_DROP) & (gray < LOCAL_TOP)).astype(np.uint8) * 255
        masks = ((gray < DARK).astype(np.uint8) * 255, (gray < FAINT).astype(np.uint8) * 255, thin)
    least, most = (part * gray.size for part in SIZE_PART)
    found = []
    for mask in masks:
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
        for i in range(1, count):
            x, y, w, h, area = stats[i]
            if not least <= area <= most:
                continue
            rows, cols = np.nonzero(labels[y:y + h, x:x + w] == i)
            points = np.column_stack((cols + x, rows + y)).astype(np.int32)
            candidate = _tape_corner(points, mask, gray, on_light)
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


def _arms_fit(quad, mean=False):
    """The worst (or, with mean, the mean) angle in degrees between a tape arm and the edge it should lie along, over the 4
    corners."""
    worst, total = 0.0, 0.0
    for i, (corner, arms) in enumerate(quad):
        edges = [_unit(quad[(i + step) % 4][0] - corner) for step in (1, -1)]

        def off(arm, edge):
            return np.degrees(np.arccos(np.clip(arm @ edge, -1.0, 1.0)))

        fit = min(max(off(arms[0], edges[0]), off(arms[1], edges[1])), max(off(arms[0], edges[1]), off(arms[1], edges[0])))
        worst, total = max(worst, fit), total + fit
    return total / 4 if mean else worst


def _neighbours(candidates):
    """{i: {j}}: corner j lies the way one of corner i's arms points, and corner i the way one of j's does (so the two can be the
    ends of one edge of tape-marked floor)."""
    limit = np.cos(np.radians(ARM_OFF_DEG))
    near = {i: set() for i in range(len(candidates))}
    for i, (a, a_arms) in enumerate(candidates):
        for j in range(i + 1, len(candidates)):
            b, b_arms = candidates[j]
            way = b - a
            length = np.linalg.norm(way)
            if length < 1e-6:
                continue
            way = way / length
            if any(arm @ way >= limit for arm in a_arms) and any(arm @ -way >= limit for arm in b_arms):
                near[i].add(j)
                near[j].add(i)
    return near


def _rectangle(candidates, what):
    """The 4 of the L shapes that make the rectangle (far left, far right, near right, near left) whose tape lies most squarely
    along its edges: every corner has an arm along each of its two edges."""
    cands = [(np.asarray(c, dtype=float), arms) for c, arms in candidates]
    near = _neighbours(cands)
    seen, best, best_key = set(), None, None
    for i in near:
        for j in near[i]:
            for k in near[j] - {i}:
                for l in near[k] - {i, j}:
                    if i not in near[l]:
                        continue
                    four = frozenset((i, j, k, l))
                    if four in seen:
                        continue
                    seen.add(four)
                    chosen = [candidates[x] for x in four]
                    points = np.array([c[0] for c in chosen])
                    quad = [chosen[x] for x in _order(points)]
                    corners = np.array([c[0] for c in quad], dtype=np.float32)
                    if not cv2.isContourConvex(corners):
                        continue
                    far, close = np.linalg.norm(corners[1] - corners[0]), np.linalg.norm(corners[2] - corners[3])
                    if close <= far * NEAR_WIDER:       # the camera looks at the floor from the near side: that edge is wider
                        continue
                    if _arms_fit(quad) > ARM_OFF_DEG:
                        continue
                    # of the rectangles that fit, the one whose tape lies most squarely; the bigger of two alike
                    key = (-round(_arms_fit(quad, mean=True) / 3.0), cv2.contourArea(corners))
                    if best_key is None or key > best_key:
                        best, best_key = corners, key
    if best is None:
        raise ArenaNotFound(f"no 4 {what} corners make a rectangle ({len(candidates)} L shapes seen)")
    return best


def find_tape_corners(image):
    """The 4 dark tape corners: of all L shapes seen, the biggest rectangle whose arms all point along its edges."""
    return _rectangle(_tape_candidates(_gray(image)), "tape")


def find_colour_corners(image, colour):
    """The 4 corners of tape of that colour (a key of COLOURS), on a floor of any colour (a black tile is not red)."""
    if colour not in COLOURS:
        raise ArenaNotFound(f"unknown tape colour: {colour}")
    if image.ndim != 3:
        raise ArenaNotFound(f"{colour} tape needs a colour picture")
    return _rectangle(_tape_candidates(_gray(image), (_colour_mask(image, colour),)), f"{colour} tape")


def find_picked_corners(image, bgr):
    """The 4 corners of tape of the colour picked from a photo, on a floor of any colour."""
    if image.ndim != 3:
        raise ArenaNotFound("a picked colour needs a colour picture")
    return _rectangle(_tape_candidates(_gray(image), (_picked_mask(image, bgr),)), "picked colour tape")


def find_red_corners(image):
    return find_colour_corners(image, "red")


def find_any_corners(image):
    """Tape of any colour in COLOURS when the picture has it, else dark tape."""
    for colour in COLOURS:
        try:
            return find_colour_corners(image, colour)
        except ArenaNotFound:
            pass
    try:
        return find_tape_corners(image)
    except ArenaNotFound as dark:
        raise ArenaNotFound(f"no coloured tape either; {dark}") from None


def corners_from_points(points):
    """4 places picked by hand, in any order, as far left, far right, near right, near left. ArenaNotFound unless they make a
    rectangle seen from a slant: 4 distinct places, none inside the triangle of the others."""
    try:
        corners = np.asarray(points, dtype=np.float32).reshape(4, 2)
    except (ValueError, TypeError):
        raise ArenaNotFound("4 corners are needed") from None
    corners = corners[_order(corners)]
    if not cv2.isContourConvex(corners) or cv2.contourArea(corners) < 100.0:
        raise ArenaNotFound("the 4 corners do not make a rectangle (a corner is out of place)")
    return corners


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
