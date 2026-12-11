"""What the arena page runs in the browser (Pyodide): the dashboard's detector on two photos held in memory."""
import json
import math

import cv2
import numpy as np

from helpers import arena, arena_graph, arena_obstacles

LONGEST_PX = 1280       # the detector's sizes were tried on photos this big

_last = None            # what the graph is laid over: (marked top view, obstacle corners, width, length)
_floor = None           # the arena as it is turned now: (unmarked top view, obstacles, width, length)
_source = None          # (the photo's Arena, the photo): while the map is as photographed, the photo can be marked too
_removed = set()        # ids of obstacles left out by hand
_grow = 0.0             # cm every kept obstacle is made bigger on each side


def _read(data, which):
    image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f"{which}: not a picture this page can read (use JPG or PNG)")
    scale = LONGEST_PX / max(image.shape[:2])
    if scale == 1:
        return image
    # small ones (a copy shrunk by a chat app) are enlarged: thin tape that was missed is then found
    return cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_CUBIC)


def _points(picked):
    """The corners tapped by hand, as JavaScript sends them: 4 pairs of fractions of the picture's width and height (or None)."""
    if picked is None:
        return None
    return picked.to_py() if hasattr(picked, "to_py") else picked


def _find(image, which, width_cm, length_cm, picked=None, tape="any"):
    """The arena in a photo: from the 4 corners tapped by hand when there are any, else the tape: "dark", a colour, or "any"."""
    try:
        if picked:
            height, width = image.shape[:2]
            corners = arena.corners_from_points([(x * width, y * height) for x, y in picked])
        elif tape.startswith("#"):                                     # a colour picked from a photo: #rrggbb
            try:
                red, green, blue = (int(tape[i:i + 2], 16) for i in (1, 3, 5))
            except ValueError:
                raise arena.ArenaNotFound(f"not a colour: {tape}") from None
            corners = arena.find_picked_corners(image, (blue, green, red))
        elif tape == "dark":
            corners = arena.find_tape_corners(image)
        elif tape == "any":
            corners = arena.find_any_corners(image)
        else:
            corners = arena.find_colour_corners(image, tape)
        return arena.Arena(corners, width_cm, length_cm)
    except arena.ArenaNotFound as why:
        raise ValueError(f"{which}: {why}") from None


def _jpg(image):
    return cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()


def analyse(empty_data, photo_data, width_cm=180.0, length_cm=300.0, empty_corners=None, photo_corners=None, tape="any"):
    """(photo jpg, top view jpg, obstacles as JSON), the pictures with the obstacles marked. A photo's corners may be given
    (tapped by hand): then none are looked for. tape: "dark", "red", "orange", ..., "any", or a colour
    picked from a photo as "#rrggbb"."""
    global _last, _floor, _source, _removed, _grow
    _last = _floor = _source = None
    empty = _read(empty_data, "Empty floor photo")
    photo = _read(photo_data, "Obstacle photo")
    bare = _find(empty, "Empty floor photo", width_cm, length_cm, _points(empty_corners), tape)
    found = _find(photo, "Obstacle photo", width_cm, length_cm, _points(photo_corners), tape)
    view = found.top_view(photo, arena_obstacles.PX_PER_CM)
    things = arena_obstacles.find_obstacles(bare.top_view(empty, arena_obstacles.PX_PER_CM), view)
    _floor = (view, things, width_cm, length_cm)
    _source = (found, photo)
    _removed, _grow = set(), 0.0
    marked_photo, marked_view, listed = _present()
    return _jpg(marked_photo), _jpg(marked_view), listed


def _grown(thing, cm, scale, height):
    """The obstacle's rectangle `cm` bigger on every side."""
    if not cm:
        return thing
    corners = np.array(thing.corners_cm, dtype=float)
    centre = corners.mean(axis=0)
    u, v = corners[1] - corners[0], corners[2] - corners[1]
    u, v = u / np.linalg.norm(u), v / np.linalg.norm(v)
    out = [c + math.copysign(cm, (c - centre) @ u) * u + math.copysign(cm, (c - centre) @ v) * v for c in corners]
    in_view = np.array([(x * scale, height - y * scale) for x, y in out])
    return arena_obstacles.Obstacle(tuple(centre), (thing.size_cm[0] + 2 * cm, thing.size_cm[1] + 2 * cm),
                                    [tuple(c) for c in out], in_view)


def _present():
    """(photo or None, top view, obstacles as JSON) of the obstacles that are kept, each `_grow` cm bigger. The numbers drawn
    are 1, 2, 3... of what is kept; each listed obstacle carries its `id`, which `adjust` takes to remove it."""
    global _last
    view, things, width, length = _floor
    scale, height = arena_obstacles.PX_PER_CM, view.shape[0]
    shown = [(i, _grown(t, _grow, scale, height)) for i, t in enumerate(things) if i not in _removed]
    marked = view.copy()                  # drawn afresh, so that the numbers are never turned or mirrored
    for number, (_, thing) in enumerate(shown, 1):
        corners = thing.corners_px.round().astype(np.int32)
        cv2.polylines(marked, [corners], True, (0, 0, 255), 3)
        cv2.putText(marked, str(number), tuple((corners.min(axis=0) - (0, 6)).tolist()),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    _last = (marked, [t.corners_cm for _, t in shown], width, length)
    photo = None
    if _source is not None:               # the photo is as it was taken: only until the map is turned
        photo = arena_obstacles.draw(_source[0], view, [t for _, t in shown], _source[1])[0]
    return photo, marked, _listed(shown)


def _listed(shown):
    return json.dumps([{"id": i, "x": float(t.centre_cm[0]), "y": float(t.centre_cm[1]),
                        "long": float(t.size_cm[0]), "short": float(t.size_cm[1])} for i, t in shown])


def adjust(removed=(), grow_cm=0.0):
    """Leave out the obstacles with these ids and make every other one `grow_cm` bigger on every side: (photo jpg or None, top view
    jpg, obstacles as JSON). The graph made after this keeps clear of the bigger boxes."""
    global _removed, _grow
    if _floor is None:
        raise ValueError("find the obstacles first")
    grow = float(grow_cm)
    if not 0.0 <= grow <= 100.0:
        raise ValueError("make the boxes bigger by 0 to 100 cm")
    removed = removed.to_py() if hasattr(removed, "to_py") else removed
    _removed, _grow = {int(i) for i in removed}, grow
    photo, view, listed = _present()
    return (None if photo is None else _jpg(photo)), _jpg(view), listed


def add(x1, y1, x2, y2):
    """Adds an obstacle by hand: the rectangle between two opposite corners, in cm on the map as it is now (x to the right from
    the near left corner, y away from the camera). It is listed, drawn and kept clear of like any found one, and turns with the
    map. (photo jpg or None, top view jpg, obstacles as JSON)."""
    global _floor
    if _floor is None:
        raise ValueError("find the obstacles first")
    view, things, width, length = _floor
    left, right = sorted((float(x1), float(x2)))
    low, high = sorted((float(y1), float(y2)))
    left, low, right, high = max(left, 0.0), max(low, 0.0), min(right, width), min(high, length)
    if right - left < 2.0 or high - low < 2.0:
        raise ValueError("an obstacle must be at least 2 cm each way, inside the area")
    scale, height = arena_obstacles.PX_PER_CM, view.shape[0]
    corners = [(left, low), (right, low), (right, high), (left, high)]
    in_view = np.array([(x * scale, height - y * scale) for x, y in corners])
    sides = (right - left, high - low)
    thing = arena_obstacles.Obstacle(((left + right) / 2, (low + high) / 2), (max(sides), min(sides)), corners, in_view)
    _floor = (view, [*things, thing], width, length)
    photo, marked, listed = _present()
    return (None if photo is None else _jpg(photo)), _jpg(marked), listed


def turn(how):
    """Turns the found arena a quarter turn clockwise ("rotate") or flips it left to right ("mirror"): the top view, the
    obstacles and so the graph and its file. (top view jpg, obstacles as JSON, width cm, length cm)."""
    global _floor, _source
    if _floor is None:
        raise ValueError("find the obstacles first")
    view, things, width, length = _floor
    if how == "rotate":
        view, move, width, length = cv2.rotate(view, cv2.ROTATE_90_CLOCKWISE), lambda x, y, was=width: (y, was - x), length, width
    elif how == "mirror":
        view, move = cv2.flip(view, 1), lambda x, y: (width - x, y)
    else:
        raise ValueError(f"unknown turn: {how}")
    scale, height = arena_obstacles.PX_PER_CM, view.shape[0]
    moved = []
    for thing in things:
        corners = [move(float(x), float(y)) for x, y in thing.corners_cm]
        in_view = np.array([(x * scale, height - y * scale) for x, y in corners])
        moved.append(arena_obstacles.Obstacle(move(*thing.centre_cm), thing.size_cm, corners, in_view))
    _floor, _source = (view, moved, width, length), None
    _, marked, listed = _present()
    return _jpg(marked), listed, width, length


def graph(spacing_cm=arena_graph.SPACING_CM, car_length_cm=arena_graph.CAR_LENGTH_CM,
          car_width_cm=arena_graph.CAR_WIDTH_CM, spare_cm=arena_graph.SPARE_CM, directions=8, crosses=True,
          outside_cm=arena_graph.OUTSIDE_CM):
    """(graph jpg, graph as JSON) over the last photos analysed; quick, so settings can be tried one after another."""
    if _last is None:
        raise ValueError("find the obstacles first")
    view, polygons, width_cm, length_cm = _last
    settings = {"spacing": spacing_cm, "car_length": car_length_cm, "car_width": car_width_cm, "spare": spare_cm,
                "directions": int(directions), "outside": outside_cm}
    made = arena_graph.build_graph(width_cm, length_cm, polygons, **settings)
    summary = arena_graph.export(made, width_cm, length_cm, settings, polygons)
    summary["left_out"] = len(made.blocked)
    return _jpg(arena_graph.draw(view, made, arena_obstacles.PX_PER_CM, crosses)), json.dumps(summary)
