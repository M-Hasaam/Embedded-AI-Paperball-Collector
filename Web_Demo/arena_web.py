"""What the arena page runs in the browser (Pyodide): the dashboard's detector on two photos held in memory."""
import json

import cv2
import numpy as np

from helpers import arena, arena_graph, arena_obstacles

LONGEST_PX = 1280       # the detector's sizes were tried on photos this big

_last = None            # what the graph is laid over: (marked top view, obstacle corners, width, length)
_floor = None           # the arena as it is turned now: (unmarked top view, obstacles, width, length)


def _read(data, which):
    image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f"{which}: not a picture this page can read (use JPG or PNG)")
    scale = LONGEST_PX / max(image.shape[:2])
    if scale == 1:
        return image
    # small ones (a copy shrunk by a chat app) are enlarged: thin tape that was missed is then found
    return cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_CUBIC)


def _find(image, which, width_cm, length_cm):
    try:
        return arena.Arena(arena.find_tape_corners(image), width_cm, length_cm)
    except arena.ArenaNotFound as why:
        raise ValueError(f"{which}: {why}") from None


def _jpg(image):
    return cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()


def analyse(empty_data, photo_data, width_cm=180.0, length_cm=300.0):
    """(photo jpg, top view jpg, obstacles as JSON), the pictures with the obstacles marked."""
    global _last, _floor
    _last = _floor = None
    empty = _read(empty_data, "Empty floor photo")
    photo = _read(photo_data, "Obstacle photo")
    bare = _find(empty, "Empty floor photo", width_cm, length_cm)
    found = _find(photo, "Obstacle photo", width_cm, length_cm)
    view = found.top_view(photo, arena_obstacles.PX_PER_CM)
    things = arena_obstacles.find_obstacles(bare.top_view(empty, arena_obstacles.PX_PER_CM), view)
    marked, marked_view = arena_obstacles.draw(found, view, things, photo)
    _floor = (view, things, width_cm, length_cm)
    _last = (marked_view, [t.corners_cm for t in things], width_cm, length_cm)
    return _jpg(marked), _jpg(marked_view), _listed(things)


def _listed(things):
    return json.dumps([{"x": float(t.centre_cm[0]), "y": float(t.centre_cm[1]),
                        "long": float(t.size_cm[0]), "short": float(t.size_cm[1])} for t in things])


def turn(how):
    """Turns the found arena a quarter turn clockwise ("rotate") or flips it left to right ("mirror"): the top view, the
    obstacles and so the graph and its file. (top view jpg, obstacles as JSON, width cm, length cm)."""
    global _last, _floor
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
    marked = view.copy()        # drawn afresh, so that the numbers are never turned or mirrored
    for number, thing in enumerate(moved, 1):
        corners = thing.corners_px.round().astype(np.int32)
        cv2.polylines(marked, [corners], True, (0, 0, 255), 3)
        cv2.putText(marked, str(number), tuple((corners.min(axis=0) - (0, 6)).tolist()),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    _floor = (view, moved, width, length)
    _last = (marked, [t.corners_cm for t in moved], width, length)
    return _jpg(marked), _listed(moved), width, length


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
