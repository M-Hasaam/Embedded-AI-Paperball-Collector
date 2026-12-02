"""What the arena page runs in the browser (Pyodide): the dashboard's detector on two photos held in memory."""
import json

import cv2
import numpy as np

from helpers import arena, arena_graph, arena_obstacles

LONGEST_PX = 1280       # the detector's sizes were tried on photos this big

_last = None            # what the graph is laid over: (marked top view, obstacle corners, width, length)


def _read(data, which):
    image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f"{which}: not a picture this page can read (use JPG or PNG)")
    scale = LONGEST_PX / max(image.shape[:2])
    return cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale < 1 else image


def _find(image, which, width_cm, length_cm):
    try:
        return arena.Arena(arena.find_tape_corners(image), width_cm, length_cm)
    except arena.ArenaNotFound as why:
        raise ValueError(f"{which}: {why}") from None


def _jpg(image):
    return cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()


def analyse(empty_data, photo_data, width_cm=180.0, length_cm=300.0):
    """(photo jpg, top view jpg, obstacles as JSON), the pictures with the obstacles marked."""
    global _last
    _last = None
    empty = _read(empty_data, "Empty floor photo")
    photo = _read(photo_data, "Obstacle photo")
    bare = _find(empty, "Empty floor photo", width_cm, length_cm)
    found = _find(photo, "Obstacle photo", width_cm, length_cm)
    view = found.top_view(photo, arena_obstacles.PX_PER_CM)
    things = arena_obstacles.find_obstacles(bare.top_view(empty, arena_obstacles.PX_PER_CM), view)
    marked, marked_view = arena_obstacles.draw(found, view, things, photo)
    listed = [{"x": t.centre_cm[0], "y": t.centre_cm[1], "long": t.size_cm[0], "short": t.size_cm[1]} for t in things]
    _last = (marked_view, [t.corners_cm for t in things], width_cm, length_cm)
    return _jpg(marked), _jpg(marked_view), json.dumps(listed)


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
