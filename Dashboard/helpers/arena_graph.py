"""A grid of nodes over the arena floor, each joined to its 8 (or 4) neighbours, leaving out whatever comes too close to an
obstacle.
No screen or Bluetooth code. Places are (x, y) in cm, as in arena.py.

The clearance is how far the car's turning point must stay from an obstacle and from the arena's border: half the car's width
plus a spare. It covers driving along an edge, not the longer body swinging round on a turn."""
import json
import math
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

SPACING_CM = 20.0
LEAST_SPACING_CM = 5.0          # closer than this is thousands of nodes
SPARE_CM = 3.0
STEPS = {4: ((1, 0), (0, 1)), 8: ((1, 0), (0, 1), (1, 1), (-1, 1))}     # each pair of neighbours once


@dataclass
class Graph:
    nodes: list         # [(x, y)]; a node's id is its place in this list
    edges: list         # [(id, id, length in cm)]
    blocked: list       # grid places left out because of an obstacle


def clearance_for(car_width_cm):
    return car_width_cm / 2 + SPARE_CM


def _line(size, spacing, clearance):
    """The grid places along one side: centred, none closer than the clearance to either end."""
    room = size - 2 * clearance
    if room < 0:
        return []
    count = int(room // spacing) + 1
    first = (size - (count - 1) * spacing) / 2
    return [first + i * spacing for i in range(count)]


def _to_segment(p, a, b):
    along = b - a
    t = np.clip((p - a) @ along / max(along @ along, 1e-12), 0.0, 1.0)
    return np.linalg.norm(p - a - t * along)


def _cross(a, b, c, d):
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    return side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0


def _gap(a, b, polygon):
    """How near the straight way from a to b (a == b: one point) comes to the polygon; 0 if it touches or is inside."""
    outline = np.float32(polygon)
    if any(cv2.pointPolygonTest(outline, (float(p[0]), float(p[1])), False) >= 0 for p in (a, b)):
        return 0.0
    corners = np.float64(polygon)
    sides = list(zip(corners, np.roll(corners, -1, axis=0)))
    if any(_cross(a, b, c, d) for c, d in sides):
        return 0.0
    return min([_to_segment(c, a, b) for c in corners] + [_to_segment(p, c, d) for p in (a, b) for c, d in sides])


def build_graph(width_cm, length_cm, obstacles, spacing=SPACING_CM, clearance=clearance_for(16.0), directions=8):
    """`obstacles` are polygons, each a list of corners in cm."""
    if not spacing >= LEAST_SPACING_CM:
        raise ValueError(f"the node spacing must be at least {LEAST_SPACING_CM:.0f} cm")
    if not clearance >= 0:
        raise ValueError("the clearance cannot be negative")
    if directions not in STEPS:
        raise ValueError("directions must be 4 or 8")

    around = [(polygon, *np.min(polygon, axis=0) - clearance, *np.max(polygon, axis=0) + clearance)
              for polygon in obstacles]

    def clear(a, b):
        for polygon, left, low, right, high in around:
            # most of the floor is nowhere near: only measure when the boxes meet
            if max(a[0], b[0]) < left or min(a[0], b[0]) > right or max(a[1], b[1]) < low or min(a[1], b[1]) > high:
                continue
            gap = _gap(a, b, polygon)
            if gap <= 0 or gap < clearance:
                return False
        return True

    nodes, blocked, ids = [], [], {}
    for row, y in enumerate(_line(length_cm, spacing, clearance)):
        for col, x in enumerate(_line(width_cm, spacing, clearance)):
            place = np.array([x, y])
            if clear(place, place):
                ids[col, row] = len(nodes)
                nodes.append((x, y))
            else:
                blocked.append((x, y))
    edges = []
    for (col, row), start in ids.items():
        for step_col, step_row in STEPS[directions]:
            end = ids.get((col + step_col, row + step_row))
            if end is not None and clear(np.array(nodes[start]), np.array(nodes[end])):
                edges.append((start, end, math.dist(nodes[start], nodes[end])))
    return Graph(nodes, edges, blocked)


def export(graph, width_cm, length_cm, spacing, clearance, directions, obstacles):
    """What a graph file holds, ready for json. `obstacles` are the polygons the graph was built round."""
    def rounded(place):
        return [round(float(place[0]), 1), round(float(place[1]), 1)]

    return {"format": "arena-graph/1",
            "units": "cm; x to the right from the near left corner, y away from the camera",
            "area": {"width": width_cm, "length": length_cm},
            "settings": {"spacing": spacing, "clearance": clearance, "directions": directions},
            "obstacles": [[rounded(corner) for corner in polygon] for polygon in obstacles],
            "nodes": [{"id": i, "x": rounded(node)[0], "y": rounded(node)[1]} for i, node in enumerate(graph.nodes)],
            "edges": [[a, b, round(length, 1)] for a, b, length in graph.edges]}      # [node id, node id, length]


def draw(view, graph, px_per_cm, crosses=True):
    """A copy of the top view with the graph on it: green edges and nodes, grey crosses where a node was left out."""
    picture = view.copy()
    height = view.shape[0]

    def px(place):
        return round(place[0] * px_per_cm), round(height - place[1] * px_per_cm)

    for a, b, _ in graph.edges:
        cv2.line(picture, px(graph.nodes[a]), px(graph.nodes[b]), (60, 160, 0), 1, cv2.LINE_AA)
    for node in graph.nodes:
        cv2.circle(picture, px(node), 4, (40, 120, 0), -1, cv2.LINE_AA)
    for place in graph.blocked if crosses else ():
        cv2.drawMarker(picture, px(place), (130, 130, 130), cv2.MARKER_TILTED_CROSS, 9, 2)
    return picture


class ArenaError(ValueError):
    """Raised when an arena-graph/1 JSON file cannot be read or understood."""


@dataclass
class LoadedArena:
    width_cm: float
    length_cm: float
    obstacles: list
    nodes: list
    edges: list


def load_graph(path):
    """Read an arena-graph/1 JSON file produced by arena_extract.py or Web_Demo/arena.html."""
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError) as e:
        raise ArenaError(f"Could not read arena graph {Path(path).name}: {e}") from e
    if not isinstance(data, dict) or data.get("format") != "arena-graph/1":
        raise ArenaError("Unsupported file format (expected arena-graph/1)")
    try:
        area = data["area"]
        width = float(area["width"])
        length = float(area["length"])
        if not (0 < width <= 2000.0 and 0 < length <= 2000.0):
            raise ArenaError("Arena width and length must be between 0 and 2000 cm")
        obstacles = [[(float(x), float(y)) for x, y in poly] for poly in data.get("obstacles", ())]
        if any(len(poly) < 3 for poly in obstacles):
            raise ArenaError("Each obstacle must have at least 3 corners")
        raw_nodes = data.get("nodes", ())
        id_to_idx, nodes = {}, []
        for entry in raw_nodes:
            node_id = int(entry["id"])
            if node_id in id_to_idx:
                raise ArenaError(f"Duplicate node id: {node_id}")
            id_to_idx[node_id] = len(nodes)
            nodes.append((float(entry["x"]), float(entry["y"])))
        edges = []
        for a, b, length_cm in data.get("edges", ()):
            ia, ib = id_to_idx.get(int(a)), id_to_idx.get(int(b))
            if ia is None or ib is None:
                raise ArenaError(f"Edge references unknown node ({a}, {b})")
            edges.append((ia, ib, float(length_cm)))
    except (KeyError, TypeError, ValueError) as e:
        if isinstance(e, ArenaError):
            raise
        raise ArenaError(f"Invalid arena graph data: {e}") from e
    return LoadedArena(width, length, obstacles, nodes, edges)


def map_arena(loaded, area):
    """Convert an arena-graph/1 layout from near-left (x, y) into WorkArea path-map coordinates."""
    def to_map(x, y):
        return area.to_map(y, x - loaded.width_cm / 2.0)

    obstacles = [[to_map(x, y) for x, y in poly] for poly in loaded.obstacles]
    nodes = [to_map(x, y) for x, y in loaded.nodes]
    return obstacles, Graph(nodes, list(loaded.edges), [])
