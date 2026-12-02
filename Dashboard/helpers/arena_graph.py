"""A grid of nodes over the arena floor, each joined to its 8 (or 4) neighbours where the car fits. No screen or Bluetooth
code. Places are (x, y) in cm, as in arena.py.

The car is a rectangle that turns about its middle, with a spare gap all round. The tape is not a wall: the body may stick
out past it by the free space left there (`outside`), while the middle stays inside. A node is a place for that middle:
- an edge is kept if the whole rectangle, pointing along the edge, can drive from one end to the other without overlapping
  an obstacle or going further out than that (driving backwards covers the same floor);
- a node is a turning node if the car can turn right round on it. A route may only change line at those."""
import math
from dataclasses import dataclass

import cv2
import numpy as np

SPACING_CM = 20.0
LEAST_SPACING_CM = 5.0          # closer than this is thousands of nodes
CAR_LENGTH_CM = 35.0
CAR_WIDTH_CM = 16.0
SPARE_CM = 3.0
OUTSIDE_CM = 25.0               # free floor kept round the tape; 0 if the tape is against walls
STEPS = {4: ((1, 0), (0, 1)), 8: ((1, 0), (0, 1), (1, 1), (-1, 1))}     # each pair of neighbours once


@dataclass
class Graph:
    nodes: list         # [(x, y)]; a node's id is its place in this list
    edges: list         # [(id, id, length in cm)]
    turns: list         # for each node: can the car turn right round there?
    blocked: list       # grid places left out: no edge the car fits on ends there


def _line(size, spacing, inset):
    """The grid places along one side: centred, none closer than `inset` to either end."""
    room = size - 2 * inset
    if room < 0:
        return []
    count = int(room // spacing) + 1
    first = (size - (count - 1) * spacing) / 2
    return [first + i * spacing for i in range(count)]


def _overlap(first, second):
    """Do two convex polygons share some area? (Only touching does not count.)"""
    for polygon in (first, second):
        sides = np.roll(polygon, -1, axis=0) - polygon
        for axis in np.column_stack((-sides[:, 1], sides[:, 0])):
            one, two = first @ axis, second @ axis
            if one.max() <= two.min() + 1e-9 or two.max() <= one.min() + 1e-9:
                return False
    return True


def build_graph(width_cm, length_cm, obstacles, spacing=SPACING_CM, car_length=CAR_LENGTH_CM, car_width=CAR_WIDTH_CM,
                spare=SPARE_CM, directions=8, outside=OUTSIDE_CM):
    """`obstacles` are convex polygons, each a list of corners in cm."""
    if not spacing >= LEAST_SPACING_CM:
        raise ValueError(f"the node spacing must be at least {LEAST_SPACING_CM:.0f} cm")
    if not (car_length > 0 and car_width > 0 and spare >= 0):
        raise ValueError("the car's length and width must be above 0 and the spare gap not negative")
    if not outside >= 0:
        raise ValueError("the free space outside the tape cannot be negative")
    if directions not in STEPS:
        raise ValueError("directions must be 4 or 8")

    ahead, aside = car_length / 2 + spare, car_width / 2 + spare
    swing = math.hypot(car_length / 2, car_width / 2) + spare           # how far a corner reaches while turning
    solid = [np.float64(polygon) for polygon in obstacles]
    boxes = [(polygon.min(axis=0), polygon.max(axis=0)) for polygon in solid]

    def drives(a, b):
        along = (b - a) / np.linalg.norm(b - a)
        side = np.array([-along[1], along[0]]) * aside
        back, front = a - along * ahead, b + along * ahead
        swept = np.array([back - side, front - side, front + side, back + side])
        low, high = swept.min(axis=0), swept.max(axis=0)
        edge = outside + 1e-6
        if low[0] < -edge or low[1] < -edge or high[0] > width_cm + edge or high[1] > length_cm + edge:
            return False
        # most of the floor is nowhere near an obstacle: only look closely when the boxes meet
        return not any((high > bottom).all() and (low < top).all() and _overlap(swept, polygon)
                       for polygon, (bottom, top) in zip(solid, boxes))

    def turns(place):
        x, y = place
        if min(x, width_cm - x, y, length_cm - y) + outside < swing - 1e-6:
            return False
        # pointPolygonTest: positive inside, negative distance outside
        return all(-cv2.pointPolygonTest(np.float32(polygon), (float(x), float(y)), True) >= swing for polygon in solid)

    places = {(col, row): (x, y)
              for row, y in enumerate(_line(length_cm, spacing, aside))
              for col, x in enumerate(_line(width_cm, spacing, aside))}
    joined = []
    for (col, row), start in places.items():
        for step_col, step_row in STEPS[directions]:
            other = (col + step_col, row + step_row)
            if other in places and drives(np.array(start), np.array(places[other])):
                joined.append(((col, row), other))

    used = {key for pair in joined for key in pair}
    ids = {key: i for i, key in enumerate(key for key in places if key in used)}
    nodes = [places[key] for key in ids]
    return Graph(nodes,
                 [(ids[a], ids[b], math.dist(places[a], places[b])) for a, b in joined],
                 [turns(node) for node in nodes],
                 [place for key, place in places.items() if key not in used])


def export(graph, width_cm, length_cm, settings, obstacles):
    """What a graph file holds, ready for json. `settings` and `obstacles` are what the graph was built with."""
    def rounded(place):
        return [round(float(place[0]), 1), round(float(place[1]), 1)]

    return {"format": "arena-graph/2",
            "units": "cm; x to the right from the near left corner, y away from the camera",
            "driving": "a route may change line only at a node with turn true; elsewhere it carries straight on or reverses",
            "area": {"width": width_cm, "length": length_cm},
            "settings": settings,
            "obstacles": [[rounded(corner) for corner in polygon] for polygon in obstacles],
            "nodes": [{"id": i, "x": rounded(node)[0], "y": rounded(node)[1], "turn": turn}
                      for i, (node, turn) in enumerate(zip(graph.nodes, graph.turns))],
            "edges": [[a, b, round(length, 1)] for a, b, length in graph.edges]}      # [node id, node id, length]


def draw(view, graph, px_per_cm, crosses=True):
    """A copy of the top view with the graph on it: green edges; big green dots where the car can turn, small orange ones
    where it can only pass; grey crosses where it can not be at all."""
    picture = view.copy()
    height = view.shape[0]

    def px(place):
        return round(place[0] * px_per_cm), round(height - place[1] * px_per_cm)

    for a, b, _ in graph.edges:
        cv2.line(picture, px(graph.nodes[a]), px(graph.nodes[b]), (60, 160, 0), 1, cv2.LINE_AA)
    for node, turn in zip(graph.nodes, graph.turns):
        cv2.circle(picture, px(node), 5 if turn else 3, (40, 120, 0) if turn else (0, 140, 255), -1, cv2.LINE_AA)
    for place in graph.blocked if crosses else ():
        cv2.drawMarker(picture, px(place), (130, 130, 130), cv2.MARKER_TILTED_CROSS, 9, 2)
    return picture
