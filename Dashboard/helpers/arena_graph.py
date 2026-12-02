"""A grid of nodes over the arena floor, each joined to its 8 (or 4) neighbours, leaving out whatever comes too close to an
obstacle.
No screen or Bluetooth code. Places are (x, y) in cm, as in arena.py.

The clearance is how far the car's turning point must stay from an obstacle and from the arena's border: half the car's width
plus a spare. It covers driving along an edge, not the longer body swinging round on a turn."""
import heapq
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


def _adjacency(graph):
    """Build deterministic undirected adjacency {node_id: [(neighbour_id, length_cm)]}."""
    adj = {i: [] for i in range(len(graph.nodes))}
    for a, b, length in graph.edges:
        adj[a].append((b, float(length)))
        adj[b].append((a, float(length)))
    for i in adj:
        adj[i].sort()
    return adj


def corner_start_node(graph, corner=None):
    """Return the node id closest to `corner`, or the near-left corner node when None."""
    if not graph.nodes:
        return None
    if corner is not None:
        return min(range(len(graph.nodes)), key=lambda i: math.dist(graph.nodes[i], corner))
    return min(range(len(graph.nodes)), key=lambda i: (round(graph.nodes[i][1], 3), round(graph.nodes[i][0], 3)))


def nearest_node(graph, place, obstacles=()):
    """Return the nearest node id to `place`, preferring unobstructed straight lines."""
    if not graph.nodes:
        return None
    p = np.array(place, dtype=float)
    polys = [np.asarray(poly, dtype=float) for poly in obstacles]

    def clear(node):
        q = np.array(node, dtype=float)
        return all(_gap(p, q, poly) > 0 for poly in polys)

    clear_ids = [i for i, node in enumerate(graph.nodes) if clear(node)] if polys else list(range(len(graph.nodes)))
    candidates = clear_ids or list(range(len(graph.nodes)))
    return min(candidates, key=lambda i: math.dist(place, graph.nodes[i]))


def _mark_segment(mark, wide_cm=20.0):
    x, y, heading = mark[:3]
    rad = math.radians(heading)
    fx, fy = -math.sin(rad), math.cos(rad)
    half = wide_cm / 2.0
    return (x - fy * half, y + fx * half), (x + fy * half, y - fx * half)


def _segment_distance(a, b, c, d):
    if _cross(a, b, c, d):
        return 0.0
    pa, pb, pc, pd = (np.array(pt, dtype=float) for pt in (a, b, c, d))
    return float(min(_to_segment(pa, pc, pd), _to_segment(pb, pc, pd),
                     _to_segment(pc, pa, pb), _to_segment(pd, pa, pb)))


def _segment_clear(a, b, polys, mark_segs, clear_cm):
    pa, pb = np.array(a, dtype=float), np.array(b, dtype=float)
    if any(_gap(pa, pb, poly) <= 0 for poly in polys):
        return False
    return all(_segment_distance(a, b, *seg) >= clear_cm for seg in mark_segs)


def astar(graph, start_id, goal_id, blocked_edges=(), marks=(), car_width_cm=16.0):
    """Shortest path [start_id, ..., goal_id] on `graph` using A* with Euclidean heuristic; None if unreachable."""
    if start_id is None or goal_id is None or not (0 <= start_id < len(graph.nodes) and 0 <= goal_id < len(graph.nodes)):
        return None
    if start_id == goal_id:
        return [start_id]
    blocked = {(min(a, b), max(a, b)) for a, b in blocked_edges}
    mark_segs = [_mark_segment(m) for m in marks]
    clear_cm = car_width_cm / 2.0 + SPARE_CM
    adj = _adjacency(graph)
    nodes = graph.nodes
    goal = nodes[goal_id]
    g_score = {start_id: 0.0}
    came_from = {}
    heap = [(math.dist(nodes[start_id], goal), 0.0, start_id)]
    closed = set()
    while heap:
        _, g, u = heapq.heappop(heap)
        if u in closed:
            continue
        if u == goal_id:
            path = [u]
            while u in came_from:
                u = came_from[u]
                path.append(u)
            return list(reversed(path))
        closed.add(u)
        for v, cost in adj[u]:
            if v in closed or (min(u, v), max(u, v)) in blocked:
                continue
            if mark_segs and any(_segment_distance(nodes[u], nodes[v], *seg) < clear_cm for seg in mark_segs):
                continue
            ng = g + cost
            if ng < g_score.get(v, float("inf")):
                g_score[v] = ng
                came_from[v] = u
                heapq.heappush(heap, (ng + math.dist(nodes[v], goal), ng, v))
    return None


def mst_tour(graph, start_id=0):
    """Build Prim's Minimum Spanning Tree from `start_id` and return (mst_edges, obstacle-free preorder walk)."""
    if not graph.nodes or start_id is None:
        return [], []
    adj = _adjacency(graph)
    visited = {start_id}
    children = {i: [] for i in range(len(graph.nodes))}
    mst_edges = []
    heap = [(cost, start_id, v) for v, cost in adj[start_id]]
    heapq.heapify(heap)
    while heap:
        _, u, v = heapq.heappop(heap)
        if v in visited:
            continue
        visited.add(v)
        children[u].append(v)
        mst_edges.append((u, v))
        for nxt, cost in adj[v]:
            if nxt not in visited:
                heapq.heappush(heap, (cost, v, nxt))
    order = []

    def dfs(node):
        order.append(node)
        for child in children[node]:
            dfs(child)

    dfs(start_id)
    direct = {u: {v for v, _ in adj[u]} for u in adj}
    walk = [order[0]]
    for nxt in order[1:]:
        prev = walk[-1]
        if nxt in direct[prev]:
            walk.append(nxt)
        else:
            bridge = astar(graph, prev, nxt)
            walk.extend(bridge[1:] if bridge else [nxt])
    return mst_edges, walk


def astar_waypoints(graph, start_place, end_place, obstacles=(), marks=(), blocked_edges=(), car_width_cm=16.0):
    """Compute best A* node ids and intermediate (x, y) waypoints from `start_place` to `end_place`."""
    if not graph.nodes:
        return None, []
    polys = [np.asarray(poly, dtype=float) for poly in obstacles]
    mark_segs = [_mark_segment(m) for m in marks]
    clear_cm = car_width_cm / 2.0 + SPARE_CM
    nodes = graph.nodes

    def candidates(place):
        ordered = sorted(range(len(nodes)), key=lambda i: math.dist(place, nodes[i]))
        clear = [i for i in ordered if _segment_clear(place, nodes[i], polys, mark_segs, clear_cm)]
        if clear:
            return clear[:4]
        no_marks = [i for i in ordered if _segment_clear(place, nodes[i], (), mark_segs, clear_cm)] if mark_segs else []
        return (no_marks or ordered)[:4]

    best_cost, best_ids = float("inf"), None
    for start_id in candidates(start_place):
        for goal_id in candidates(end_place):
            ids = astar(graph, start_id, goal_id, blocked_edges=blocked_edges, marks=marks, car_width_cm=car_width_cm)
            if not ids:
                continue
            edge_cost = sum(math.dist(nodes[a], nodes[b]) for a, b in zip(ids, ids[1:]))
            total = math.dist(start_place, nodes[ids[0]]) + edge_cost + math.dist(nodes[ids[-1]], end_place)
            if total < best_cost:
                best_cost, best_ids = total, ids
    if not best_ids:
        return None, []
    pts = [nodes[i] for i in best_ids]
    if pts and math.dist(start_place, pts[0]) < 8.0:
        pts = pts[1:]
    if pts and math.dist(pts[-1], end_place) < 8.0:
        pts = pts[:-1]
    return best_ids, pts


def point_clear(place, obstacles, clearance):
    """True when `place` keeps at least `clearance` cm away from every obstacle polygon."""
    p = np.array(place, dtype=float)
    return all(_gap(p, p, np.asarray(poly, dtype=float)) >= clearance for poly in obstacles)


def path_clear(a, b, obstacles=(), marks=(), car_width_cm=16.0):
    """True when driving straight from `a` to `b` clears every obstacle polygon and red mark."""
    polys = [np.asarray(poly, dtype=float) for poly in obstacles]
    mark_segs = [_mark_segment(m) for m in marks]
    clear_cm = car_width_cm / 2.0 + SPARE_CM
    pa, pb = np.array(a, dtype=float), np.array(b, dtype=float)
    if any(_gap(pa, pb, poly) < clear_cm for poly in polys):
        return False
    return all(_segment_distance(a, b, *seg) >= clear_cm for seg in mark_segs)
