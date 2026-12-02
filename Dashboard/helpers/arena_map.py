"""An arena as a graph file describes it (arena-graph/2, made by the arena tool), and the coarse graph cut out of it for
searching. Places are (x, y) cm: x right from the near left corner, y away from the camera. No screen or Bluetooth code."""
import json
import math
from dataclasses import dataclass
from pathlib import Path

FORMAT = "arena-graph/2"


@dataclass
class ArenaMap:
    width: float
    length: float
    nodes: list          # [(x, y)]; a node's id is its place in this list
    turns: list          # for each node: can the car turn right round there?
    edges: dict          # {(a, b) with a < b: length in cm}
    obstacles: list      # each a list of (x, y) corners
    spacing: float
    outside: float       # free floor round the picture that the car's body may stick out into

    def neighbours(self):
        """{node: [(other node, cm)]}"""
        out = {i: [] for i in range(len(self.nodes))}
        for (a, b), cm in self.edges.items():
            out[a].append((b, cm))
            out[b].append((a, cm))
        return out

    def nearest_node(self, place, turning=False):
        """The id of the node nearest to a place (only turning nodes with `turning`); None when there is none."""
        ids = [i for i in range(len(self.nodes)) if self.turns[i] or not turning]
        return min(ids, key=lambda i: math.dist(self.nodes[i], place), default=None)


def load(path):
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        if data["format"] != FORMAT:
            raise ValueError(f"not an arena graph of the kind {FORMAT}")
        listed = data["nodes"]
        if not listed or [n["id"] for n in listed] != list(range(len(listed))):
            raise ValueError("the graph has no nodes, or their ids are not 0, 1, 2, ...")
        edges = {}
        for a, b, cm in data["edges"]:
            if not (0 <= a < len(listed) and 0 <= b < len(listed) and a != b and cm > 0):
                raise ValueError("an edge joins nodes that are not there")
            edges[(min(a, b), max(a, b))] = float(cm)
        arena = ArenaMap(float(data["area"]["width"]), float(data["area"]["length"]),
                         [(float(n["x"]), float(n["y"])) for n in listed], [bool(n["turn"]) for n in listed], edges,
                         [[(float(x), float(y)) for x, y in polygon] for polygon in data["obstacles"]],
                         float(data["settings"]["spacing"]), float(data["settings"].get("outside", 0.0)))
    except OSError as error:
        raise ValueError(f"the graph file cannot be read: {error}") from None
    except (KeyError, TypeError, json.JSONDecodeError):
        raise ValueError("this is not an arena graph file") from None
    if not (arena.width > 0 and arena.length > 0 and arena.spacing > 0):
        raise ValueError("the arena's size or node spacing is not above 0")
    return arena


def coarse(arena, spacing):
    """Every n-th column and row of the fine grid, n = spacing / the fine spacing. Two kept neighbours (also diagonal ones) are
    joined only where every small edge between them is there."""
    step = spacing / arena.spacing
    if step < 1 or abs(step - round(step)) > 1e-6:
        raise ValueError(f"{spacing:g} cm is not a multiple of the graph's {arena.spacing:g} cm")
    step = round(step)
    first_x, first_y = (min(p[i] for p in arena.nodes) for i in (0, 1))

    def cell(place):
        return round((place[0] - first_x) / arena.spacing), round((place[1] - first_y) / arena.spacing)

    at = {cell(place): i for i, place in enumerate(arena.nodes)}
    kept = [key for key in at if key[0] % step == 0 and key[1] % step == 0]
    kept.sort(key=lambda key: (key[1], key[0]))
    ids = {key: i for i, key in enumerate(kept)}
    edges = {}
    for col, row in kept:
        for dc, dr in ((1, 0), (0, 1), (1, 1), (-1, 1)):
            other = (col + dc * step, row + dr * step)
            if other not in ids:
                continue
            pieces = [at.get((col + dc * k, row + dr * k)) for k in range(step + 1)]
            if all(a is not None and b is not None and (min(a, b), max(a, b)) in arena.edges for a, b in zip(pieces, pieces[1:])):
                a, b = ids[(col, row)], ids[other]
                edges[(min(a, b), max(a, b))] = sum(arena.edges[(min(p, q), max(p, q))] for p, q in zip(pieces, pieces[1:]))
    return ArenaMap(arena.width, arena.length, [arena.nodes[at[key]] for key in kept], [arena.turns[at[key]] for key in kept],
                    edges, arena.obstacles, float(spacing), arena.outside)
