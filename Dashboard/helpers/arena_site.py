"""A loaded arena with the car's start and the goal placed in it, seen in the path map's frame (the start is at 0, 0 and the car
faces heading 0 there). No screen or Bluetooth code.

Arena places are (x right, y away) as in the graph file; headings are degrees, + = left, 0 = +y, in both frames."""
import json
import math
import shutil
from pathlib import Path

from helpers import arena_map, arena_route
from helpers.fence import CLAMP_SPARE_CM
from helpers.goal_area import forward, heading_to, in_frame, keepout
from helpers.work_area import START_IN_CM, WorkArea

SPACINGS = (20, 30, 40)
SPACING, METHOD = 30, "2opt"
GOAL_RADIUS = 15.0                 # room for the 9.6 cm marker box in the middle and balls released beside it


class ArenaSite:
    def __init__(self, folder):
        """folder: where the picture, the graph and the choices are kept."""
        self.folder = Path(folder)
        self.arena = None
        self.picture = None                 # path of the picture, or None
        self.start = None                   # (arena node id, heading)
        self.goal = None                    # (arena x, y)
        self.spacing, self.method = SPACING, METHOD
        self._coarse = {}
        self.struck = set()                 # fine edges something unexpected stood on, in this run
        self._read()

    # -- keeping it --
    def _read(self):
        try:
            self.arena = arena_map.load(self.folder / "arena-graph.json")
        except ValueError:
            return
        self.picture = next(iter(sorted(self.folder.glob("arena-picture.*"))), None)
        try:
            data = json.loads((self.folder / "site.json").read_text(encoding="utf-8"))
            if data.get("start") is not None and 0 <= data["start"][0] < len(self.arena.nodes):
                self.start = (int(data["start"][0]), float(data["start"][1]))
            if data.get("goal") is not None:
                self.goal = (float(data["goal"][0]), float(data["goal"][1]))
            if data.get("spacing") in SPACINGS:
                self.spacing = data["spacing"]
            if data.get("method") in arena_route.METHODS:
                self.method = data["method"]
        except (OSError, ValueError, TypeError, KeyError, IndexError):
            pass

    def save(self):
        self.folder.mkdir(parents=True, exist_ok=True)
        data = {"start": self.start and list(self.start), "goal": self.goal and list(self.goal), "spacing": self.spacing,
                "method": self.method}
        (self.folder / "site.json").write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")

    def load(self, picture_path, graph_path, picture_size=None):
        """Take a new arena. picture_size: (width, height) in pixels, checked against the arena's shape. ValueError when the
        files do not do."""
        arena = arena_map.load(graph_path)
        if picture_size is not None:
            want, have = arena.width / arena.length, picture_size[0] / picture_size[1]
            if abs(want - have) > 0.03 * want:
                raise ValueError(f"the picture's shape does not fit the arena of {arena.width:g} x {arena.length:g} cm")
        self.folder.mkdir(parents=True, exist_ok=True)
        for old in self.folder.glob("arena-picture.*"):
            if Path(picture_path).resolve() != old.resolve():
                old.unlink()
        picture = self.folder / f"arena-picture{Path(picture_path).suffix.lower()}"
        if Path(picture_path).resolve() != picture.resolve():
            shutil.copyfile(picture_path, picture)
        graph = self.folder / "arena-graph.json"
        if Path(graph_path).resolve() != graph.resolve():
            shutil.copyfile(graph_path, graph)
        self.arena, self.picture, self.goal, self._coarse = arena, picture, None, {}
        first = arena.nearest_node((0.0, 0.0), turning=True)     # until it is clicked: the near left corner, facing away
        self.start = None if first is None else (first, 0.0)
        self.save()

    # -- placing --
    @property
    def shown(self):
        """Is there an arena to draw (its goal may still be missing)?"""
        return self.arena is not None and self.start is not None

    @property
    def ready(self):
        return self.arena is not None and self.start is not None and self.goal is not None

    def set_start(self, place, heading):
        """The turning node nearest to an arena place, facing the nearest of the 8 ways to `heading`."""
        node = self.arena.nearest_node(place, turning=True)
        if node is None:
            raise ValueError("the car cannot turn anywhere in this arena")
        self.start = (node, (round(heading / 45.0) * 45.0) % 360.0)
        self.save()

    def set_goal(self, place, dims):
        """Put the goal here; ValueError when it lies outside the arena or leaves no node to release from."""
        x, y = place
        if not (0.0 <= x <= self.arena.width and 0.0 <= y <= self.arena.length):
            raise ValueError("the goal must be inside the arena")
        reach = keepout(_Circle(x, y, GOAL_RADIUS), dims)
        if not any(turn and reach <= math.dist(node, place) <= reach + 25.0 for node, turn in zip(self.arena.nodes, self.arena.turns)):
            raise ValueError("no turning node near enough to release a ball there")
        self.goal = (float(x), float(y))
        self.save()

    # -- the two frames --
    def _here(self):
        node, heading = self.start
        return (*self.arena.nodes[node], heading)

    def to_map(self, place):
        return in_frame(place, self._here())

    def from_map(self, place):
        x, y, heading = self._here()
        fx, fy = forward(heading)
        right, ahead = place
        return x + fx * ahead + fy * right, y + fy * ahead - fx * right

    def heading_to_map(self, heading):
        return heading - self.start[1]

    def work_area(self):
        """The arena with the free floor round it, as the rectangle the car must keep to."""
        out = self.arena.outside
        x, y = self.to_map((self.arena.width / 2.0, -out + START_IN_CM))
        return WorkArea(x, y, self.heading_to_map(0.0), self.arena.length + 2 * out, self.arena.width + 2 * out)

    def contains(self, map_place):
        """Is this map place on the arena itself?"""
        x, y = self.from_map(map_place)
        return -1e-6 <= x <= self.arena.width + 1e-6 and -1e-6 <= y <= self.arena.length + 1e-6

    def goal_map(self):
        return self.to_map(self.goal)

    def obstacles_map(self):
        return [[self.to_map(corner) for corner in polygon] for polygon in self.arena.obstacles]

    def box_heading(self):
        """The way side A of the goal box faces on the map: toward the start."""
        return heading_to(self.goal_map(), (0.0, 0.0))

    # -- the graphs --
    def coarse(self):
        if self.spacing not in self._coarse:
            self._coarse[self.spacing] = arena_map.coarse(self.arena, self.spacing)
        return self._coarse[self.spacing]

    def goal_banned(self, graph, dims):
        """The nodes the car must not stand at because of the goal."""
        if self.goal is None:
            return set()
        reach = keepout(_Circle(*self.goal, GOAL_RADIUS), dims) + CLAMP_SPARE_CM       # a turn there must not dip into it
        return {i for i, node in enumerate(graph.nodes) if math.dist(node, self.goal) < reach}

    def search_points(self, method=None):
        """([map places to search from, in order], [can the car turn round there?], total cm) on the coarse graph. Only places the
        car can turn right round at are searched from: at the others it may only drive straight through."""
        graph = self.coarse()
        banned = self.goal_banned(graph, self._dims)
        edges = {e: cm for e, cm in graph.edges.items() if not banned & set(e)}
        graph = arena_map.ArenaMap(graph.width, graph.length, graph.nodes, graph.turns, edges, graph.obstacles, graph.spacing,
                                   graph.outside)
        start = min((i for i in range(len(graph.nodes)) if i not in banned and graph.turns[i]),
                    key=lambda i: math.dist(graph.nodes[i], self.arena.nodes[self.start[0]]))
        points = [i for i in range(len(graph.nodes)) if i != start and i not in banned and graph.turns[i]]
        order, cm = arena_route.order(graph, start, points, method or self.method)
        order = [start, *order]
        return [self.to_map(graph.nodes[i]) for i in order], [graph.turns[i] for i in order], cm

    _dims = None

    def use_dims(self, dims):
        self._dims = dims

    def way(self, start, end):
        """The places to drive through, in the map frame, to get from `start` to `end` along the fine graph: only the corners,
        then `end`. None when the graph has no way."""
        fine = self.arena
        banned = self.goal_banned(fine, self._dims)
        free = [i for i in range(len(fine.nodes)) if i not in banned]
        a_place, b_place = self.from_map(start), self.from_map(end)
        if math.dist(a_place, b_place) <= fine.spacing * 1.5:
            return [tuple(end)]
        a = min(free, key=lambda i: math.dist(fine.nodes[i], a_place))
        b = min(free, key=lambda i: math.dist(fine.nodes[i], b_place))
        route = arena_route.astar(fine, a, {b}, banned_nodes=banned, banned_edges=self.struck, forward_only=True)
        if route is None:
            return None
        places = [fine.nodes[i] for i in route.nodes]
        corners = [places[i] for i in range(1, len(places) - 1)
                   if abs((arena_route.heading_of(places[i - 1], places[i]) - arena_route.heading_of(places[i], places[i + 1])
                           + 180.0) % 360.0 - 180.0) > 1.0]
        if places:
            if math.dist(places[0], a_place) > 3.0:
                corners.insert(0, places[0])
            corners.append(places[-1])
        out = [self.to_map(p) for p in corners if math.dist(p, a_place) > 3.0 and math.dist(p, b_place) > 3.0]
        return out + [tuple(end)]


    def strike(self, map_place):
        """Something stands at this map place that the graph does not know of: leave the nearest edge out from now on."""
        x, y = self.from_map(map_place)

        def away(edge):
            (ax, ay), (bx, by) = self.arena.nodes[edge[0]], self.arena.nodes[edge[1]]
            t = max(0.0, min(1.0, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / ((bx - ax) ** 2 + (by - ay) ** 2)))
            return math.hypot(x - ax - (bx - ax) * t, y - ay - (by - ay) * t)

        edge = min(self.arena.edges, key=away)
        self.struck.add(edge)
        return edge


class _Circle:
    def __init__(self, x, y, radius):
        self.x, self.y, self.radius = x, y, radius
