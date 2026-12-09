"""A loaded arena with the car's start and the goal placed in it, seen in the path map's frame (the start is at 0, 0 and the car
faces heading 0 there). No screen or Bluetooth code.

Arena places are (x right, y away) as in the graph file; headings are degrees, + = left, 0 = +y, in both frames."""
import json
import math
import shutil
from pathlib import Path

from helpers import arena_map, arena_route
from helpers.goal_area import forward, heading_to, in_frame, keepout
from helpers.sim_world import overlap
from helpers.work_area import START_IN_CM, WorkArea

SPACINGS = (20, 30, 40, 50)
SPACING, METHOD = 30, "2opt"
DROP_RADIUS = 2.0                  # the drop point is a spot, not a box: the car only keeps out of this circle on its way to the goal node
GOAL_RADIUS = 10.0                 # the goal is a node of the graph; this circle round it covers its neighbours
PASS_SPARE_CM = 0.5               # the car may drive past the goal circle with this much to spare
DROP_MOST_CM = 80.0                # a drop point outside the arena is at most this far from the goal node
LINE_UP_CM = 11.0                 # a release place is driven onto from at least this far behind it, straight at the goal
RELEASE_SPARE_CM = 1.0            # the car stops about this much off: a turn after releasing must not dip into the circle

class ArenaSite:
    def __init__(self, folder):
        """folder: where the picture, the graph and the choices are kept."""
        self.folder = Path(folder)
        self.arena = None
        self.picture = None                 # path of the picture, or None
        self.start = None                   # (arena node id, heading)
        self.goal = None                    # (arena x, y)
        self.drop = None                    # (arena x, y) outside the arena: balls are released there, from the goal node
        self.spacing, self.method = SPACING, METHOD
        self.algorithm = "astar"              # how the way to the goal and back (and between points) is found
        self._coarse = {}
        self.extra = []                     # search points added by hand: (arena x, y) of fine nodes the car can turn at
        self.struck = set()                 # fine edges something unexpected stood on, in this run
        self.struck_at = []                 # ... and where it stood, in the arena's frame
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
            if data.get("drop") is not None:
                self.drop = (float(data["drop"][0]), float(data["drop"][1]))
            self.extra = [(float(p[0]), float(p[1])) for p in data.get("extra", [])]
            if data.get("spacing") in SPACINGS:
                self.spacing = data["spacing"]
            if data.get("method") in arena_route.METHODS:
                self.method = data["method"]
            if data.get("algorithm") in arena_route.WAYS:
                self.algorithm = data["algorithm"]
        except (OSError, ValueError, TypeError, KeyError, IndexError):
            pass

    def save(self):
        self.folder.mkdir(parents=True, exist_ok=True)
        data = {"start": self.start and list(self.start), "goal": self.goal and list(self.goal), "spacing": self.spacing,
                "method": self.method, "algorithm": self.algorithm, "drop": self.drop and list(self.drop),
                "extra": [list(p) for p in self.extra]}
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
        self.drop = None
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
        """The goal is the node nearest to this arena place; ValueError when it lies outside the arena or the car could not
        release a ball there from any side."""
        x, y = place
        if not (0.0 <= x <= self.arena.width and 0.0 <= y <= self.arena.length):
            raise ValueError("the goal must be inside the arena")
        before, drop = self.goal, self.drop
        self.drop = None
        self.use_dims(dims)
        self.goal = self.arena.nodes[self.arena.nearest_node(place)]
        if not self.release_places():
            self.goal, self.drop = before, drop
            raise ValueError("the car cannot get in line to release a ball at that node from any side")
        self.save()

    def set_drop(self, place, dims):
        """A place outside the arena to release balls at, driven to straight from the goal node. A place inside the arena takes
        it away again. ValueError when it cannot be."""
        if self.goal is None:
            raise ValueError("set the goal node first")
        x, y = place
        if 0.0 <= x <= self.arena.width and 0.0 <= y <= self.arena.length:
            self.drop = None
        else:
            self.use_dims(dims)
            before, self.drop = self.drop, (float(x), float(y))
            far = math.dist(self.drop, self.goal)
            least = math.ceil(self.stop_short())
            if not least <= far <= DROP_MOST_CM:
                self.drop = before
                raise ValueError(f"it is {far:.0f} cm from the goal node: it must be {least} to {DROP_MOST_CM:.0f} cm")
        self.save()

    def circle(self):
        """Where the circle the car keeps out of is: round the drop point when there is one, else round the goal node."""
        return self.drop or self.goal

    def circle_radius(self):
        return DROP_RADIUS if self.drop is not None else GOAL_RADIUS

    def circle_map(self):
        return self.to_map(self.circle())

    # -- releasing: the car stops short of the goal node, in line with it, and the claw reaches into the circle --
    def stop_short(self):
        """How far from the goal node the car's turning point stops to release."""
        return keepout(_Circle(*self.circle(), self.circle_radius()), self._dims) + RELEASE_SPARE_CM

    def _release_spots(self):
        """[(arena place, the node to drive onto the line from)] on the eight lines into the goal node that the car can use."""
        if self.goal is None or self._dims is None or self.drop is not None:
            return []
        gx, gy = self.goal
        short, spacing = self.stop_short(), self.arena.spacing
        dims = self._dims
        solid = [[tuple(corner) for corner in polygon] for polygon in self.arena.obstacles]
        out = []
        for turn in range(8):
            ux, uy = forward(45.0 * turn)
            place = (gx + ux * short, gy + uy * short)
            behind = [i for i, (x, y) in enumerate(self.arena.nodes)
                      if self.arena.turns[i] and abs((x - gx) * uy - (y - gy) * ux) < 0.5
                      and short + LINE_UP_CM <= (x - gx) * ux + (y - gy) * uy <= short + LINE_UP_CM + 3 * spacing]
            if not behind:
                continue
            entry = min(behind, key=lambda i: math.dist(self.arena.nodes[i], self.goal))
            far = math.dist(self.arena.nodes[entry], self.goal)
            long, wide = dims.length / 2.0 + 1.0, dims.width / 2.0 + 1.0
            body = [(gx + ux * d + uy * s * wide, gy + uy * d - ux * s * wide)
                    for d, s in ((short - long, 1), (short - long, -1), (far + long, -1), (far + long, 1))]
            low, high = -self.arena.outside, self.arena.outside
            if any(not (low <= x <= self.arena.width + high and low <= y <= self.arena.length + high) for x, y in body):
                continue
            if any(overlap(body, polygon) for polygon in solid):
                continue
            out.append((place, entry))
        return out

    def release_places(self):
        """[(x, y, heading)] in the map frame: where the car can stand to release, facing the goal node."""
        if self.start is None:
            return []
        if self.drop is not None:                # the goal node itself, facing the drop point
            node = self.to_map(self.goal)
            return [(*node, heading_to(node, self.to_map(self.drop)))]
        goal = None if self.goal is None else self.to_map(self.goal)
        return [(*self.to_map(place), heading_to(self.to_map(place), goal)) for place, _ in self._release_spots()]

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
        """The nodes the car must not even drive through because of the goal circle."""
        if self.goal is None:
            return set()
        reach = self.circle_radius() + dims.width / 2.0 + PASS_SPARE_CM
        return {i for i, node in enumerate(graph.nodes) if math.dist(node, self.circle()) < reach}

    def with_goal(self, graph):
        """The graph as the goal leaves it: edges into or past the goal circle gone, and no turning where a turn would sweep it."""
        if self.goal is None or self._dims is None:
            return graph
        gx, gy = self.circle()
        reach = self.circle_radius() + self._dims.width / 2.0 + PASS_SPARE_CM

        def passes(edge):
            (ax, ay), (bx, by) = graph.nodes[edge[0]], graph.nodes[edge[1]]
            t = max(0.0, min(1.0, ((gx - ax) * (bx - ax) + (gy - ay) * (by - ay)) / ((bx - ax) ** 2 + (by - ay) ** 2)))
            return math.hypot(gx - ax - (bx - ax) * t, gy - ay - (by - ay) * t) >= reach

        turning = self.stop_short() + 0.5            # (a turn at exactly that distance dips a corner into the circle)
        return arena_map.ArenaMap(graph.width, graph.length, graph.nodes,
                                  [turn and math.dist(node, (gx, gy)) >= turning for node, turn in zip(graph.nodes, graph.turns)],
                                  {e: cm for e, cm in graph.edges.items() if passes(e)}, graph.obstacles, graph.spacing,
                                  graph.outside)

    def search_points(self, method=None):
        """([map places to search from, in order], [can the car turn round there?], total cm) on the coarse graph. Only places the
        car can turn right round at are searched from: at the others it may only drive straight through."""
        graph = self.with_goal(self.coarse())
        usable = [i for i in range(len(graph.nodes)) if graph.turns[i]]
        start = min(usable, key=lambda i: math.dist(graph.nodes[i], self.arena.nodes[self.start[0]]))
        order, cm = arena_route.order(graph, start, [i for i in usable if i != start], method or self.method)
        order = [start, *order]
        places = [graph.nodes[i] for i in order]
        for spot in self.extra:
            if any(math.dist(spot, p) < 1.0 for p in places):
                continue
            at = min(range(1, len(places) + 1), key=lambda k: math.dist(places[k - 1], spot)
                     + (math.dist(spot, places[k]) - math.dist(places[k - 1], places[k]) if k < len(places) else 0.0))
            cm += math.dist(places[at - 1], spot) + (math.dist(spot, places[at]) - math.dist(places[at - 1], places[at])
                                                      if at < len(places) else 0.0)
            places.insert(at, spot)
        return [self.to_map(p) for p in places], [True for _ in places], cm

    NEAR_NODE_CM = 8.0

    def toggle_search_point(self, place):
        """Add (or, when already added, take away) a search point at the fine node nearest the arena place. Returns
        (message, arena place). ValueError when the car cannot turn there."""
        graph = self.with_goal(self.arena)
        i = min(range(len(graph.nodes)), key=lambda k: math.dist(graph.nodes[k], place))
        node = graph.nodes[i]
        if math.dist(node, place) > self.NEAR_NODE_CM:
            raise ValueError(f"no graph node near x {place[0]:g}, y {place[1]:g} (nearest is x {node[0]:g}, y {node[1]:g})")
        for spot in self.extra:
            if math.dist(spot, node) < 1.0:
                self.extra.remove(spot)
                self.save()
                return f"Search point at x {node[0]:g}, y {node[1]:g} removed", node
        if not graph.turns[i]:
            raise ValueError(f"the car cannot turn round at x {node[0]:g}, y {node[1]:g} (an obstacle or the goal is too close)")
        self.extra.append((float(node[0]), float(node[1])))
        self.save()
        return f"Search point added at x {node[0]:g}, y {node[1]:g}", node

    _dims = None

    def use_dims(self, dims):
        self._dims = dims

    def _clear(self, a, b):
        """Can the car drive straight from arena place a to b without its body meeting an obstacle?"""
        length = math.dist(a, b)
        if length < 1e-6:
            return True
        dims = self._dims
        ux, uy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
        long, wide = dims.length / 2.0, dims.width / 2.0 + 1.0
        body = [(a[0] + ux * d + uy * s * wide, a[1] + uy * d - ux * s * wide)
                for d, s in ((-long, 1), (-long, -1), (length + long, -1), (length + long, 1))]
        return not any(overlap(body, [tuple(c) for c in polygon]) for polygon in self.arena.obstacles)

    def _entry(self, graph, free, place):
        """The nearest node with a clear straight line to the place; the nearest one when none has."""
        near = sorted(free, key=lambda i: math.dist(graph.nodes[i], place))
        return next((i for i in near[:40] if self._clear(graph.nodes[i], place)), near[0])

    STRUCK_CM = 28.0                    # keep the car's middle this far from the point seen: its depth is unknown

    def clear_struck(self):
        """What stood in the way may have gone: use everything again."""
        self.struck.clear()
        self.struck_at.clear()

    def _passes_struck(self, start, places):
        """Would driving from `start` through `places` (arena frame) take the car closer to something unexpected than it may?
        Driving away from one it already stands by is allowed."""
        for a, b in zip([start, *places], places):
            dx, dy = b[0] - a[0], b[1] - a[1]
            long = dx * dx + dy * dy
            for x, y in self.struck_at:
                t = 0.0 if long == 0 else max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / long))
                near = math.hypot(x - a[0] - dx * t, y - a[1] - dy * t)
                if near < self.STRUCK_CM and near < math.dist(a, (x, y)) - 1.0:
                    return True
        return False

    def way(self, start, end):
        """The places to drive through, in the map frame, to get from `start` to `end` along the fine graph: only the corners,
        then `end`. None when the graph has no way."""
        fine = self.with_goal(self.arena)
        banned = set() if self.goal is None else self.goal_banned(fine, self._dims)
        free = [i for i in range(len(fine.nodes)) if i not in banned]
        a_place, b_place = self.from_map(start), self.from_map(end)
        for place, entry in self._release_spots():           # a release place: get in line first, then straight at the goal
            if math.dist(place, b_place) < 1.0 and math.dist(a_place, fine.nodes[entry]) > 3.0 \
                    and math.dist(a_place, place) > math.dist(place, fine.nodes[entry]) - 3.0:
                to_line = self.way(start, self.to_map(fine.nodes[entry]))
                return None if to_line is None else to_line + [tuple(end)]
        if math.dist(a_place, b_place) <= fine.spacing * 1.5 and self._clear(a_place, b_place) \
                and not self._passes_struck(a_place, [b_place]):
            return [tuple(end)]
        a = self._entry(fine, free, a_place)                  # nodes it can get to and from straight, without brushing anything
        b = self._entry(fine, free, b_place)
        route = arena_route.astar(fine, a, {b}, banned_nodes=banned, banned_edges=self.struck, forward_only=True,
                                   how=self.algorithm)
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
        out += [tuple(end)]
        return None if self._passes_struck(a_place, [self.from_map(p) for p in out]) else out


    def strike(self, map_place):
        """Something stands at this map place that the graph does not know of: from now on leave out the nearest edge, and every
        edge that passes too close for the car's body."""
        x, y = self.from_map(map_place)

        def away(edge):
            (ax, ay), (bx, by) = self.arena.nodes[edge[0]], self.arena.nodes[edge[1]]
            t = max(0.0, min(1.0, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / ((bx - ax) ** 2 + (by - ay) ** 2)))
            return math.hypot(x - ax - (bx - ax) * t, y - ay - (by - ay) * t)

        edge = min(self.arena.edges, key=away)
        self.struck.add(edge)
        self.struck.update(other for other in self.arena.edges if away(other) < self.STRUCK_CM)
        self.struck_at.append((x, y))
        return edge


class _Circle:
    def __init__(self, x, y, radius):
        self.x, self.y, self.radius = x, y, radius
