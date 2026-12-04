"""Ways over an arena graph (see arena_map): A* between nodes, and the order the search points are visited in. A route changes
line only at a node where the car can turn right round; elsewhere it carries straight on or reverses. No screen code."""
import heapq
import math
from dataclasses import dataclass

METHODS = {"mst": "MST", "nearest": "Nearest next", "2opt": "Nearest next, then 2-opt", "exact": "Held-Karp"}
EXACT_MOST = 15
GROUP = 11                    # with more points than that, Held-Karp orders them a group at a time
# how the way from one place to another is found
WAYS = {"astar": "A*", "dijkstra": "Dijkstra", "greedy": "Greedy best-first", "bfs": "Breadth-first"}
TURN_CM = 15.0               # a change of line costs as much as driving this far
BACK_FACTOR = 1.6            # and a stretch driven backwards (the camera looks the wrong way) this much per cm


@dataclass
class Route:
    nodes: list              # node ids, the start first
    legs: list               # [(node to drive to, backwards?)]
    cm: float                # length driven


def heading_of(a, b):
    """Degrees, + = left, 0 = +y: the way from place a to place b."""
    return math.degrees(math.atan2(-(b[0] - a[0]), b[1] - a[1]))


def _line(degrees):
    """Which line a heading lies on: the same for a way and its reverse."""
    return round(degrees % 180.0) % 180


def astar(graph, start, goals, heading=None, banned_nodes=(), banned_edges=(), forward_only=False, how="astar"):
    """The cheapest route from node `start` to the nearest of the nodes `goals`; None when there is none. heading: the way the
    car faces now (None: it may set off any way, forward). forward_only: never back up."""
    goals = set(goals) - set(banned_nodes)
    if start in goals:
        return Route([start], [], 0.0)
    if not goals:
        return None
    near = graph.neighbours()
    banned_nodes, banned_edges = set(banned_nodes), {tuple(sorted(e)) for e in banned_edges}

    def left(node):
        return min(math.dist(graph.nodes[node], graph.nodes[g]) for g in goals)

    # a state is (node, the way the car faces there, as whole degrees; None: not fixed yet)
    first = (start, None if heading is None else round(heading) % 360)
    best, came = {first: 0.0}, {}
    hops = {first: 0}
    queue = [(left(start), 0, 0.0, first)]
    count = 0
    while queue:
        _, _, cost, state = heapq.heappop(queue)
        node, facing = state
        if cost > best[state] + 1e-9:
            continue
        if node in goals:
            nodes, legs, length = [node], [], 0.0
            while state in came:
                state, backwards = came[state]
                legs.append((nodes[0], backwards))
                length += graph.edges[tuple(sorted((state[0], nodes[0])))]
                nodes.insert(0, state[0])
            return Route(nodes, legs[::-1], length)
        for other, cm in near[node]:
            if other in banned_nodes or tuple(sorted((node, other))) in banned_edges:
                continue
            way = round(heading_of(graph.nodes[node], graph.nodes[other])) % 360
            choices = []                                      # (way the car then faces, backwards?, turning cost)
            if facing is None:
                choices.append((way, False, 0.0))
            else:
                same_line = min(abs(_line(way) - _line(facing)), 180 - abs(_line(way) - _line(facing))) <= 2
                ahead = abs((way - facing + 180) % 360 - 180) <= 90
                if same_line:
                    choices.append((way if ahead else (way + 180) % 360, not ahead, 0.0))
                if graph.turns[node]:
                    if not (same_line and ahead):
                        choices.append((way, False, TURN_CM))
            for faces, backwards, turning in choices:
                if backwards and forward_only:
                    continue
                following = (other, faces)
                total = cost + cm * (BACK_FACTOR if backwards else 1.0) + turning
                # A* and Dijkstra keep the cheapest way to a state; the other two keep the first one found
                better = total < best.get(following, math.inf) - 1e-9 if how in ("astar", "dijkstra") else following not in best
                if better:
                    best[following] = total
                    came[following] = (state, backwards)
                    count += 1
                    hops[following] = hops[state] + 1
                    first_by = {"astar": total + left(other), "dijkstra": total, "greedy": left(other), "bfs": hops[following]}[how]
                    heapq.heappush(queue, (first_by, count, total, following))
    return None


# ---- the order the search points are visited in --------------------------
def _distances(graph, places):
    """{(a, b): cm along the graph} for every pair of these nodes that has a way."""
    near = graph.neighbours()
    out = {}
    for source in places:
        far = {source: 0.0}
        queue = [(0.0, source)]
        while queue:
            cm, node = heapq.heappop(queue)
            if cm > far[node]:
                continue
            for other, more in near[node]:
                if cm + more < far.get(other, math.inf):
                    far[other] = cm + more
                    heapq.heappush(queue, (cm + more, other))
        for target in places:
            if target in far:
                out[(source, target)] = far[target]
    return out


def _total(d, start, order):
    return sum(d[(a, b)] for a, b in zip([start, *order], order))


def _nearest(d, start, points):
    order, here, left = [], start, set(points)
    while left:
        here = min(left, key=lambda p: (d[(here, p)], p))
        order.append(here)
        left.remove(here)
    return order


def _two_opt(d, start, points):
    order = _nearest(d, start, points)
    improved = True
    while improved:
        improved = False
        for i in range(len(order) - 1):
            for j in range(i + 1, len(order)):
                before = start if i == 0 else order[i - 1]
                old = d[(before, order[i])] + (d[(order[j], order[j + 1])] if j + 1 < len(order) else 0.0)
                new = d[(before, order[j])] + (d[(order[i], order[j + 1])] if j + 1 < len(order) else 0.0)
                if new < old - 1e-6:
                    order[i:j + 1] = order[i:j + 1][::-1]
                    improved = True
    return order


def _mst(d, start, points):
    """Prim's tree over the points, walked depth first from the start, the nearer branch first."""
    children = {start: []}
    left = set(points)
    while left:
        a, b = min(((a, b) for a in children for b in left), key=lambda pair: (d[pair], pair))
        children[a].append(b)
        children[b] = []
        left.remove(b)
    order = []

    def walk(node):
        for child in sorted(children[node], key=lambda c: (d[(node, c)], c)):
            order.append(child)
            walk(child)
    walk(start)
    return order


def _exact(d, start, points):
    """Held-Karp for a path from the start through every point, ending anywhere."""
    n = len(points)
    if n > EXACT_MOST:
        # Exact is out of reach (the work doubles with every point): take the 2-opt order and let Held-Karp reorder one group of
        # it after another. Better than 2-opt or the same, but not the best possible order of all of them.
        rough, out, here = _two_opt(d, start, points), [], start
        for first in range(0, len(rough), GROUP):
            part = _exact(d, here, rough[first:first + GROUP])
            out += part
            here = part[-1]
        return out if _total(d, start, out) < _total(d, start, rough) else rough
    if not n:
        return []
    table = {(1 << i, i): (d[(start, p)], None) for i, p in enumerate(points)}
    for seen in range(1, 1 << n):
        for last in range(n):
            if (seen, last) not in table:
                continue
            cm = table[(seen, last)][0]
            for following in range(n):
                if seen >> following & 1:
                    continue
                key = (seen | 1 << following, following)
                total = cm + d[(points[last], points[following])]
                if key not in table or total < table[key][0]:
                    table[key] = (total, last)
    seen = (1 << n) - 1
    last = min(range(n), key=lambda i: table[(seen, i)][0])
    order = []
    while last is not None:
        order.append(points[last])
        seen, last = seen & ~(1 << last), table[(seen, last)][1]
    return order[::-1]


def order(graph, start, points, method):
    """(the points in the order to visit them, total cm), by one of METHODS. Points with no way from the start are left out."""
    d = _distances(graph, [start, *points])
    points = [p for p in points if p != start and (start, p) in d]
    chosen = {"mst": _mst, "nearest": _nearest, "2opt": _two_opt, "exact": _exact}[method](d, start, points)
    return chosen, _total(d, start, chosen)
