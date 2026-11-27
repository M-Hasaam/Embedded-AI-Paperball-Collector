"""Finding the way across a small grid of points when edges can be blocked, temporarily or for good.

The car stands on a point and the brain tells it which edge to try next. The car (or the simulation) reports whether that edge
was blocked. Nothing here draws or drives: the window (grid_graph.py) uses it, and a real car could use it the same way.

The rules:
  * take the shortest route to the goal over edges that carry no penalty;
  * a blocked edge is not thrown away: it gets a penalty of -1 (the obstacle may be temporary) and other routes are used;
  * when every route is blocked, go back to the edge that was blocked first (of those that could open a way) and try it again;
  * blocked a second time: a permanent obstacle. Then the next oldest is tried;
  * when permanent obstacles cut off every route, there is no way to the goal.
"""
from collections import deque
from dataclasses import dataclass
from typing import Optional

SIZE = 3                     # points along each side
START = (0, 0)               # (column, row): the bottom left corner
GOAL = (SIZE - 1, SIZE - 1)  # the opposite corner
PENALTY = -1                 # what a blocked edge scores


def name(node, size=SIZE):
    """The point's letter: A at the bottom left, then left to right, row by row upwards."""
    return chr(ord("A") + node[1] * size + node[0])


def edge(a, b):
    return frozenset((a, b))


def edge_name(pair, size=SIZE):
    return "-".join(sorted(name(node, size) for node in pair))


def neighbours(node, size=SIZE):
    """The points next to this one: up, right, down, left (this order settles which of two equally short routes is taken)."""
    col, row = node
    for there in ((col, row + 1), (col + 1, row), (col, row - 1), (col - 1, row)):
        if 0 <= there[0] < size and 0 <= there[1] < size:
            yield there


def all_edges(size=SIZE):
    found = []
    for row in range(size):
        for col in range(size):
            for there in neighbours((col, row), size):
                if edge((col, row), there) not in found:
                    found.append(edge((col, row), there))
    return found


@dataclass(frozen=True)
class Move:
    to: tuple                     # the next point: try the edge from where the car is to there
    route: list                   # the whole planned way, from where the car is to the goal
    retry: Optional[frozenset]    # the blocked edge this route goes back to try again; None on a route without penalties


class RouteBrain:
    def __init__(self, size=SIZE, start=START, goal=None):
        self.size, self.start, self.goal = size, start, goal or (size - 1, size - 1)
        self.suspects = {}        # edge blocked once -> its number in the order they were found blocked
        self.permanent = set()    # edges blocked twice
        self._found = 0
        self.back_to_start()

    def back_to_start(self):
        """Put the car on the start again; what it has learned about the edges stays."""
        self.node, self.moves = self.start, 0
        self.arrived, self.stuck = self.node == self.goal, False
        self._pending = None

    def penalty(self, pair):
        """0 for a clean edge, -1 for one that was blocked once, None for a permanent obstacle (never used again)."""
        if pair in self.permanent:
            return None
        return PENALTY if pair in self.suspects else 0

    # -- choosing --
    def _paths(self, source, allowed, avoid=()):
        """Shortest way from `source` to every point it can reach over the allowed edges: {point: [source, ..., point]}."""
        paths, queue = {source: [source]}, deque([source])
        while queue:
            here = queue.popleft()
            for there in neighbours(here, self.size):
                if there not in paths and there not in avoid and allowed(edge(here, there)):
                    paths[there] = paths[here] + [there]
                    queue.append(there)
        return paths

    def next_move(self):
        """The edge to try now, or None when the car has arrived or there is no way left."""
        if self.arrived or self.stuck:
            return None
        clean = self._paths(self.node, lambda e: self.penalty(e) == 0)
        if self.goal in clean:
            self._pending = Move(clean[self.goal][1], clean[self.goal], None)
            return self._pending
        # every route is blocked: of the blocked edges leading out of the part the car can still reach, the oldest one from
        # whose far side the goal can still be hoped for
        for pair in sorted(self.suspects, key=self.suspects.get):
            inside = [node for node in pair if node in clean]
            if len(inside) != 1:
                continue
            (outside,) = pair - {inside[0]}
            onward = self._paths(outside, lambda e: e not in self.permanent, avoid=clean.keys())
            if self.goal in onward:
                route = clean[inside[0]] + onward[self.goal]
                self._pending = Move(route[1], route, pair)
                return self._pending
        self.stuck = True
        return None

    # -- learning --
    def report(self, blocked):
        """What happened on the edge of the last next_move(). Returns a sentence saying what was learned."""
        if self._pending is None:
            raise RuntimeError("report() needs a next_move() first")
        move, self._pending = self._pending, None
        pair = edge(self.node, move.to)
        label = edge_name(pair, self.size)
        if blocked:
            if pair in self.suspects:
                del self.suspects[pair]
                self.permanent.add(pair)
                return f"Edge {label} is blocked again: permanent obstacle understood"
            self._found += 1
            self.suspects[pair] = self._found
            return f"Edge {label} is blocked: penalty {PENALTY} (blocked edge number {self._found}), looking for another way"
        self.node, self.moves = move.to, self.moves + 1
        text = f"Moved to {name(self.node, self.size)}"
        if self.suspects.pop(pair, None) is not None:
            text = f"Edge {label} is clear now (the obstacle was temporary): penalty removed. {text}"
        if self.node == self.goal:
            self.arrived = True
            text += f": reached the goal in {self.moves} moves"
        return text
