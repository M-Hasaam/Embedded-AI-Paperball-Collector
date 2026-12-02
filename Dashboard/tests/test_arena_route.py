"""A* over an arena graph, with the rule that a route changes line only at a turning node, and the orders of the search points."""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers import arena_map, arena_route  # noqa: E402

SUPPLIED = Path(__file__).resolve().parent / "arena" / "arena-graph.json"


def graph(nodes, joins, no_turn=()):
    edges = {(min(a, b), max(a, b)): math.dist(nodes[a], nodes[b]) for a, b in joins}
    return arena_map.ArenaMap(300.0, 300.0, nodes, [i not in no_turn for i in range(len(nodes))], edges, [], 10.0, 25.0)


# 0 - 1 - 2 in a row along y, and 3 to the right of 1, 4 to the right of 2
ELL = [(0.0, 0.0), (0.0, 10.0), (0.0, 20.0), (10.0, 10.0), (10.0, 20.0)]


class AStarTest(unittest.TestCase):
    def test_the_shortest_way(self):
        g = graph(ELL, [(0, 1), (1, 2), (1, 3), (2, 4), (3, 4)])
        self.assertEqual(arena_route.astar(g, 0, {3}).nodes, [0, 1, 3])

    def test_it_changes_line_only_at_a_turning_node(self):
        g = graph(ELL, [(0, 1), (1, 2), (1, 3), (2, 4), (3, 4)], no_turn={1})
        self.assertEqual(arena_route.astar(g, 0, {3}).nodes, [0, 1, 2, 4, 3])

    def test_no_way_at_all_is_none(self):
        g = graph(ELL, [(0, 1), (1, 3)], no_turn={1})
        self.assertIsNone(arena_route.astar(g, 0, {3}))

    def test_the_way_the_car_faces_counts_it_drives_forward_when_it_can(self):
        g = graph([(0.0, 0.0), (0.0, 40.0)], [(0, 1)])          # (a very short hop is cheaper backed than turned for)
        self.assertEqual(arena_route.astar(g, 0, {1}, heading=0.0).legs, [(1, False)])
        self.assertEqual(arena_route.astar(g, 0, {1}, heading=180.0).legs, [(1, False)])     # it can turn round there
        stuck = graph([(0.0, 0.0), (0.0, 40.0)], [(0, 1)], no_turn={0})
        self.assertEqual(arena_route.astar(stuck, 0, {1}, heading=180.0).legs, [(1, True)])  # it cannot: it backs

    def test_struck_out_edges_and_nodes_are_left_alone(self):
        g = graph(ELL, [(0, 1), (1, 2), (1, 3), (2, 4), (3, 4)])
        self.assertEqual(arena_route.astar(g, 0, {3}, banned_edges={(1, 3)}).nodes, [0, 1, 2, 4, 3])
        self.assertIsNone(arena_route.astar(g, 0, {3}, banned_nodes={1}))

    def test_the_nearest_of_several_goals(self):
        g = graph(ELL, [(0, 1), (1, 2), (1, 3), (2, 4), (3, 4)])
        self.assertEqual(arena_route.astar(g, 0, {4, 2}).nodes[-1], 2)

    def test_already_there(self):
        route = arena_route.astar(graph(ELL, [(0, 1)]), 0, {0})
        self.assertEqual((route.nodes, route.legs, route.cm), ([0], [], 0.0))


class WaysTest(unittest.TestCase):
    def test_every_way_finding_choice_reaches_the_goal_and_the_two_exact_ones_agree(self):
        g = arena_map.load(SUPPLIED)
        routes = {how: arena_route.astar(g, 0, {len(g.nodes) - 1}, forward_only=True, how=how) for how in arena_route.WAYS}
        for how, route in routes.items():
            self.assertIsNotNone(route, how)
            self.assertEqual(route.nodes[-1], len(g.nodes) - 1, how)
        self.assertLessEqual(routes["astar"].cm, routes["greedy"].cm + 1e-6)
        self.assertAlmostEqual(routes["astar"].cm, routes["dijkstra"].cm, delta=15.0)


class OrderTest(unittest.TestCase):
    # a line of places; the start in the middle, two to one side near, one to the other farther
    LINE = [(0.0, 0.0), (10.0, 0.0), (20.0, 0.0), (-15.0, 0.0)]

    def line(self):
        return graph(self.LINE, [(0, 1), (1, 2), (0, 3)])

    def test_every_method_visits_every_point_once_and_never_the_start_again(self):
        g = arena_map.coarse(arena_map.load(SUPPLIED), 30)
        points = list(range(1, len(g.nodes)))
        for method in ("mst", "nearest", "2opt"):
            order, cm = arena_route.order(g, 0, points, method)
            self.assertEqual(sorted(order), points, method)
            self.assertGreater(cm, 0.0)

    def test_nearest_takes_the_closest_each_time_and_the_exact_one_finds_better(self):
        order, cm = arena_route.order(self.line(), 0, [1, 2, 3], "nearest")
        self.assertEqual((order, cm), ([1, 2, 3], 55.0))
        order, cm = arena_route.order(self.line(), 0, [1, 2, 3], "exact")
        self.assertEqual((order, cm), ([3, 1, 2], 50.0))

    def test_two_opt_is_never_longer_than_nearest(self):
        g = arena_map.coarse(arena_map.load(SUPPLIED), 30)
        points = list(range(1, len(g.nodes)))
        self.assertLessEqual(arena_route.order(g, 0, points, "2opt")[1], arena_route.order(g, 0, points, "nearest")[1] + 1e-6)

    def test_held_karp_with_many_points_works_group_by_group_and_is_no_worse_than_2_opt(self):
        g = arena_map.coarse(arena_map.load(SUPPLIED), 30)
        points = list(range(1, len(g.nodes)))
        order, cm = arena_route.order(g, 0, points, "exact")
        self.assertEqual(sorted(order), points)
        self.assertLessEqual(cm, arena_route.order(g, 0, points, "2opt")[1] + 1e-6)

    def test_points_that_cannot_be_reached_are_left_out(self):
        g = graph(self.LINE, [(0, 1)])
        self.assertEqual(arena_route.order(g, 0, [1, 2, 3], "nearest")[0], [1])
        self.assertEqual(arena_route.order(g, 0, [2], "mst"), ([], 0.0))


if __name__ == "__main__":
    unittest.main()
