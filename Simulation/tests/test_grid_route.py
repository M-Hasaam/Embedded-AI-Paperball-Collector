import itertools
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from grid_route import GOAL, START, RouteBrain, all_edges, edge, edge_name, name  # noqa: E402


def named(pair):
    """edge("AB") -> the edge between the points called A and B."""
    nodes = {name((col, row)): (col, row) for col in range(3) for row in range(3)}
    return edge(nodes[pair[0]], nodes[pair[1]])


def drive(brain, obstacles, limit=100):
    """Let the brain drive a world with these obstacles until it arrives or gives up; returns what it said."""
    said = []
    for _ in range(limit):
        move = brain.next_move()
        if move is None:
            return said
        said.append(brain.report(edge(brain.node, move.to) in obstacles))
    raise AssertionError("it never finished:\n" + "\n".join(said))


def route_exists(obstacles):
    seen, queue = {START}, [START]
    while queue:
        here = queue.pop()
        for pair in all_edges():
            if here in pair and pair not in obstacles:
                (there,) = pair - {here}
                if there not in seen:
                    seen.add(there)
                    queue.append(there)
    return GOAL in seen


class GridTest(unittest.TestCase):
    def test_a_3x3_grid_has_twelve_edges_and_points_a_to_i(self):
        self.assertEqual(len(all_edges()), 12)
        self.assertEqual((name(START), name(GOAL)), ("A", "I"))
        self.assertEqual(edge_name(named("BA")), "A-B")

    def test_with_nothing_in_the_way_it_takes_a_shortest_route(self):
        brain = RouteBrain()
        self.assertEqual(len(brain.next_move().route), 5)             # five points, four edges
        said = drive(brain, set())
        self.assertTrue(brain.arrived)
        self.assertEqual((brain.node, brain.moves), (GOAL, 4))
        self.assertIn("reached the goal", said[-1])


class PenaltyTest(unittest.TestCase):
    def test_a_blocked_edge_gets_a_penalty_and_is_not_thrown_away(self):
        brain = RouteBrain()
        first = edge(brain.node, brain.next_move().to)
        said = brain.report(True)
        self.assertEqual(brain.node, START)                           # it comes back to where it was
        self.assertEqual(brain.suspects, {first: 1})
        self.assertEqual(brain.permanent, set())
        self.assertEqual(brain.penalty(first), -1)
        self.assertIn("-1", said)

    def test_it_takes_another_route_even_a_longer_one_before_trying_the_blocked_edge(self):
        brain = RouteBrain()
        brain.suspects = {named("HI"): 1, named("AD"): 2}
        move = brain.next_move()
        self.assertIsNone(move.retry)
        used = {edge(a, b) for a, b in zip(move.route, move.route[1:])}
        self.assertFalse(used & set(brain.suspects))
        self.assertEqual(move.route[-1], GOAL)

    def test_when_every_route_is_blocked_it_tries_the_first_blocked_edge_again(self):
        brain = RouteBrain()
        first = edge(brain.node, brain.next_move().to)
        brain.report(True)
        second = edge(brain.node, brain.next_move().to)
        brain.report(True)
        self.assertNotEqual(first, second)                            # A has only two edges: both are now blocked
        move = brain.next_move()
        self.assertEqual(move.retry, first)
        self.assertEqual(edge(brain.node, move.to), first)

    def test_a_temporary_obstacle_that_has_gone_lets_it_through_and_loses_its_penalty(self):
        brain = RouteBrain()
        obstacles = {named("AB"), named("AD")}
        for _ in range(2):
            brain.next_move()
            brain.report(True)
        move = brain.next_move()                                      # the retry of the first one
        said = brain.report(False)                                    # ... which has been taken away
        self.assertNotIn(move.retry, brain.suspects)
        self.assertIn("clear now", said)
        obstacles.discard(move.retry)
        drive(brain, obstacles)
        self.assertTrue(brain.arrived)
        self.assertEqual(brain.permanent, set())

    def test_blocked_again_is_a_permanent_obstacle_then_the_next_oldest_is_tried(self):
        brain = RouteBrain()
        for _ in range(2):
            brain.next_move()
            brain.report(True)
        first, second = sorted(brain.suspects, key=brain.suspects.get)
        self.assertEqual(brain.next_move().retry, first)
        said = brain.report(True)
        self.assertIn("permanent obstacle understood", said)
        self.assertEqual(brain.permanent, {first})
        self.assertNotIn(first, brain.suspects)
        self.assertIsNone(brain.penalty(first))
        self.assertEqual(brain.next_move().retry, second)
        brain.report(True)
        self.assertIsNone(brain.next_move())
        self.assertTrue(brain.stuck)
        self.assertFalse(brain.arrived)

    def test_it_drives_to_the_oldest_blocked_edge_that_could_open_a_way(self):
        brain = RouteBrain()
        # D-E is the oldest block, but both its ends can be reached anyway: trying it again would open nothing
        brain.suspects = {named("DE"): 1, named("HI"): 2, named("FI"): 3}
        move = brain.next_move()
        self.assertEqual(move.retry, named("HI"))
        self.assertEqual(move.route[-2:], [(1, 2), GOAL])             # ... through H to I
        self.assertNotEqual(edge(brain.node, move.to), named("HI"))   # it first has to drive there
        brain.report(False)
        self.assertEqual(brain.suspects[named("HI")], 2)

    def test_back_to_the_start_keeps_what_was_learned(self):
        brain = RouteBrain()
        brain.next_move()
        brain.report(True)
        learned = dict(brain.suspects)
        drive(brain, set(learned))
        brain.back_to_start()
        self.assertEqual((brain.node, brain.arrived, brain.moves), (START, False, 0))
        self.assertEqual(brain.suspects, learned)

    def test_report_needs_a_move_to_report_on(self):
        with self.assertRaises(RuntimeError):
            RouteBrain().report(False)


class EveryLayoutTest(unittest.TestCase):
    def test_all_4096_obstacle_layouts(self):
        edges = all_edges()
        for chosen in itertools.product((False, True), repeat=len(edges)):
            obstacles = {pair for pair, there in zip(edges, chosen) if there}
            brain = RouteBrain()
            drive(brain, obstacles)
            label = sorted(edge_name(pair) for pair in obstacles)
            self.assertEqual(brain.arrived, route_exists(obstacles), label)
            self.assertEqual(brain.stuck, not route_exists(obstacles), label)
            self.assertTrue(brain.permanent <= obstacles, label)      # a clear edge is never called permanent


if __name__ == "__main__":
    unittest.main()
