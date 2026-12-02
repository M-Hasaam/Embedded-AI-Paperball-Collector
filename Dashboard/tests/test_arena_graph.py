"""The grid graph over the arena floor, checked with the car's own shape: 35 x 16 cm and 3 cm to spare."""
import json
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers.arena_graph import build_graph, export  # noqa: E402

TURN = math.hypot(17.5, 8) + 3          # how far a corner of the car reaches when it turns, with the spare


def box(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def ends(graph):
    return {(graph.nodes[a], graph.nodes[b]) for a, b, _ in graph.edges}


class OpenFloor(unittest.TestCase):
    def setUp(self):
        self.graph = build_graph(180, 300, [], outside=0)               # the tape against walls

    def test_the_grid_is_centred_with_the_cars_side_inside_the_border(self):
        xs = sorted({x for x, _ in self.graph.nodes})
        self.assertEqual((xs[0], xs[-1]), (20, 160))

    def test_the_nose_never_leaves_the_area(self):
        self.assertIn(((20, 40), (20, 60)), ends(self.graph))           # along the side: only the width counts
        self.assertNotIn(((20, 40), (40, 40)), ends(self.graph))        # heading at the side: x -0.5 is outside
        self.assertIn(((40, 40), (60, 40)), ends(self.graph))

    def test_turning_needs_room_for_the_corners(self):
        for (x, y), turn in zip(self.graph.nodes, self.graph.turns):
            self.assertEqual(turn, min(x, 180 - x, y, 300 - y) >= TURN)
        self.assertTrue(any(self.graph.turns) and not all(self.graph.turns))

    def test_4_directions_has_no_diagonals(self):
        graph = build_graph(180, 300, [], directions=4)
        self.assertEqual({length for _, _, length in graph.edges}, {20})
        with self.assertRaises(ValueError):
            build_graph(180, 300, [], directions=6)


class OpenBorder(unittest.TestCase):
    def test_with_free_space_outside_the_border_stops_nothing(self):
        graph = build_graph(180, 300, [], spacing=10)
        self.assertTrue(all(graph.turns))
        self.assertFalse(graph.blocked)

    def test_a_little_space_is_enough_only_where_the_body_fits_in_it(self):
        graph = build_graph(180, 300, [], outside=1)                    # outer nodes are 20 cm in: 21 < 22.2
        self.assertTrue(any(graph.turns) and not all(graph.turns))
        with self.assertRaises(ValueError):
            build_graph(180, 300, [], outside=-1)


class Obstacles(unittest.TestCase):
    def test_driving_towards_one_stops_where_the_nose_would_hit(self):
        graph = build_graph(180, 300, [box(60, 150, 140, 190)])
        # column x 100 meets the box from below: the nose reaches 20.5 cm past the node
        self.assertIn(((100, 100), (100, 120)), ends(graph))
        self.assertNotIn(((100, 120), (100, 140)), ends(graph))

    def test_passing_beside_one_only_needs_the_width(self):
        graph = build_graph(180, 300, [box(112, 100, 140, 200)])        # 12 cm right of column x 100
        self.assertIn(((100, 140), (100, 160)), ends(graph))
        self.assertNotIn(((80, 140), (100, 140)), ends(graph))          # ...but heading at it from the side does not fit
        self.assertFalse(graph.turns[graph.nodes.index((100, 140))])    # and there is no turning there

    def test_a_node_the_car_can_not_use_is_left_out(self):
        graph = build_graph(180, 300, [box(60, 130, 120, 170)])
        self.assertIn((80, 140), graph.blocked)
        used = {i for a, b, _ in graph.edges for i in (a, b)}
        self.assertEqual(used, set(range(len(graph.nodes))))

    def test_a_diagonal_is_checked_with_the_car_turned_that_way(self):
        peg = box(88, 108, 92, 112)
        self.assertNotIn(((80, 100), (100, 120)), ends(build_graph(180, 300, [peg])))

    def test_a_longer_car_fits_fewer_places(self):
        obstacles = [box(60, 130, 120, 170)]
        self.assertLess(len(build_graph(180, 300, obstacles, car_length=80).edges),
                        len(build_graph(180, 300, obstacles).edges))


class Export(unittest.TestCase):
    def test_it_survives_json_and_describes_itself(self):
        wall = box(70, 130, 110, 170)
        graph = build_graph(180, 300, [wall])
        settings = {"spacing": 20, "car_length": 35, "car_width": 16, "spare": 3, "directions": 8}
        data = json.loads(json.dumps(export(graph, 180, 300, settings, [wall])))
        self.assertEqual((data["format"], data["settings"]), ("arena-graph/2", settings))
        self.assertEqual(data["obstacles"], [[list(corner) for corner in wall]])
        self.assertEqual([n["turn"] for n in data["nodes"]], graph.turns)
        self.assertEqual(len(data["edges"]), len(graph.edges))


class Arguments(unittest.TestCase):
    def test_nonsense_sizes_are_refused(self):
        for wrong in ({"spacing": 0}, {"spacing": 1}, {"car_length": 0}, {"car_width": -1}, {"spare": -1}):
            with self.assertRaises(ValueError):
                build_graph(180, 300, [], **wrong)


if __name__ == "__main__":
    unittest.main()
