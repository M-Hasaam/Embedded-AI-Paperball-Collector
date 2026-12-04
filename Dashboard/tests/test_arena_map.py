"""Reading an arena graph file and cutting the coarse search graph out of it."""
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers import arena_map  # noqa: E402

SUPPLIED = Path(__file__).resolve().parent / "arena" / "arena-graph.json"


def grid(columns, rows, step=10.0, missing=(), turn=lambda c, r: True):
    """A file's dict: a grid with the 4 straight neighbours joined, but for the (c, r) pairs in `missing`."""
    ids = {(c, r): r * columns + c for r in range(rows) for c in range(columns)}
    nodes = [{"id": i, "x": 15.0 + c * step, "y": 15.0 + r * step, "turn": turn(c, r)} for (c, r), i in ids.items()]
    edges = []
    for (c, r), i in ids.items():
        for other in ((c + 1, r), (c, r + 1)):
            if other in ids and ((c, r), other) not in missing:
                edges.append([i, ids[other], step])
    return {"format": "arena-graph/2", "area": {"width": 30 + (columns - 1) * step, "length": 30 + (rows - 1) * step},
            "settings": {"spacing": step, "car_length": 35, "car_width": 16, "spare": 3, "directions": 4, "outside": 25},
            "obstacles": [], "nodes": nodes, "edges": edges}


class LoadTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)

    def write(self, data):
        path = Path(self.tmp.name) / "g.json"
        path.write_text(data if isinstance(data, str) else json.dumps(data), encoding="utf-8")
        return path

    def test_the_supplied_file(self):
        arena = arena_map.load(SUPPLIED)
        self.assertEqual((arena.width, arena.length, arena.spacing, arena.outside), (180.0, 300.0, 10.0, 25.0))
        self.assertEqual((len(arena.nodes), len(arena.edges), len(arena.obstacles)), (342, 1033, 3))

    def test_files_that_are_not_arena_graphs_are_refused_in_plain_words(self):
        bad = grid(3, 3)
        bad["format"] = "something else"
        for data in ("", "[1]", "{}", bad, {**grid(3, 3), "edges": [[0, 99, 10.0]]}, {**grid(3, 3), "nodes": []}):
            with self.assertRaises(ValueError, msg=str(data)[:40]):
                arena_map.load(self.write(data))

    def test_a_coarse_graph_keeps_every_third_place_and_joins_what_is_joined_all_the_way(self):
        arena = arena_map.load(self.write(grid(7, 4, missing={((4, 0), (5, 0))})))
        coarse = arena_map.coarse(arena, 30)
        self.assertEqual(sorted({x for x, _ in coarse.nodes}), [15.0, 45.0, 75.0])
        self.assertEqual(sorted({y for _, y in coarse.nodes}), [15.0, 45.0])
        joined = {frozenset((coarse.nodes[a], coarse.nodes[b])) for a, b in coarse.edges}
        self.assertIn(frozenset(((15.0, 15.0), (45.0, 15.0))), joined)
        self.assertNotIn(frozenset(((45.0, 15.0), (75.0, 15.0))), joined)       # one small piece is missing
        self.assertIn(frozenset(((45.0, 45.0), (75.0, 45.0))), joined)
        self.assertAlmostEqual(coarse.edges[next(iter(coarse.edges))], 30.0)

    def test_a_coarse_node_turns_as_the_fine_one_did(self):
        arena = arena_map.load(self.write(grid(7, 4, turn=lambda c, r: c != 3)))
        coarse = arena_map.coarse(arena, 30)
        for (x, _), turn in zip(coarse.nodes, coarse.turns):
            self.assertEqual(turn, x != 45.0)

    def test_the_supplied_file_at_30_cm_is_the_picture_the_owner_sent(self):
        coarse = arena_map.coarse(arena_map.load(SUPPLIED), 30)
        self.assertEqual(sorted({x for x, _ in coarse.nodes}), [15.0, 45.0, 75.0, 105.0, 135.0, 165.0])
        self.assertEqual(sorted({y for _, y in coarse.nodes}), [15.0 + 30 * i for i in range(10)])
        self.assertTrue(40 <= len(coarse.nodes) <= 52, len(coarse.nodes))

    def test_a_spacing_that_is_no_multiple_is_refused(self):
        arena = arena_map.load(SUPPLIED)
        with self.assertRaises(ValueError):
            arena_map.coarse(arena, 25)


if __name__ == "__main__":
    unittest.main()
