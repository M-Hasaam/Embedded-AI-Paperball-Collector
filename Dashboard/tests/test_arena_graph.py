"""The grid graph over the arena floor, with nothing on or near an obstacle."""
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers.arena_graph import (ArenaError, astar, astar_waypoints, build_graph, corner_start_node, export, load_graph,
                                 map_arena, mst_tour, nearest_node)  # noqa: E402
from helpers.work_area import WorkArea  # noqa: E402


def box(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def ends(graph):
    return [(graph.nodes[a], graph.nodes[b]) for a, b, _ in graph.edges]


class OpenFloor(unittest.TestCase):
    def setUp(self):
        self.graph = build_graph(180, 300, [], spacing=20, clearance=11)

    def test_the_grid_is_centred_and_stays_clear_of_the_border(self):
        xs = sorted({x for x, _ in self.graph.nodes})
        ys = sorted({y for _, y in self.graph.nodes})
        self.assertEqual((len(xs), len(ys)), (8, 14))
        self.assertEqual((xs[0], xs[-1], ys[0], ys[-1]), (20, 160, 20, 280))

    def test_every_node_joins_its_8_neighbours(self):
        w, h = 8, 14
        straight, diagonal = (w - 1) * h + w * (h - 1), 2 * (w - 1) * (h - 1)
        self.assertEqual(len(self.graph.edges), straight + diagonal)
        self.assertEqual(sorted({round(length, 2) for _, _, length in self.graph.edges}), [20, 28.28])

    def test_4_directions_has_no_diagonals(self):
        graph = build_graph(180, 300, [], spacing=20, clearance=11, directions=4)
        self.assertEqual(len(graph.edges), 7 * 14 + 8 * 13)
        self.assertEqual({length for _, _, length in graph.edges}, {20})
        with self.assertRaises(ValueError):
            build_graph(180, 300, [], directions=6)

    def test_spacing_can_be_changed(self):
        self.assertEqual(len(build_graph(180, 300, [], spacing=30, clearance=11).nodes), 6 * 10)


class Obstacles(unittest.TestCase):
    def test_no_node_within_the_clearance(self):
        graph = build_graph(180, 300, [box(70, 130, 110, 170)], spacing=20, clearance=11)
        for x, y in graph.nodes:
            gap = math.hypot(max(70 - x, 0, x - 110), max(130 - y, 0, y - 170))
            self.assertGreaterEqual(gap, 11)
        self.assertTrue(graph.blocked)

    def test_an_edge_may_not_cross_a_thin_obstacle_between_two_clear_nodes(self):
        wall = box(19.5, 0, 20.5, 300)                      # between the columns at x 10 and x 30
        graph = build_graph(180, 300, [wall], spacing=20, clearance=2)
        self.assertEqual(len(graph.nodes), 9 * 15)          # every node is still clear
        self.assertFalse([1 for a, b in ends(graph) if (a[0] - 20) * (b[0] - 20) < 0])

    def test_a_diagonal_may_not_clip_a_corner(self):
        peg = box(19, 19, 21, 21)                           # the middle of the first grid square
        graph = build_graph(180, 300, [peg], spacing=20, clearance=5)
        self.assertNotIn(((10, 10), (30, 30)), ends(graph))
        self.assertNotIn(((30, 10), (10, 30)), ends(graph))
        self.assertIn(((10, 10), (30, 10)), ends(graph))    # the sides of the square are far enough

    def test_edges_only_name_nodes_that_exist(self):
        graph = build_graph(180, 300, [box(0, 0, 90, 150)], spacing=20, clearance=11)
        self.assertTrue(all(0 <= a < len(graph.nodes) and 0 <= b < len(graph.nodes) for a, b, _ in graph.edges))


class Export(unittest.TestCase):
    def test_it_survives_json_and_describes_itself(self):
        wall = box(70, 130, 110, 170)
        graph = build_graph(180, 300, [wall])
        data = json.loads(json.dumps(export(graph, 180, 300, 20, 11, 8, [wall])))
        self.assertEqual(data["format"], "arena-graph/1")
        self.assertEqual((data["area"], data["settings"]["directions"]), ({"width": 180, "length": 300}, 8))
        self.assertEqual(data["obstacles"], [[list(corner) for corner in wall]])
        self.assertEqual([n["id"] for n in data["nodes"]], list(range(len(graph.nodes))))
        self.assertEqual(len(data["edges"]), len(graph.edges))


class Arguments(unittest.TestCase):
    def test_nonsense_sizes_are_refused(self):
        for spacing, clearance in ((0, 11), (-5, 11), (1, 11), (20, -1)):
            with self.assertRaises(ValueError):
                build_graph(180, 300, [], spacing=spacing, clearance=clearance)


class LoadAndMap(unittest.TestCase):
    def test_loads_exported_file_and_maps_into_work_area(self):
        wall = box(60, 90, 120, 150)
        graph = build_graph(180, 300, [wall], spacing=30, clearance=5)
        payload = export(graph, 180, 300, 30, 5, 8, [wall])
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "arena-graph.json"
            path.write_text(json.dumps(payload), encoding="utf-8")
            loaded = load_graph(path)
        self.assertEqual((loaded.width_cm, loaded.length_cm, len(loaded.obstacles)), (180.0, 300.0, 1))
        self.assertEqual(len(loaded.nodes), len(graph.nodes))
        self.assertEqual(len(loaded.edges), len(graph.edges))
        area = WorkArea(length=loaded.length_cm, width=loaded.width_cm)
        obstacles_map, mapped_graph = map_arena(loaded, area)
        self.assertEqual(obstacles_map[0], [(-30.0, 60.0), (30.0, 60.0), (30.0, 120.0), (-30.0, 120.0)])
        self.assertEqual(len(mapped_graph.nodes), len(loaded.nodes))
        self.assertTrue(all(area.contains(node) for node in mapped_graph.nodes))

    def test_rejects_bad_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            bad = Path(tmp) / "bad.json"
            bad.write_text('{"format": "other"}', encoding="utf-8")
            with self.assertRaises(ArenaError):
                load_graph(bad)
            with self.assertRaises(ArenaError):
                load_graph(Path(tmp) / "missing.json")


class SearchAndPathfinding(unittest.TestCase):
    def test_mst_starts_from_corner_and_visits_every_node(self):
        wall = box(60, 100, 120, 180)
        graph = build_graph(180, 300, [wall], spacing=30, clearance=5)
        start = corner_start_node(graph, (0.0, 0.0))
        self.assertEqual(start, 0)
        mst_edges, walk = mst_tour(graph, start)
        self.assertEqual(walk[0], start)
        self.assertEqual(len(mst_edges), len(graph.nodes) - 1)
        self.assertEqual(set(walk), set(range(len(graph.nodes))))
        edge_set = {(a, b) for a, b, _ in graph.edges} | {(b, a) for a, b, _ in graph.edges}
        for u, v in zip(walk, walk[1:]):
            self.assertIn((u, v), edge_set)

    def test_astar_routes_around_obstacle(self):
        wall = box(60, 100, 120, 200)
        graph = build_graph(180, 300, [wall], spacing=30, clearance=5)
        area = WorkArea(length=300, width=180)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "astar.json"
            path.write_text(json.dumps(export(graph, 180, 300, 30, 5, 8, [wall])), encoding="utf-8")
            obstacles_map, mapped = map_arena(load_graph(path), area)
        self.assertEqual(astar(mapped, 0, 0), [0])
        path_ids, waypoints = astar_waypoints(mapped, (0.0, 20.0), (0.0, 220.0), obstacles_map)
        self.assertIsNotNone(path_ids)
        self.assertTrue(len(waypoints) >= 2)
        self.assertEqual(nearest_node(mapped, (-75.0, -15.0), obstacles_map), 0)

    def test_astar_finds_alternative_path_when_edge_or_mark_blocks_first_route(self):
        graph = build_graph(180, 300, [], spacing=30, clearance=5)
        first_ids, _ = astar_waypoints(graph, (90.0, 15.0), (90.0, 165.0))
        self.assertIsNotNone(first_ids)
        blocked_edge = (first_ids[0], first_ids[1])
        alt_ids, _ = astar_waypoints(graph, (90.0, 15.0), (90.0, 165.0), blocked_edges=[blocked_edge])
        self.assertIsNotNone(alt_ids)
        self.assertNotIn(blocked_edge, list(zip(alt_ids, alt_ids[1:])))
        self.assertNotIn((blocked_edge[1], blocked_edge[0]), list(zip(alt_ids, alt_ids[1:])))
        mid = graph.nodes[first_ids[1]]
        marked_ids, _ = astar_waypoints(graph, (90.0, 15.0), (90.0, 165.0), marks=[[mid[0], mid[1], 0.0]])
        self.assertIsNotNone(marked_ids)
        self.assertNotIn(first_ids[1], marked_ids)


if __name__ == "__main__":
    unittest.main()
