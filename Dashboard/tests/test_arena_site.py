"""An arena with its start and goal, in the path map's frame."""
import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers.arena_site import ArenaSite  # noqa: E402
from helpers.car_dims import CarDims  # noqa: E402

GRAPH = Path(__file__).resolve().parent / "arena" / "arena-graph.json"


class ArenaSiteTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.dir = Path(self.tmp.name)
        (self.dir / "p.png").write_bytes(b"x")
        self.site = ArenaSite(self.dir / "site")
        self.site.use_dims(CarDims(length=34.0, width=16.0))
        self.site.load(self.dir / "p.png", GRAPH, (540, 900))
        self.site.set_start((20.0, 18.0), 7.0)                    # snaps to the node (15, 15), facing 0
        self.site.set_goal((90.0, 210.0), CarDims(length=34.0, width=16.0))

    def test_the_start_is_the_origin_of_the_map_and_the_frames_go_both_ways(self):
        self.assertEqual(self.site.to_map(self.site.arena.nodes[self.site.start[0]]), (0.0, 0.0))
        for place in ((15.0, 15.0), (100.0, 250.0), (0.0, 0.0)):
            back = self.site.from_map(self.site.to_map(place))
            self.assertAlmostEqual(math.dist(back, place), 0.0, places=6)

    def test_a_start_facing_right_turns_the_whole_arena(self):
        self.site.set_start((15.0, 15.0), -90.0)
        x, y = self.site.to_map((75.0, 15.0))                     # 60 cm to the arena's right = straight ahead of the car
        self.assertAlmostEqual(x, 0.0, places=6)
        self.assertAlmostEqual(y, 60.0, places=6)

    def test_it_is_kept_and_read_again(self):
        again = ArenaSite(self.dir / "site")
        self.assertTrue(again.ready)
        self.assertEqual((again.start, again.goal, again.spacing, again.method), (self.site.start, self.site.goal, 30, "2opt"))

    def test_the_work_area_is_the_picture_with_the_free_floor_round_it(self):
        area = self.site.work_area()
        for corner in ((-25.0, -25.0), (205.0, 325.0)):
            self.assertTrue(area.contains(self.site.to_map(corner), -0.01), corner)
        self.assertFalse(area.contains(self.site.to_map((220.0, 100.0))))

    def test_a_picture_of_another_shape_is_refused(self):
        with self.assertRaises(ValueError):
            self.site.load(self.dir / "p.png", GRAPH, (900, 540))
        self.assertTrue(self.site.ready)                          # the old one stays

    def test_the_goal_is_the_nearest_node_and_it_is_released_at_from_short_of_it_in_line(self):
        dims = CarDims(length=34.0, width=16.0)
        self.site.use_dims(dims)
        self.assertIn(self.site.goal, self.site.arena.nodes)
        self.assertLessEqual(math.dist(self.site.goal, (90.0, 210.0)), 7.1)
        goal = self.site.to_map(self.site.goal)
        places = self.site.release_places()
        self.assertTrue(places)
        for x, y, heading in places:
            self.assertAlmostEqual(math.dist((x, y), goal), self.site.stop_short(), places=6)
            reach = (x - math.sin(math.radians(heading)) * dims.claw, y + math.cos(math.radians(heading)) * dims.claw)
            self.assertLess(math.dist(reach, goal), 10.0)                 # the ball lands in the circle
            way = self.site.way((0.0, 0.0), (x, y))
            self.assertIsNotNone(way)

    def test_a_goal_off_the_arena_is_refused(self):
        with self.assertRaises(ValueError):
            self.site.set_goal((400.0, 20.0), CarDims())

    def test_search_points_are_on_the_floor_and_every_method_gives_them_all(self):
        counts = set()
        for method in ("mst", "nearest", "2opt"):
            places, turns, cm = self.site.search_points(method)
            self.assertEqual(len(places), len(turns))
            self.assertTrue(all(self.site.contains(p) for p in places))
            self.assertGreater(cm, 500.0)
            counts.add(len(places))
        self.assertEqual(len(counts), 1)

    def test_a_way_goes_round_the_obstacles_along_the_graph(self):
        start, end = self.site.to_map((15.0, 145.0)), self.site.to_map((165.0, 285.0))
        way = self.site.way(start, end)
        self.assertEqual(way[-1], end)
        points = [start, *way]
        for a, b in zip(points, points[1:]):
            for k in range(21):
                x, y = self.site.from_map((a[0] + (b[0] - a[0]) * k / 20, a[1] + (b[1] - a[1]) * k / 20))
                self.assertFalse(128 < x < 169 and 183 < y < 237, (x, y))        # obstacle 1


if __name__ == "__main__":
    unittest.main()
