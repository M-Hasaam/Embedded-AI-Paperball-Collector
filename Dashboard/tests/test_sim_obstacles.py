"""Rectangles on the pretend floor: what the pretend sensors and camera make of them."""
import math
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers.sim_camera import SimCamera, detections  # noqa: E402
from helpers.sim_world import SimWorld  # noqa: E402
from helpers.work_area import WorkArea  # noqa: E402


class SimObstacleTest(unittest.TestCase):
    def setUp(self):
        self.w = SimWorld(perfect=True)
        self.w.add_obstacle((-20.0, 64.0), (20.0, 80.0))               # 50 cm past the ultrasonic sensor

    def test_the_sensors_read_its_near_face(self):
        self.assertEqual(self.w.distance_text(), "50.0")
        self.w.balls = [[0.0, 40.0]]                                    # a nearer ball first
        self.assertEqual(self.w.distance_text(), "26.0")
        self.w.balls = []
        self.w.command("H2 150")
        self.assertEqual(self.w.tof_text(), "420")

    def test_one_beside_the_way_is_not_read(self):
        self.w.obstacles = []
        self.w.add_obstacle((30.0, 40.0), (60.0, 60.0))
        self.assertEqual(self.w.distance_text(), "-1")

    def test_a_ball_behind_it_is_not_seen(self):
        self.w.balls = [[0.0, 100.0], [18.0, 60.0]]                   # one behind it, one in front and to the side
        found = detections(self.w, random.Random(1))
        self.assertEqual(len(found), 1)
        self.assertGreater(self.w.distance_text(), "0")

    def test_it_is_drawn_in_the_picture(self):
        picture = SimCamera(self.w).snapshot()[1]
        r, g, b = (int(v) for v in picture[int((0.25 + 7.7 / 46) * 480) - 20, 320])
        self.assertGreater(r, g + 30)

    def test_running_into_it_is_noticed(self):
        self.assertFalse(self.w.touched)
        self.w.command("M40 100 3")
        self.w.step(3.0)
        self.assertFalse(self.w.touched)                               # the front is at 57
        self.w.command("M20 100 3")
        self.w.step(3.0)
        self.assertTrue(self.w.touched)

    def test_temporary_obstacles_are_sensed_and_removed_separately(self):
        w = SimWorld(perfect=True)
        w.add_temp_obstacle((-15.0, 54.0), (15.0, 70.0))               # 40 cm past the ultrasonic sensor
        self.assertEqual(w.obstacles, [])
        self.assertEqual(len(w.temp_obstacles), 1)
        self.assertEqual(w.distance_text(), "40.0")
        self.assertEqual(w.temp_obstacle_at((0.0, 60.0)), 0)
        self.assertIsNone(w.obstacle_at((0.0, 60.0)))
        w.balls = [[0.0, 90.0]]
        self.assertEqual(detections(w, random.Random(1)), [])           # hidden behind the temp obstacle
        w.command("M45 100 3")
        w.step(3.0)
        self.assertTrue(w.touched)
        picture = SimCamera(w).snapshot()[1]
        self.assertGreater(picture.shape[0], 0)                         # rendered cleanly without error

    def test_leaving_the_area_is_noticed(self):
        w = SimWorld(perfect=True)
        w.area = WorkArea()
        w.command("M-10 100 3")
        w.step(2.0)
        self.assertFalse(w.left_area)
        w.command("M-10 100 3")
        w.step(2.0)
        self.assertTrue(w.left_area)

    def test_it_can_be_found_and_turns_with_the_map(self):
        self.assertEqual(self.w.obstacle_at((0.0, 70.0)), 0)
        self.assertIsNone(self.w.obstacle_at((0.0, 90.0)))
        self.w.command("Y-90")
        self.w.step(2.0)
        self.w.rebase()                                                 # facing it from the side now
        self.assertEqual(self.w.obstacle_at((-72.0, 0.0)), 0)
        self.assertFalse(self.w.touched)

    def test_random_ones_keep_clear(self):
        for seed in range(15):
            w = SimWorld(seed=seed)
            w.area = WorkArea()
            w.balls = [[50.0, 200.0]]
            w.place_random_obstacles(3)
            self.assertEqual(len(w.obstacles), 3, seed)
            for corners in w.obstacles:
                for corner in corners:
                    self.assertTrue(w.area.contains(corner), corner)
                self.assertGreater(min(math.hypot(*c) for c in corners), 40.0)
            self.assertIsNone(w.obstacle_at((50.0, 200.0)))
            w.place_random(5)
            self.assertTrue(all(w.obstacle_at(b) is None for b in w.balls))


if __name__ == "__main__":
    unittest.main()
