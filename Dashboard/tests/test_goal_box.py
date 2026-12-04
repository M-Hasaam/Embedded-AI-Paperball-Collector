"""The goal box with an ArUco marker on each side, as the simulation's camera shows it."""
import math
import sys
import unittest
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers import sim_camera  # noqa: E402
from helpers.car_dims import CarDims  # noqa: E402
from helpers.sim_world import BOX_IDS, SimWorld  # noqa: E402

DETECTOR = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))


def seen(world):
    picture = sim_camera.SimCamera(world)._draw()
    _, ids, _ = DETECTOR.detectMarkers(cv2.cvtColor(picture, cv2.COLOR_RGB2GRAY))
    return [] if ids is None else sorted(int(i) for i in ids.ravel())


class GoalBoxTest(unittest.TestCase):
    def setUp(self):
        self.world = SimWorld(CarDims(), perfect=True)
        self.world.stand_box(0.0, 100.0, 180.0)                 # side A faces the start (-y)

    def look_from(self, side_heading, away=60.0):
        """Stand the car `away` cm from the box, on the side that faces `side_heading`, looking at it."""
        fx, fy = -math.sin(math.radians(side_heading)), math.cos(math.radians(side_heading))
        self.world.x, self.world.y = fx * (away + 18.0), 100.0 + fy * (away + 18.0)
        self.world.h = side_heading + 180.0
        return seen(self.world)

    def test_each_side_shows_its_own_marker_going_clockwise(self):
        for turn, marker in zip((0, -90, -180, -270), BOX_IDS):
            self.assertEqual(self.look_from(180.0 + turn), [marker], marker)

    def test_it_reads_from_a_metre_away_and_at_a_slant(self):
        self.assertEqual(self.look_from(180.0, away=100.0), [BOX_IDS[0]])
        read = self.look_from(150.0, away=60.0)                 # two sides in view: at least one of them is read
        self.assertTrue(read and set(read) <= set(BOX_IDS[:2]), read)

    def test_the_car_and_the_sensor_meet_it_as_a_solid_thing(self):
        self.world.x, self.world.y, self.world.h = 0.0, 40.0, 0.0
        reading = float(self.world.distance_text())
        self.assertAlmostEqual(reading, 100.0 - 4.8 - 40.0 - self.world.dims.ultrasonic, delta=1.0)

    def test_no_box_no_marker(self):
        self.world.box = None
        self.assertEqual(seen(self.world), [])


if __name__ == "__main__":
    unittest.main()
