"""The full calibration with a marker: camera distances and wheel corrections from a car reversing off a wall."""
import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers.marker_calibration import Marker, MarkerCalibration, find_marker  # noqa: E402

A, B = 1.0 / (480 * 7.7), -0.25 / 7.7


class Rig:
    """The car's lens is `at` cm from the wall; the sensor is 4 cm farther back; the left wheel counts 10% short."""

    def __init__(self):
        self.at, self.now, self.counts, self.echo_to, self.seen_to = 30.0, 0.0, [0.0, 0.0], 400.0, 400.0
        self.left, self.speed = 0.0, 0.0        # of the drive going on: cm still to go (+ = toward the wall), cm/s

    def connected(self):
        return True

    def start_drive(self, cm, speed, assist):
        self.left, self.speed = cm, 30.0 if speed == 100 else 14.0
        return True

    def advance(self, dt):
        cm = max(-self.speed * dt, min(self.speed * dt, self.left))
        self.left, self.at = self.left - cm, self.at - cm
        self.counts = [self.counts[0] + cm * 0.9, self.counts[1] + cm]

    def motion_active(self):
        return abs(self.left) > 1e-6

    def motion_ok(self):
        return True

    def stop(self):
        self.left = 0.0

    def marker(self):
        return Marker(self.now, (1.0 / self.at - B) / A, 4900.0 / self.at) if self.at <= self.seen_to else None

    def reading(self):
        cm = self.at + 4.0 if self.at <= self.echo_to else None
        return type("Reading", (), {"cm": cm, "stamp": self.now})()

    def wheels(self):
        return tuple(self.counts)


def run(rig, end_cm=250.0):
    saved = []
    cal = MarkerCalibration(rig, rig, 30.0, save=lambda *result: saved.append(result), end_cm=end_cm)
    cal.start(rig.now)
    while cal.active and rig.now < 600.0:
        rig.now += 0.1
        rig.advance(0.1)
        cal.tick(rig.now)
    return cal, saved


class MarkerCalibrationTest(unittest.TestCase):
    def test_it_reverses_only_as_far_as_asked(self):
        cal, _ = run(Rig(), end_cm=160.0)
        self.assertTrue(cal.ok, cal.log)
        self.assertAlmostEqual(cal.samples[-1][0], 160.0, delta=3.0)

    def test_it_reverses_to_250_and_corrects_the_camera_and_the_wheels(self):
        rig = Rig()
        cal, saved = run(rig)
        self.assertTrue(cal.ok, cal.log)
        self.assertAlmostEqual(cal.samples[-1][0], 250.0, delta=3.0)
        model, (left, right), speeds = saved[0]
        self.assertAlmostEqual(speeds[100], 30.0, delta=1.0)
        self.assertAlmostEqual(speeds[50], 14.0, delta=0.5)
        self.assertGreater(rig.at, 55.0)                       # the runs end well short of the wall
        self.assertAlmostEqual(model.distance_cm((1.0 / 120.0 - B) / A), 120.0, delta=1.0)
        self.assertAlmostEqual(left, 1.0 / 0.9, places=3)
        self.assertAlmostEqual(right, 1.0, places=3)

    def test_where_the_sensor_hears_nothing_the_marker_size_gives_the_distance(self):
        rig = Rig()
        rig.echo_to = 160.0
        cal, _ = run(rig)
        self.assertTrue(cal.ok, cal.log)
        self.assertAlmostEqual(cal.samples[-1][0], 250.0, delta=3.0)

    def test_a_marker_size_that_misleads_does_not_carry_the_car_past_the_end(self):
        class Misled(Rig):
            def marker(self):
                seen = super().marker()                        # farther off, it looks 25% bigger than it should
                return seen._replace(height=seen.height * (1.25 if self.at > 55.0 else 1.0))
        rig = Misled()
        farthest = []
        move = rig.advance
        rig.advance = lambda dt: (move(dt), farthest.append(rig.at))
        cal, _ = run(rig)
        self.assertTrue(cal.ok, cal.log)
        self.assertLess(max(farthest), 255.0)
        self.assertAlmostEqual(cal.samples[-1][0], 250.0, delta=4.0)

    def test_one_jump_in_a_wheel_count_does_not_change_its_correction(self):
        class Jumps(Rig):
            def advance(self, dt):
                super().advance(dt)
                if self.at > 150.0 and not getattr(self, "jumped", False):
                    self.jumped, self.counts[0] = True, self.counts[0] - 14.0      # (backing, the counts fall)
        _, saved = run(Jumps())
        self.assertAlmostEqual(saved[0][1][0], 1.0 / 0.9, places=3)

    def test_a_marker_too_far_to_be_seen_ends_it_with_the_points_so_far(self):
        rig = Rig()
        rig.seen_to = 150.0
        cal, saved = run(rig)
        self.assertTrue(cal.ok and saved, cal.log)
        self.assertLess(cal.samples[-1][0], 160.0)

    def test_a_marker_is_found_and_the_floor_is_below_its_white_edge(self):
        picture = np.full((480, 640), 255, np.uint8)
        picture[200:280, 280:360] = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 11, 80)
        found = find_marker(cv2.cvtColor(picture, cv2.COLOR_GRAY2RGB), 1.0)
        self.assertAlmostEqual(found.height, 79.0, delta=1.5)
        self.assertAlmostEqual(found.row, 279.0 + 7.9, delta=1.5)


if __name__ == "__main__":
    unittest.main()
