import re
import sys
import types
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import dashboard  # noqa: E402
from helpers.elbow_limit import elbow_window  # noqa: E402


class ArmPoseButtonsTest(unittest.TestCase):
    def app(self):
        self.sent = []
        app = types.SimpleNamespace(set_to={})
        app.servo_scales = [types.SimpleNamespace(set=lambda angle, i=i: app.set_to.__setitem__(i, angle)) for i in range(4)]
        app._send_servo = self.sent.append
        app._set_pose = lambda angles: dashboard.Dashboard._set_pose(app, angles)
        return app

    def test_all_closed_moves_every_servo_to_the_closed_pose(self):
        app = self.app()
        dashboard.Dashboard._set_closed_servos(app)
        self.assertEqual(app.set_to, {0: 180, 1: 135, 2: 40, 3: 90})          # gripper (empty jaws touch at 180), elbow, shoulder, servo 4
        self.assertEqual(self.sent, [0, 1, 2, 3])

    def test_all_open_moves_every_servo_to_the_open_pose(self):
        app = self.app()
        dashboard.Dashboard._set_open_servos(app)
        self.assertEqual(app.set_to, {0: 0, 1: 100, 2: 150, 3: 90})           # jaws open, arm reached down to the floor
        self.assertEqual(self.sent, [0, 1, 2, 3])

    def test_the_open_pose_is_one_the_car_allows(self):
        angles = dashboard.SERVO_OPEN_ANGLES
        for i, angle in enumerate(angles):
            self.assertTrue(dashboard.SERVO_RANGE_DEFAULT[i][0] <= angle <= dashboard.SERVO_RANGE_DEFAULT[i][1], i)
        low, high = elbow_window(angles[2])
        self.assertTrue(low <= angles[1] <= high)                             # the car would otherwise move the elbow elsewhere

    def test_all_default_still_does_what_it_did(self):
        app = self.app()
        dashboard.Dashboard._set_default_servos(app)
        self.assertEqual(app.set_to, dict(enumerate(dashboard.SERVO_DEFAULT_ANGLES)))
        self.assertEqual(self.sent, [0, 1, 2, 3])

    def test_the_closed_pose_is_one_the_car_allows(self):
        angles = dashboard.SERVO_CLOSED_ANGLES
        for i, angle in enumerate(angles):
            self.assertTrue(dashboard.SERVO_MIN_ANGLES[i] <= angle <= dashboard.SERVO_MAX_ANGLES[i], i)
            self.assertTrue(dashboard.SERVO_RANGE_DEFAULT[i][0] <= angle <= dashboard.SERVO_RANGE_DEFAULT[i][1], i)
        low, high = elbow_window(angles[2])
        self.assertTrue(low <= angles[1] <= high)

    def test_the_elbow_is_allowed_wherever_the_shoulder_starts_from(self):
        # the shoulder swings to its closed angle while the elbow goes to 135: the limit must never hold the elbow back
        for shoulder in range(40, 171):
            low, high = elbow_window(shoulder)
            self.assertTrue(low <= dashboard.SERVO_CLOSED_ANGLES[1] <= high, shoulder)


class GripperRangeTest(unittest.TestCase):
    """The 2.5:1 gripper gears use the servo's whole range; the car, the dashboard and the control app must agree."""

    def listed(self, path, name):
        text = (Path(__file__).resolve().parents[2] / path).read_text(encoding="utf-8")
        found = re.search(name + r"[^=\n]*=\s*[\[{]([0-9, ]+)[\]}]", text)
        return [int(v) for v in found.group(1).split(",")]

    def test_the_gripper_goes_from_0_to_180(self):
        self.assertEqual((dashboard.SERVO_MIN_ANGLES[0], dashboard.SERVO_MAX_ANGLES[0]), (0, 180))
        self.assertEqual(dashboard.SERVO_RANGE_DEFAULT[0], (0, 180))               # the slider reaches it without adjusting

    def test_the_car_and_the_control_app_have_the_same_limits_as_the_dashboard(self):
        firmware = "Embedded/esp32-s3/AI_Car/AI_Car.ino"
        self.assertEqual(self.listed(firmware, "SERVO_ANGLE_MAX"), dashboard.SERVO_MAX_ANGLES)
        self.assertEqual(self.listed(firmware, "SERVO_ANGLE_MIN"), dashboard.SERVO_MIN_ANGLES)
        control = "Embedded/esp32-s3/AI_Car/control_car.py"
        self.assertEqual(self.listed(control, "SERVO_MAX_ANGLES"), dashboard.SERVO_MAX_ANGLES)


if __name__ == "__main__":
    unittest.main()
