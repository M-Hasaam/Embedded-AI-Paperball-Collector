"""Every calibration is a JSON file in Dashboard/calibration/ (tracked by git); a missing or odd file gives the old default."""
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from helpers import calibration, paths  # noqa: E402
from helpers.ball_approach import Approach  # noqa: E402
from helpers.ball_distance import CAMERA_AHEAD_CM, FOV_DEG, load_model  # noqa: E402
from helpers.car_dims import CarDims, load_dims  # noqa: E402
from helpers.grab_spot import load_spot  # noqa: E402

FOLDER = Path(__file__).resolve().parents[1] / "calibration"


class WhereTest(unittest.TestCase):
    def test_the_folder_is_beside_data_and_moves(self):
        self.assertEqual(paths.CALIBRATION_DIR, FOLDER)

    def test_a_real_run_keeps_its_calibration_in_the_folder(self):
        with mock.patch.object(paths, "SIMULATION", False):
            self.assertEqual(paths.calibration_file("grab_spot.json"), FOLDER / "grab_spot.json")

    def test_the_simulation_writes_to_its_own_data_folder_instead(self):
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(paths, "SIMULATION", True), \
                mock.patch.object(paths, "DATA_DIR", Path(tmp) / "data" / "sim"):
            self.assertEqual(paths.calibration_file("grab_spot.json"), Path(tmp) / "data" / "sim" / "grab_spot.json")
            self.assertTrue((Path(tmp) / "data" / "sim").is_dir())

    def test_numbers_that_are_only_read_come_from_the_folder_in_both(self):
        for sim in (False, True):
            with mock.patch.object(paths, "SIMULATION", sim):
                self.assertEqual(paths.constants_file("approach.json"), FOLDER / "approach.json")


class LoadersTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.dir = Path(self.tmp.name)

    def write(self, name, text):
        path = self.dir / name
        path.write_text(text, encoding="utf-8")
        return path

    def test_the_goal_area_comes_from_the_first_file_that_holds_one(self):
        mine, shipped = self.dir / "mine.json", self.write("shipped.json", '{"on": true, "x": 0, "y": 500, "radius": 10}')
        self.assertEqual(calibration.load_goal(mine, shipped), (0.0, 500.0, 10.0))        # only the shipped file is there
        calibration.save_goal(mine, (-40.04, 310.0, 12.0))
        self.assertEqual(calibration.load_goal(mine, shipped), (-40.0, 310.0, 12.0))
        calibration.save_goal(mine, None)
        self.assertIsNone(calibration.load_goal(mine, shipped))                           # "no goal" is an answer too
        for bad in ("", "[1]", "nope", '{"x": 1}', '{"on": true, "x": 1, "y": 2, "radius": 0}', '{"on": true, "x": "a", "y": 2, "radius": 5}'):
            mine.write_text(bad, encoding="utf-8")
            self.assertEqual(calibration.load_goal(mine, shipped), (0.0, 500.0, 10.0), bad)       # unreadable: the next file
        self.assertIsNone(calibration.load_goal(self.dir / "none.json"))

    def test_the_speed_at_100_percent(self):
        path = self.dir / "car_speed.json"
        self.assertEqual(calibration.load_speed(path), 30.0)                             # no file
        calibration.save_speed(path, 27.456)
        self.assertEqual(calibration.load_speed(path), 27.46)
        for bad in ("", "[1]", "nope", '{"cm_per_s_100": "x"}', '{"cm_per_s_100": -3}', '{"cm_per_s_100": 0}',
                    '{"cm_per_s_100": 99999}', '{"cm_per_s_100": NaN}'):
            self.write("car_speed.json", bad)
            self.assertEqual(calibration.load_speed(path), 30.0, bad)

    def test_the_servo_rails(self):
        self.assertEqual(calibration.load_rails(self.dir / "none.json"), (1.0, 0.951))
        path = self.write("servo_rails.json", '{"arm": 0.97, "gripper": 0.93}')
        self.assertEqual(calibration.load_rails(path), (0.97, 0.93))
        path = self.write("servo_rails.json", '{"arm": 0.97, "gripper": "x"}')
        self.assertEqual(calibration.load_rails(path), (0.97, 0.951))                    # what is wrong falls back by itself
        path = self.write("servo_rails.json", '{"arm": 0, "gripper": 50}')
        self.assertEqual(calibration.load_rails(path), (1.0, 0.951))

    def test_the_numbers_of_the_approach(self):
        self.assertEqual(calibration.load_approach(self.dir / "none.json"),
                         {"size_cm_px": 3000.0, "turn_short_deg": 1.0, "camera_margin_cm": 5.0, "look_range_cm": 100.0})
        path = self.write("approach.json", '{"size_cm_px": 3500, "turn_short_deg": 1.5, "camera_margin_cm": 3, "other": 1}')
        self.assertEqual(calibration.load_approach(path), {"size_cm_px": 3500.0, "turn_short_deg": 1.5, "camera_margin_cm": 3.0, "look_range_cm": 100.0})
        path = self.write("approach.json", '{"size_cm_px": -1, "turn_short_deg": "a"}')
        self.assertEqual(calibration.load_approach(path)["size_cm_px"], 3000.0)

    def test_the_cameras_view(self):
        self.assertEqual(calibration.load_view(self.dir / "none.json"), (55.0, 18.0))
        path = self.write("car_dims.json", '{"length": 34, "fov": 60.5, "camera": 17}')
        self.assertEqual(calibration.load_view(path), (60.5, 17.0))


class TheFolderTest(unittest.TestCase):
    """What is committed in the folder is what the code had as constants: nothing changes by moving them."""

    def test_the_files_are_there(self):
        for name in ("README.md", "ball_calibration.json", "grab_spot.json", "floor_level.json", "path_settings.json",
                     "car_dims.json", "car_speed.json", "servo_rails.json", "approach.json"):
            self.assertTrue((FOLDER / name).is_file(), name)

    def test_the_speed_the_rails_and_the_approach_are_the_old_values(self):
        self.assertGreater(calibration.load_speed(FOLDER / "car_speed.json", 0.0), 5.0)      # measured on the car
        self.assertEqual(calibration.load_rails(FOLDER / "servo_rails.json"), (1.0, 0.951))
        self.assertEqual((Approach.SIZE_CM_PX, Approach.TURN_SHORT_DEG, Approach.CAMERA_MARGIN_CM), (3000.0, 1.0, 5.0))

    def test_the_car_dimensions_are_the_default_ones(self):
        self.assertEqual(load_dims(FOLDER / "car_dims.json"), CarDims(length=40.0))   # the arm counts when it turns
        self.assertEqual((FOV_DEG, CAMERA_AHEAD_CM), (CarDims().fov, CarDims().camera))

    def test_the_moved_files_can_be_read(self):
        self.assertIsNotNone(load_model(FOLDER / "ball_calibration.json"))
        self.assertIsNotNone(load_spot(FOLDER / "grab_spot.json"))
        self.assertIn("pitch", json.loads((FOLDER / "floor_level.json").read_text(encoding="utf-8")))
        self.assertIn("slow_within_cm", json.loads((FOLDER / "path_settings.json").read_text(encoding="utf-8")))


if __name__ == "__main__":
    unittest.main()
