"""The camera calibration by the car driving back, whole in the simulation."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from sim_support import DashboardTest, tearDownModule  # noqa: E402,F401


class InTheSimulationTest(DashboardTest):
    """The pretend camera's picture rows follow an exact curve, so what the car works out can be checked against it."""

    def test_the_distances_it_works_out_are_the_pretend_cameras(self):
        self.build("--sim")
        app, sim = self.app, self.app.sim
        sim.perfect = True
        sim.balls = [[0.0, 38.0]]                                  # 20 cm from the camera, which is 18 cm ahead of the car's middle
        self.step(0.5)
        window = app.collect_window
        file = self.folder / "ball_calibration.json"
        self.assertTrue(window.calibrate_by_driving(20.0, path=file), window.status_var.get())
        self.assertTrue(self.step_until(lambda: not window.calibration.active, 400.0, dt=0.05), window.status_var.get())
        self.assertIsNotNone(app.distance_model, window.status_var.get())
        for d, wrong in ((20, 0.5), (40, 0.5), (60, 0.5), (80, 0.5), (100, 0.5), (120, 0.5), (140, 0.5)):
            row = (0.25 + 7.7 / d) * 480.0
            self.assertAlmostEqual(app.distance_model.distance_cm(row), d, delta=wrong, msg=f"{d} cm")
        self.assertFalse(sim.touched)



if __name__ == "__main__":
    unittest.main()
