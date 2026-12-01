"""Unit tests for ODrive math, parsing, clamping, and vision circle fitting."""

import math
import os
import tempfile
import unittest

from odrive_controller import ODriveController, clamp, parse_odrive_int
from vision_tracker import VisionTracker


class TestActuatorMath(unittest.TestCase):
    def test_parse_odrive_int(self) -> None:
        self.assertEqual(parse_odrive_int("0d"), 0)
        self.assertEqual(parse_odrive_int("256d\r\n"), 256)
        self.assertEqual(parse_odrive_int("8"), 8)
        self.assertEqual(parse_odrive_int("16384"), 16384)

    def test_clamp_bounds(self) -> None:
        self.assertEqual(clamp(-25.0, 0.0, 360.0), 0.0)
        self.assertEqual(clamp(410.0, 0.0, 360.0), 360.0)
        self.assertEqual(clamp(180.5, 0.0, 360.0), 180.5)

    def test_gearbox_conversion_1_to_36(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            ctrl = ODriveController(os.path.join(tmp, "cfg.json"))
            ctrl.zero_motor_turns = 1.0
            ctrl.direction = -1
            # 360 deg CW = -36 motor turns from zero
            self.assertAlmostEqual(ctrl.deg_to_motor_turns(360.0), -35.0, places=6)
            self.assertAlmostEqual(ctrl.deg_to_motor_turns(90.0), -8.0, places=6)
            self.assertAlmostEqual(ctrl.motor_turns_to_deg(-8.0), 90.0, places=6)
            self.assertAlmostEqual(ctrl.motor_turns_to_deg(-35.0), 360.0, places=6)

            # Target clamping
            self.assertEqual(ctrl.set_target_deg(-15.0), 0.0)
            self.assertEqual(ctrl.set_target_deg(500.0), 360.0)

    def test_vision_circle_fit(self) -> None:
        cx, cy, r = 690.0, 375.0, 100.0
        pts = [
            (cx + r * math.sin(math.radians(a)), cy - r * math.cos(math.radians(a)))
            for a in (0.0, 45.0, 90.0, 180.0)
        ]
        fit = VisionTracker.fit_circle_from_points(pts)
        self.assertIsNotNone(fit)
        fcx, fcy, fr = fit  # type: ignore[misc]
        self.assertAlmostEqual(fcx, cx, places=4)
        self.assertAlmostEqual(fcy, cy, places=4)
        self.assertAlmostEqual(fr, r, places=4)


if __name__ == "__main__":
    unittest.main()
