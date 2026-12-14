"""Unit tests for micro actuator gearbox math, Commander parsing, and vision geometry."""

import math
import os
import tempfile
import unittest

import cv2
import numpy as np

from simplefoc_controller import (
    DEFAULT_GEAR_RATIO,
    SimpleFOCController,
    clamp,
    decode_fault_bits,
    parse_bench_info,
    parse_numbers,
    reply_prefix,
)
from vision_tracker import VisionTracker


class TestMicroActuatorMath(unittest.TestCase):
    def test_commander_helpers(self) -> None:
        self.assertEqual(reply_prefix("MMG7"), "MMG")
        self.assertEqual(reply_prefix("ME1"), "ME")
        self.assertEqual(reply_prefix("M-1.5"), "M")
        self.assertEqual(reply_prefix("BF"), "BF")
        self.assertEqual(parse_numbers("0.12;-0.5;10.0;3.14"), [0.12, -0.5, 10.0, 3.14])
        self.assertEqual(parse_bench_info("fw=1.0;pp=11;imax=2.97")["pp"], "11")
        self.assertEqual(decode_fault_bits(0x21), ["WATCHDOG_EXPIRED", "START_UP_FAILED"])

    def test_clamp_bounds(self) -> None:
        self.assertEqual(clamp(-25.0, 0.0, 360.0), 0.0)
        self.assertEqual(clamp(410.0, 0.0, 360.0), 360.0)
        self.assertEqual(clamp(180.5, 0.0, 360.0), 180.5)

    def test_gearbox_conversion_54_54(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            ctrl = SimpleFOCController(os.path.join(tmp, "cfg.json"))
            ctrl.zero_motor_rad = 1.0
            ctrl.direction = -1
            ctrl.motor_polarity = -1
            # 360 deg CW = +gear_ratio * 2*pi rad from zero when motor_polarity=-1
            expected_360 = 1.0 + DEFAULT_GEAR_RATIO * (2.0 * math.pi)
            self.assertAlmostEqual(ctrl.deg_to_motor_rad(360.0), expected_360, places=5)
            self.assertAlmostEqual(ctrl.motor_rad_to_deg(expected_360), 360.0, places=5)
            rad_90 = ctrl.deg_to_motor_rad(90.0)
            self.assertAlmostEqual(ctrl.motor_rad_to_deg(rad_90), 90.0, places=5)
            self.assertEqual(ctrl.set_target_deg(-10.0), 0.0)
            self.assertEqual(ctrl.set_target_deg(400.0), 360.0)

    def test_vision_circle_fit(self) -> None:
        cx, cy, r = 600.0, 395.0, 60.0
        pts = [
            (cx + r * math.sin(math.radians(a)), cy - r * math.cos(math.radians(a)))
            for a in (0.0, 60.0, 120.0, 240.0)
        ]
        fit = VisionTracker.fit_circle_from_points(pts)
        self.assertIsNotNone(fit)
        fcx, fcy, fr = fit  # type: ignore[misc]
        self.assertAlmostEqual(fcx, cx, places=4)
        self.assertAlmostEqual(fcy, cy, places=4)
        self.assertAlmostEqual(fr, r, places=4)

    def test_vision_ellipse_deprojection_and_hub_detection(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            vt = VisionTracker(os.path.join(tmp, "cfg.json"))
            # Render synthetic image with 6 brass inserts on a tilted ellipse
            frame = np.full((720, 1280, 3), 230, dtype=np.uint8)
            cx, cy, rx, ry, tilt = 600.0, 395.0, 65.0, 48.0, 85.0
            for k in range(6):
                px, py = vt._project_point(k * 60.0 + 12.0, 1.0, cx, cy, rx, ry, tilt)
                # Brass BGR color (~H=22, S=200, V=200 -> RGB (200, 160, 45) -> BGR (45, 160, 200))
                cv2.circle(frame, (px, py), 10, (45, 160, 200), -1)
            with vt._lock:
                vt._latest_raw_frame = frame
            det = vt.auto_detect_center()
            self.assertIsNotNone(det)
            self.assertAlmostEqual(det[0], cx, delta=3.0)
            self.assertAlmostEqual(det[1], cy, delta=3.0)

            raw_cw, centroid, _, hits = vt._detect_hub_inserts(
                frame, vt.pivot_x, vt.pivot_y, vt.rx, vt.ry, vt.tilt_deg
            )
            self.assertIsNotNone(raw_cw)
            self.assertIsNotNone(centroid)
            self.assertEqual(len(hits), 6)

    def test_flask_api_routes(self) -> None:
        import app as srv

        client = srv.app.test_client()
        resp = client.get("/")
        self.assertEqual(resp.status_code, 200)
        self.assertIn(b"Micro Actuator Servo Studio", resp.data)

        st = client.get("/api/state")
        self.assertEqual(st.status_code, 200)
        data = st.get_json()
        self.assertIn("actuator", data)
        self.assertIn("vision", data)

        tgt = client.post("/api/target", json={"deg": 123.5})
        self.assertEqual(tgt.status_code, 200)
        self.assertAlmostEqual(tgt.get_json()["target_deg"], 123.5)


if __name__ == "__main__":
    unittest.main()
