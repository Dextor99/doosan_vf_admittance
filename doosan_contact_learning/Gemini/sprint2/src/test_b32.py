"""Offline checks. Neither vendor library nor camera SDK is imported."""
import ast
import json
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

import b3_capture_win as cap
import b32_static as static
import b3_cad25d_reg as reg


def frames():
    a = np.zeros((3, 28))
    a[:, 18] = [1, 1.1, 1.2]
    a[:, 19] = [4, 4.1, 4.2]
    a[:, 20] = [10, 11, 12]
    return a


class StaticTests(unittest.TestCase):
    def test_stream_allowlist(self):
        cfg = Mock()
        rs = SimpleNamespace(config=lambda: cfg,
                             stream=SimpleNamespace(color=1, depth=2, gyro=3, accel=4),
                             format=SimpleNamespace(bgr8=5, z16=6))
        cap.stream_config(rs)
        cfg.disable_all_streams.assert_called_once()
        self.assertEqual({c.args[0] for c in cfg.disable_stream.call_args_list}, {3, 4})
        self.assertEqual([c.args for c in cfg.enable_stream.call_args_list],
                         [(1, 1280, 720, 5, 30), (2, 1280, 720, 6, 30)])

    def test_passive_api(self):
        tree = ast.parse(Path(cap.__file__).read_text(encoding="utf8"))
        calls = {n.func.attr for n in ast.walk(tree) if isinstance(n, ast.Call)
                 and isinstance(n.func, ast.Attribute) and isinstance(n.func.value, ast.Name)
                 and n.func.value.id == "lib"}
        self.assertEqual(calls, {"feedback", "open_connection", "close_connection"})

    def test_wrap_zero_and_nonzero(self):
        a = frames()
        a[:, 3:6] = [20, 0, -20]
        self.assertTrue(cap.summarize(a, 1.15)["tcp_zero_verified"])
        a[:, 6] = 1
        self.assertFalse(cap.summarize(a, 1.15)["tcp_zero_verified"])
        a[:, 6] = 0
        a[:, 10] = 1
        self.assertFalse(cap.summarize(a, 1.15)["tcp_zero_verified"])

    def test_stationary_bracket(self):
        for col in [0, 12, 18, 19, 20]:
            a = frames()
            a[1, col] += 1
            with self.assertRaises(ValueError):
                cap.summarize(a, 1.15)
        with self.assertRaises(ValueError):
            cap.summarize(frames(), 2)

    def test_bad_feedback(self):
        for col in [21, 22, 25, 26, 27]:
            def fill(ptr):
                ptr[23] = 1
                ptr[col] = 1
                return 0
            with self.assertRaises(ValueError):
                cap.feedback(SimpleNamespace(feedback=lambda p: self._initialize(p, fill)))

    @staticmethod
    def _initialize(ptr, fill):
        for j in range(28):
            ptr[j] = 0
        return fill(ptr)

    def test_bad_sync(self):
        item = dict(robot=cap.summarize(frames(), 1.15), calibration=cap.calibration(),
                    color=dict(domain="clock", timestamp_ms=50), depth=dict(domain="clock", timestamp_ms=51),
                    aligned_to="raw_color", imu=False, resolution=[1280, 720], fps=30)
        self.assertTrue(static.check_tcp([item]*3)["tcp_zero_verified"])
        item["depth"]["timestamp_ms"] = 90
        with self.assertRaises(ValueError):
            static.check_tcp([item]*3)

    def test_invalid_depth_does_not_fill(self):
        depth = np.full((240, 320), 320.)
        depth[80:160, 110:210] = 280.
        depth[119:121, 159:161] = 0
        k = np.array([[350, 0, 160], [0, 350, 120], [0, 0, 1.]])
        info = reg.segment_top_face_from_depth(depth, k, 40, local_radius_mm=80,
                                               dist_coeffs=np.array(cap.calibration()["D"]))
        self.assertFalse(info["top_mask"][120, 160])
        self.assertAlmostEqual(info["measured_height_mm"], 40.)
        self.assertAlmostEqual(info["height_std_mm"], 0.)

    def test_manifest_and_evidence(self):
        frozen = json.loads((static.ARCHIVE/"frozen.json").read_text())
        spec = static.manifest()
        if not reg.HAS_CV2:
            spec["opencv"] = frozen["opencv"]
        self.assertEqual(spec, frozen)
        rows = json.loads((static.ARCHIVE/"b32_metrics.json").read_text())["samples"]
        self.assertEqual(len(rows), 3)
        for row in rows:
            self.assertLessEqual(abs(row["measured_height_mm"]-40), 3)
            self.assertLessEqual(row["height_std_mm"], 2)
            self.assertGreaterEqual(row["inlier_ratio_2px"], .8)
            self.assertLessEqual(row["solid_top_inliers_px"], row["solid_valid_depth_px"])
            self.assertEqual(row["solid_valid_depth_px"] + row["invalid_depth_px"], row["solid_mask_px"])
            self.assertAlmostEqual(row["invalid_depth_px"]/row["solid_mask_px"], row["hole_fraction"])


if __name__ == "__main__":
    unittest.main()
