import unittest

import numpy as np

from assembly_lab.v7_height import scene
from experiments.v70_sixd_geometry import sections
from Gemini.sprint1.src.seating import score


class ScoringTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.parts = sections(scene(18, 30))

    def setUp(self):
        self.raw = np.zeros((601, 15))
        self.raw[:, 0] = np.arange(len(self.raw)) * .0005
        self.raw[:, 3:5] = [20., 1.]
        self.raw[:, -1] = 1.

    def evaluate(self, release=300):
        return score(self.raw, release, 30, 3, self.parts, 2)

    def test_evaluate_reserve_and_independent_mesh_audit(self):
        self.assertTrue(self.evaluate()["strict_ok"])
        self.raw[:, 1] = 2.88
        result = self.evaluate()
        self.assertTrue(result["strict_ok"])
        self.assertLess(result["mesh_post_mm"], .1)
        self.raw[:, 1] = 2.95
        result = self.evaluate()
        self.assertEqual(result["reason"], "rim")
        self.assertTrue(result["physically_seated"])
        self.assertFalse(result["strict_ok"])
        self.raw[:, 1:3] = [2.6, 1.4]
        self.assertEqual(self.evaluate()["reason"], "post")

    def test_wider_d12_fixture_keeps_literal_legacy_score(self):
        self.raw[:, 1] = 2.5
        angle = np.radians(1.0)/2
        self.raw[:, 4] = np.cos(angle)
        self.raw[:, 7] = np.sin(angle)
        design = scene(18, 30)
        design.parts[1].size = (110, 130, 4, 20, 1)
        r = score(self.raw, 300, 30, 4, sections(design), 2)
        self.assertGreater(min(r["min_outer_margin_mm"], r["min_post_margin_mm"]), .1)
        self.assertFalse(r["strict_ok"])
        self.assertTrue(r["physically_seated"])

    def test_pre_release_floor_and_actual_release_force(self):
        self.raw[300, 8:10] = [3., 4.]
        self.raw[301:, -1] = 0.
        self.assertEqual(self.evaluate()["release_lat_force_N"], 5.)
        self.assertTrue(self.evaluate()["physically_seated"])
        self.raw[1, -1] = .1
        result = self.evaluate()
        self.assertEqual(result["reason"], "unsupported")
        self.assertFalse(result["physically_seated"])

    def test_slip_and_depth_check_full_window(self):
        self.raw[-1, 1] = 1.
        self.assertTrue(self.evaluate()["strict_ok"])
        self.raw[-1, 1] = 1.001
        self.assertEqual(self.evaluate()["reason"], "slip")
        self.raw[:, 1] = 0.
        self.raw[:, 3] = 21.01
        self.assertEqual(self.evaluate()["reason"], "depth")

    def test_timeout_at_floor_partial_window_and_overload_are_failures(self):
        failed = self.evaluate(0)
        self.assertEqual(failed["reason"], "timeout")
        self.assertIsNone(failed["release_lat_force_N"])
        self.assertFalse(failed["physically_seated"])
        self.assertEqual(self.evaluate(299)["reason"], "window")
        self.raw[-1, 11] = .51
        self.assertEqual(self.evaluate()["reason"], "load")
        self.assertFalse(self.evaluate()["physically_seated"])
        self.raw[250, 8] = 12.1
        with self.assertRaises(ValueError):
            self.evaluate()
