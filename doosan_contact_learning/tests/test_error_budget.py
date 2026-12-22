import unittest

import numpy as np

from experiments import error_budget as budget
from policy.envelope import Bounds, Prediction
from policy.load_model import TIMES


class BudgetTests(unittest.TestCase):
    def setUp(self):
        self.vision = dict(half_width_m=[.0001]*3, axis=[0, 0, 1], half_angle_rad=0.,
                           tip_m=[0., 0., 0.])
        self.limits = Bounds(-1, 1, 1, -.01, .01, .01)
        self.params = {k: dict(radius=v) for k, v in
                       zip(("residual_force", "residual_moment", "conditional_force",
                            "conditional_moment"), (.1, .002, .15, .001))}
        c = np.zeros((6, 3))
        c[2, 0] = 1000
        c[3, 1] = 10
        self.pred = [Prediction("inside", ms, np.zeros(6), c, 1, 1) for ms in TIMES]

    def test_truth_box_and_cone(self):
        center = [0., 0., .017]
        result = budget.check_geometry(self.vision, center, [0.]*3)
        self.assertTrue(result["box_ok"] and result["cone_ok"])
        changed = dict(self.vision, axis=[1, 0, 0])
        result = budget.check_geometry(changed, [.0002, 0, .017], [.0002, 0, 0])
        self.assertFalse(result["box_ok"] or result["cone_ok"])
        self.assertAlmostEqual(result["max_box_excess_m"], .0001)
        with self.assertRaises(ValueError):
            budget.check_geometry(self.vision, center, [.001, 0, 0])

    def test_separate_radii_no_subtraction(self):
        expected = [(0, 0), (.1, .001), (.1, .002), (.2, .003), (.25, .002)]
        for method, target in zip(budget.METHODS, expected, strict=True):
            r, bounds = budget.forecast(self.pred, self.vision, self.limits, self.params, method)
            np.testing.assert_allclose(r, np.tile(target, (5, 1)))
            np.testing.assert_allclose(bounds[:, [1, 5]], r)

    def test_offline_truth_cannot_shift_envelope(self):
        for method in budget.METHODS:
            first = budget.forecast(self.pred, self.vision, self.limits, self.params, method)
            altered = dict(self.vision, true_error_m=[.01]*3, future=42)
            second = budget.forecast(self.pred, altered, self.limits, self.params, method)
            np.testing.assert_array_equal(first[1], second[1])

    def test_energy_keeps_negative_cross_term(self):
        cond = np.array([[1., 0., 0.], [0., -1., 0.]])
        values = budget.split_energy(-cond, cond)
        self.assertEqual(values["cross"], -4.)
        self.assertEqual(values["nominal_sq"], values["conditional_sq"] +
                         values["geometry_sq"] + values["cross"])

    def test_full_family_and_zero_gap(self):
        data = dict(radius=np.ones((5, 2)), gap=np.zeros((5, 2)), error=np.zeros((5, 2)),
                    projected=np.ones((5, 6), bool), peaks=np.ones((5, 6), bool),
                    passed=True, actual_ok=True, depth_delta_m=0.)
        data["error"][2, 1] = 1.1
        data["peaks"][0, 0] = False
        r = budget.summarize({"zero": data}, ["zero"])
        self.assertTrue(r["force"] and r["directional_mean"])
        self.assertFalse(r["moment"] or r["joint"] or r["directional_peak"])
        self.assertIsNone(r["moment_width_ratio"])

    def test_paired_guard(self):
        decisions = [dict(mode="mouth", action="+x", group_id="g", actual_ok=True,
                          method=m, passed=m != "geometry_conditional_residual") for m in budget.METHODS]
        menus = {"menu11": set()}
        self.assertEqual(len(list(budget.transitions(decisions, menus))), 1)
        for broken in [decisions[:-1], decisions+decisions[:1],
                       decisions[:-1]+[dict(decisions[-1], actual_ok=False)]]:
            with self.assertRaises(ValueError):
                list(budget.transitions(broken, menus))
