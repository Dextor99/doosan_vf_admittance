import json
import unittest
from unittest.mock import patch

import numpy as np

from contact_sim.wrench import Wrench
from experiments import envelope_check as check


class ReferenceTests(unittest.TestCase):
    def test_force_couple_and_shift(self):
        cfg = json.loads(check.CONFIG.read_bytes())
        load = Wrench([0, 2, 0], [0, 0, 0]).shift([.01, 0, 0], check.ZERO)
        for v, expected in [
            ([0]*6, [0]*6),
            ([0, 0, 2, 0, 0, 0], [-2, -2, 0, 0, 0, 0]),
            ([0, 0, -2, 0, 0, 0], [2, 2, 0, 0, 0, 0]),
            ([*load.force, *load.moment], [0, 0, 2, .02, .02, 0]),
            ([0, 0, 0, .003, -.004, 0], [0, 0, 0, 0, 0, .005])]:
            rows = check.grid(v)
            reference = [x[0] for x in check.reference(rows[0], check.FIXED, cfg)]
            np.testing.assert_allclose(reference, expected, atol=1e-16)
            actual = check.Envelope(rows, ["m"], check.FIXED, check.LIMITS).check(1)
            np.testing.assert_allclose(actual.rows[0].bounds, expected, atol=1e-16)

    def test_too_narrow_bound_is_detected(self):
        cfg = json.loads(check.CONFIG.read_bytes())
        args = next(check.examples())
        with patch("policy.envelope._project", return_value=(np.zeros((5, 2)),)*3):
            rows = list(check.compare(*args, cfg))
        self.assertTrue(any(not r["covered"] for r in rows))

    def test_direction_grid(self):
        for angle in (.01, np.pi/3, np.pi-1e-9):
            axes = check.directions(check.Z, angle, json.loads(check.CONFIG.read_bytes()))
            np.testing.assert_allclose(np.linalg.norm(axes, axis=1), 1)
            self.assertAlmostEqual(axes[:, 2].min(), np.cos(angle))

    def test_limit_and_assumption_regressions(self):
        cases = list(check.limit_cases())
        self.assertEqual(len(cases), 7)
        self.assertTrue(all(r["ok"] for r in cases))
        self.assertTrue(all(r["ok"] for r in check.counterexamples()))
        self.assertTrue(check.archived()[1]["ok"])
