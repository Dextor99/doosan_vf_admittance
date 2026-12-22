import json
import unittest

import numpy as np

from experiments.labels import CONFIG, fit
from policy.labels import label, relative


class LabelTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CONFIG.read_bytes())

    def score(self, depth, **kwargs):
        n = len(depth)-1
        inputs = dict(history_best_m=0., depth_m=depth, fit_m=np.maximum(depth, 0.),
                      lateral_n=np.zeros(n), bending_nm=np.zeros(n), stop="horizon")
        return label(self.cfg, **dict(inputs, **kwargs))

    def test_first_gain_then_stall(self):
        t = np.minimum(np.arange(1601), 400)*1e-6
        r = self.score(t)
        self.assertGreater(r["Y"], 0.)
        self.assertEqual((r["ph"], r["E"]), (r["p1"], 0))
        t[401:] += .0001
        self.assertEqual(self.score(t)["E"], 1)
        t[401:] -= 1.e-9
        self.assertEqual(self.score(t)["E"], 0)

    def test_retreat_and_prefix_not_double_counted(self):
        t = np.interp(np.arange(1601), [0, 400, 1600], [.001, .0008, .0012])
        self.assertEqual(self.score(t)["E"], 1)
        r = self.score(t, history_best_m=.00115)
        self.assertEqual(r["E"], 0)
        self.assertAlmostEqual(r["retreat_m"], .0002)
        self.assertAlmostEqual(r["later_gain_m"], .00005)
        self.assertLess(r["first_current"], r["p0"])

    def test_first_completion_and_violation_priority(self):
        t = np.full(401, .005)
        r = self.score(t, stop="completed")
        self.assertEqual((r["E"], r["completed"], r["failed"]), (1, True, 0))
        r = self.score(t, stop="completed", violation=True)
        self.assertEqual((r["E"], r["completed"], r["failure"]), (0, False, "load_violation"))
        with self.assertRaises(ValueError):
            self.score(t[:-1], stop="completed")

    def test_drop_and_observation_failure(self):
        t = np.full(1601, .005)
        t[-1] = .004
        r = self.score(t)
        self.assertEqual(r["failure"], "dropped")
        self.assertLess(r["current"], r["ph"])
        self.assertEqual(r["E"], 0)
        for stop in ("invalid_observation", "lost_contact", "timeout", "tracking_failure", "empty"):
            self.assertEqual(self.score(t, stop=stop)["failure"], stop)

    def test_short_failure_cannot_profit(self):
        t = np.zeros(1601)
        t[1:] = .005
        short = self.score(t[:2], stop="empty")
        long = self.score(t, stop="empty")
        self.assertGreater(short["padding"], .99)
        self.assertLess(short["Y"], long["Y"])
        self.assertLess(short["Y"], self.score(np.zeros(1601))["Y"])
        self.assertEqual(short["E"], 0)
        self.assertAlmostEqual(long["C"], .25)

    def test_noncontact_free_fit_and_outside_descent(self):
        d = np.linspace(-.001, .001, 1601)
        parent = dict(bore_radius_m=.0055, peg_radius_m=.005, chamfer_m=.001)
        ok = fit(d, np.zeros((1601, 2)), np.zeros(1601), parent, 0.)
        self.assertTrue(np.array_equal(ok, np.maximum(d, 0.)))
        self.assertEqual(self.score(d, fit_m=ok)["E"], 1)
        for x, penetration in ((.01, 0.), (0., .0002)):
            bad = fit(d, np.full((1601, 2), x), np.full(1601, penetration), parent, .000055)
            self.assertEqual(self.score(d, fit_m=bad)["ph"], 0.)

    def test_relative_and_empty(self):
        self.assertEqual(relative([], [], "", [0]), [])
        rows = [dict(first=a, trial=t, Y=v) for a, t, v in
                (("r", 1, 8.), ("b", 0, 1.), ("r", 0, -2.), ("b", 1, 6.))]
        out = relative(rows, ["r", "b"], "b", [0, 1])
        self.assertEqual([r["A"] for r in out], [2., 0., -3., 0.])
        for bad in (rows[:-1], rows+rows[:1], rows[:2]+rows[:2]):
            with self.assertRaises(ValueError):
                relative(bad, ["r", "b"], "b", [0, 1])
        with self.assertRaises(ValueError):
            relative(rows, ["r", "b"], "b", [0, 1, 1])

    def test_reject_bad_clock_or_scale(self):
        with self.assertRaises(ValueError):
            self.score(np.zeros(401))
        with self.assertRaises(ValueError):
            self.score(np.full(1601, np.nan))
        self.cfg["failure_weight"] = 1.
        with self.assertRaises(ValueError):
            self.score(np.zeros(1601))
