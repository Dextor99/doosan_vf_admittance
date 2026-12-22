import unittest

import numpy as np

from experiments.pair_resolution import aggregate, order, pairs, summarize


class PairResolutionTests(unittest.TestCase):
    def setUp(self):
        self.menu = {k: k for k in ["+z", "-z", *map(str, range(9))]}
        self.params = dict(paired_nm=dict(radius=1.), absolute_nm=dict(radius=2.))
        self.rows = {}
        for k in self.menu:
            self.put(k, 1., 5.)

    def put(self, k, pred, actual):
        peak = np.zeros((5, 6))
        peak[2, 5] = actual
        self.rows[k] = dict(peak=peak, bending_pred_nm=pred, bending_error=actual-pred)

    def compare(self):
        return [dict(r, both_m1=True) for r in pairs(self.rows, self.menu, self.params, 0.)]

    def test_strict_boundary(self):
        for sign in (-1, 1):
            self.assertEqual(order(sign*1.25, 1., .25), 0)
            self.assertEqual(order(sign*1.26, 1., .25), sign)
        for args in [(np.nan, 0, 0), (1, -1, 0), (1, 0, -1), (1, np.inf, 0)]:
            with self.assertRaises(ValueError):
                order(*args)

    def test_common_error_cancels(self):
        self.put("+z", 4., 8.)
        rows = self.compare()
        self.assertEqual(len(rows), 55)
        self.assertEqual(sum(r["supported"] for r in rows), 1)
        self.assertTrue(all(r["error_nm"] == 0 for r in rows))
        self.assertEqual(summarize(rows, "paired")["correct"], 10)
        self.assertIsNone(summarize(rows, "absolute_sum")["wrong_rate"])

    def test_truth_only_changes_evaluation(self):
        for actual, outcome in [(2., "wrong"), (5., "tie"), (8., "correct")]:
            self.put("+z", 4., actual)
            r = next(r for r in self.compare() if r["supported"])
            self.assertEqual(r["paired_sign"], 1)
            self.assertEqual(r["paired_outcome"], outcome)
            self.assertEqual(r["paired_covered"], actual == 8.)

    def test_menu_and_error_validation(self):
        self.rows["0"]["bending_error"] = 8.
        with self.assertRaises(ValueError):
            self.compare()
        del self.rows["0"]
        with self.assertRaises(ValueError):
            self.compare()
        self.put("0", 1., 5.)
        self.menu["0"] = "1"
        with self.assertRaises(ValueError):
            self.compare()

    def test_family_denominator(self):
        rows = self.compare()
        data = [dict(r, mode=m, group_id=f"{m}{i}") for m in ("mouth", "inside")
                for i in range(21) for r in rows]
        data[0]["paired_covered"] = data[1]["paired_covered"] = False
        summary, families = next(aggregate(data))
        self.assertEqual(summary["covered_families"], 20)
        self.assertEqual(len(families), 21)
        self.assertEqual(summary["actual_ties"], 1155)
        self.assertIsNone(summary["reversal_rate"])
        data[0] = data[1]
        with self.assertRaises(ValueError):
            next(aggregate(data))
