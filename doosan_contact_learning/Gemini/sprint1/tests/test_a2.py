from collections import Counter
import csv
import json
import unittest

import numpy as np

from Gemini.sprint1.src.a2_control import METHODS
from Gemini.sprint1.src.a2_geometry import FIXTURES
from Gemini.sprint1.src.analyze_a2 import audit, fourfold, metrics, paired, read_summary
from Gemini.sprint1.src.audit_a2 import first_hit
from Gemini.sprint1.src.run_a2 import (ENDPOINTS, OUT, PRIMARY, arms, cohort, disturbance,
                                      jobs, oracle, simulate)


class ProtocolTests(unittest.TestCase):
    def test_strata_for_pose_and_visual_errors(self):
        for i in range(10):
            p, v = cohort(i)
            e = v-p[:, :3]
            for a, lo, hi in ((np.hypot(*p[:, :2].T), 1.5, 6.), (np.arctan2(p[:, 1], p[:, 0]) % (2*np.pi), 0., 2*np.pi),
                              (p[:, 2], -6., 6.), (p[:, 3], -.5, .5), (p[:, 4], -.5, .5),
                              (np.hypot(*e[:, :2].T), .5, 4.), (e[:, 2], -3., 3.)):
                bins = np.floor((a-lo)*32/(hi-lo))
                np.testing.assert_array_equal(np.sort(bins), np.arange(32))

    def test_noise_stream_is_repeatable_correlated_and_independent_by_parent(self):
        x = disturbance(3, 2)
        np.testing.assert_array_equal(x, disturbance(3, 2))
        np.testing.assert_allclose(x.std(0), [.08]*3+[.004]*3, rtol=.15)
        self.assertGreater(np.corrcoef(x[1:, 0], x[:-1, 0])[0, 1], .8)
        self.assertLess(abs(np.corrcoef(x[:, 0], disturbance(3, 3)[:, 0])[0, 1]), .15)

    def test_matched_controls_and_full_matrix(self):
        self.assertEqual(len(set(jobs())), 448)
        self.assertEqual(Counter(a for i, p, tau in jobs() for a in arms(FIXTURES[i], p, tau)),
                         {PRIMARY: 320, "K4_3ms": 80, "slow_3ms": 128,
                          "regular_1ms": 128, "slow_1ms": 128})

    def test_replay_ignores_hold_and_not_yet_arrived_samples(self):
        z, w = np.full(121, 40.), np.zeros((121, 6))
        w[19:, 2] = 10
        w[[16, 18], 2] = 1.
        self.assertIsNone(first_hit(z, w))
        w[14, 2] = 1.
        obs = first_hit(z, w)
        self.assertEqual((obs.sample, obs.height, obs.wrench[2]), (18, 40., 1.))

    def test_fourfold_distinguishes_net_change_and_gain_over_best(self):
        table = fourfold([1, 1, 0, 0, 0], [1, 0, 1, 1, 0])
        self.assertEqual([table[k] for k in ("both", "left_only", "right_only", "neither")], [1, 1, 2, 1])
        self.assertEqual((table["union"], table["net_right_minus_left"], table["gain_over_best"]), (4, 1, 1))
        with self.assertRaises(ValueError):
            fourfold([1], [])

    def test_oracle_cannot_stitch_different_endpoints(self):
        a, b = [dict(method=m, physically_seated=True, fixture_strict_ok=(i == 0),
                     no_side_load_seated=(i == 1), peak_force_N=5.) for i, m in enumerate(METHODS[:2])]
        self.assertEqual(oracle([a, b]), dict(a, method=METHODS[3], selected=METHODS[0]))
        self.assertFalse(oracle([a, b])["no_side_load_seated"])


class PublishedEvidence(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = read_summary()

    def test_endpoints_inputs_prefixes_and_oracle(self):
        audit(self.rows)
        with self.assertRaises(ValueError):
            audit(self.rows[:-1])
        for changes in (dict(prefix_sha256="different"), dict(sample=self.rows[0]["fork"]),
                        dict(physically_seated=not self.rows[0]["physically_seated"])):
            with self.assertRaises(ValueError):
                audit([dict(self.rows[0], **changes), *self.rows[1:]])
        with self.assertRaises(ValueError):
            audit([*self.rows[:3], dict(self.rows[3], selected="fabricated"), *self.rows[4:]])

    def test_recompute_metrics_and_every_fourfold(self):
        expected = json.loads((OUT/"metrics.json").read_text(encoding="utf-8"))
        actual = metrics(self.rows)
        for key in actual.keys()-{"environment"}:
            self.assertEqual(actual[key], expected[key], key)
        with (OUT/"complementarity_2x2.csv").open(encoding="utf-8") as stream:
            table = list(csv.DictReader(stream))
        self.assertEqual(len(table), 32*3*3)
        self.assertEqual(table, [{k: str(v) for k, v in r.items()} for r in paired(self.rows)])

    def test_one_native_six_dof_replay(self):
        actual = simulate((8, 1, 3))
        expected = [r for r in self.rows if r["case"] == "G4-in0-out1.2-01" and r["contact_ms"] == 3]
        self.assertEqual(len(actual), 8)
        self.assertEqual(len(actual), len(expected))
        for a, b in zip(actual, expected):
            for k in ("method", "arm", "prefix_sha256", "reason", "selected", *ENDPOINTS):
                self.assertEqual(a[k], b[k])
            self.assertAlmostEqual(a["min_outer_margin_mm"], b["min_outer_margin_mm"], places=6)

    def test_only_small_permitted_artifacts(self):
        allowed = {"metrics.json", "summary.csv", "tests.log", "REPORT.md",
                   "complementarity_2x2.csv", "figures/decoupling_complementarity.png"}
        files = [p for p in OUT.rglob("*") if p.is_file()]
        self.assertEqual({p.relative_to(OUT).as_posix() for p in files}, allowed)
        self.assertLessEqual(sum(p.stat().st_size for p in files), 5_000_000)
