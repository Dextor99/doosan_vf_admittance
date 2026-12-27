from collections import Counter
from hashlib import sha256
import json
import unittest

import numpy as np

from Gemini.sprint1.src.analyze_a1 import audit, edges, load, metrics
from Gemini.sprint1.src.run_a1 import (GAPS, MODES, OUT, YAWS, grid, historical,
                                      mirror_cases, run_pair, setup)


class ProtocolTests(unittest.TestCase):
    def test_grid_covers_residuals_without_goal_correction(self):
        cells = list(grid())
        self.assertEqual(len(cells), 27*(9+3+2))
        self.assertEqual(len(list(mirror_cases())), 140)
        self.assertEqual({t.yaw for t in cells if t.group == "yaw"}, set(YAWS))
        self.assertEqual({(t.rim, t.post) for t in cells}, {(0,0), (1,1), (2,2), (0,2), (2,0)})
        for t in cells[:27]:
            d, delta, turn = setup(t)
            p = d.parts[3]
            self.assertEqual(d.parts[2].size[1], 30)
            np.testing.assert_array_equal(delta, [0., 0.])
            self.assertEqual(turn, 0.)
            if t.group == "translation":
                self.assertAlmostEqual(25*np.cos(np.pi/48)-22-np.hypot(*p.pos[:2]), t.gap)
                self.assertAlmostEqual(np.degrees(np.arctan2(p.pos[1], p.pos[0])), t.az)
                self.assertEqual(p.angles, (0., 0., 0.))
            else:
                self.assertEqual(p.pos[:2], (0., 0.))
                self.assertEqual(p.angles[2], t.yaw)

    def test_historical_denominators_and_fixed_protocol(self):
        jobs = list(historical())
        self.assertEqual(Counter((t.group, t.rim) for t in jobs),
                         {("flat",1):23, ("D12",1):18, ("D12",2):18, ("gate_off",1):18})
        self.assertEqual(len({t.case for t in jobs if t.group == "flat"}), 23)
        for w in (1, 2):
            self.assertEqual(Counter(t.clearance for t in jobs if t.group == "D12" and t.rim == w),
                             {3:14, 4:2, 5:2})

    def test_d12_replay_includes_exact_trajectory_check(self):
        job = next(t for t in historical() if t.case == "D055" and t.group == "D12")
        rows = run_pair(job)
        self.assertEqual([r["mode"] for r in rows], list(MODES))
        self.assertEqual(rows[0]["reason"], "timeout")
        self.assertFalse(rows[0]["physically_seated"])
        self.assertTrue(all(r["lateral_gate"] for r in rows))
        self.assertEqual(len({r["fork"] for r in rows}), 1)

    def test_no_interpolation_across_failures(self):
        sample = [dict(target_gap_mm=g, strict_ok=i != 2) for i, g in enumerate(GAPS)]
        b = edges(sample, "strict_ok")
        self.assertEqual((b["last_pass_mm"], b["first_fail_mm"]), (.3, 0.))
        self.assertEqual(b["later_passes_mm"], list(GAPS[3:]))


class PublishedEvidence(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = load(OUT/"summary.csv")

    def test_csv_reconstructs_both_scores_and_all_cells(self):
        audit(self.rows)
        with self.assertRaises(ValueError):
            audit(self.rows[:-1])
        with self.assertRaises(ValueError):
            audit([dict(self.rows[0], physically_seated=False), *self.rows[1:]])

    def test_metrics_recomputed_and_versioned(self):
        expected = json.loads((OUT/"metrics.json").read_text(encoding="utf-8"))
        self.assertEqual(expected["summary_sha256"], sha256((OUT/"summary.csv").read_bytes()).hexdigest())
        actual = metrics(self.rows)
        for key in ("cells", "contact_ms", "yaw_by_command", "mirror_sensitivity",
                    "accounting", "main_3ms", "main_by_chamfer", "yaw_beyond_free_limit"):
            self.assertEqual(actual[key], expected[key])

    def test_no_large_or_unapproved_files(self):
        allowed = {"metrics.json", "summary.csv", "tests.log", "REPORT.md",
                   "figures/capture_vs_gap.png", "figures/yaw_vs_compliance.png"}
        files = [p for p in OUT.rglob("*") if p.is_file()]
        self.assertFalse({p.relative_to(OUT).as_posix() for p in files} - allowed)
        self.assertLess(sum(p.stat().st_size for p in files), 5_000_000)
