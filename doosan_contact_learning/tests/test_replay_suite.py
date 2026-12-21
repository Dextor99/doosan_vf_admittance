import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from contact_sim.fixture import ChamferBore
from contact_sim.snapshot import Snapshot
from experiments import replay_suite as suite
from experiments.review import depth_counts, peaks
from experiments.records import ROOT


class SuiteTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(suite.CONFIG.read_text())

    def test_load_and_release_require_contact_history(self):
        case = self.cfg["cases"][-1]
        force = suite.forcing(self.cfg, case, .0005, 46)
        fine = suite.forcing(self.cfg, case, .00025, 46)
        np.testing.assert_array_equal(fine, np.repeat(force, 2, axis=0))
        self.assertTrue(force[2959, 1] < 0)
        self.assertEqual(force[2960, 1], 0)
        for count, fy in ((0, 0), (1, -.008)):
            with self.assertRaises(RuntimeError):
                suite.check_stage(case, dict(contacts=0), (0, fy), count, .001)
        suite.check_stage(case, dict(contacts=0), (0, 0), 1, .001)

    def test_tip_fit_is_distinct_from_positive_depth(self):
        bore = ChamferBore()
        def depth(d, x):
            return suite.fitted_depth(dict(depth_m=d, x_m=x, y_m=0), bore)
        self.assertEqual(depth(-.001, 0), 0)
        self.assertEqual(depth(.0005, .0006), .0005)
        self.assertEqual(depth(.002, .0006), 0)
        self.assertEqual(depth(.002, .0004), .002)

    def test_contact_orders_and_queue(self):
        with TemporaryDirectory(dir=ROOT) as tmp:
            case = self.cfg["cases"][2]
            factors = suite.variants(self.cfg["plant"])["base"]
            info, checks, pair = suite.run_case((self.cfg, 2, case, Path(tmp), "test", "base", factors))
            self.assertEqual([c["branch"] for c in checks],
                             ["ABA_1_A", "ABA_2_B", "ABA_3_A", "BAB_1_B", "BAB_2_A", "BAB_3_B"])
            self.assertTrue(all(c["equal"] and c["decisions"] > 0 for c in checks))
            self.assertEqual(pair["first_position"], info["first_command_step"] + 1)
            snap = Snapshot.load(Path(tmp)/"x_pos.npz")
            self.assertEqual(len(snap.restore().records["sensors"]["pending"]), info["pending"])
            self.assertGreater(info["pending"], 0)

    def test_review_depth_and_feedback(self):
        case = dict(dt_s=".0005", segments="32", orientation="face", ccd_tolerance="1e-12", case="+x")
        pairs = [dict(case, off_final_depth_m=.00490, on_final_depth_m=.00498)]
        self.assertEqual([(r["off"], r["on"]) for r in depth_counts(pairs)],
                         [(1, 1), (0, 1), (0, 1), (0, 0)])
        commands = [dict(case, feedback_x_task_n=.003, feedback_y_task_n=-.004)]
        self.assertAlmostEqual(peaks(pairs, commands)[0]["feedback_peak_n"], .005)
        with self.assertRaises(ValueError):
            peaks(pairs, [])
