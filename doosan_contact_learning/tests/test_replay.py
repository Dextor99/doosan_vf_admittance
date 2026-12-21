import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

from experiments import records, replay


class ReplayTests(unittest.TestCase):
    def test_command_staircase(self):
        for action, scale in (("A", 0.), ("B", -1.)):
            offset = replay.correction(action, 80, 40, 1.)
            for step, fraction in [(40, 0), (80, .2), (120, .4), (240, 1), (280, 1)]:
                self.assertEqual(offset(step), (scale*fraction, 0., 0.))
        with self.assertRaises(ValueError):
            replay.correction("other", 80, 40, 1.)

    def test_first_difference_and_termination(self):
        rows = [dict(step=i, time_s=i*.001, constraint_norm_n=.1, action="A",
                     exit_reason="finished" if i == 4 else "") for i in range(5)]
        x = np.zeros((5, 3))
        def check(candidate, state, step, field):
            result = replay.compare("test", (rows, x), (candidate, state))
            self.assertFalse(result["equal"])
            self.assertEqual(result["first_step"], step)
            self.assertEqual(result["first_time_s"], step*.001)
            self.assertIn(field, result["fields"])
            return result
        y = x.copy()
        y[2, 0] = 1e-9
        self.assertEqual(check(rows, y, 2, "integration_end")["max_state_abs"], 1e-9)
        changed = [dict(r) for r in rows]
        changed[1]["action"] = "B"
        changed[3]["constraint_norm_n"] = .4
        self.assertAlmostEqual(check(changed, y, 1, "action")["peak_delta_n"], .3)
        check(rows[:-1], x[:-1], 4, "length")
        check(rows[:-1]+[dict(rows[-1], exit_reason="stop")], x, 4, "exit_reason")

    def test_replay_both_orders(self):
        with TemporaryDirectory(dir=records.ROOT) as tmp, patch.object(records, "OUTPUTS", Path(tmp)):
            folder = replay.run()
            with (folder/"replay_diff.csv").open() as f:
                diffs = list(csv.DictReader(f))
            self.assertEqual("".join(d["branch"][-1] for d in diffs), "ABABAB")
            for d in diffs:
                self.assertEqual(d["equal"], "True")
                self.assertEqual(float(d["max_state_abs"]), 0)
                self.assertEqual(float(d["peak_delta_n"]), 0)
            info = json.loads((folder/"summary.json").read_text())
            self.assertLess(info["snapshot_step"], info["first_command_step"])
            self.assertLess(info["B"]["final_radius_mm"], info["A"]["final_radius_mm"])
            self.assertTrue((folder/"figures"/"branches.png").is_file())
