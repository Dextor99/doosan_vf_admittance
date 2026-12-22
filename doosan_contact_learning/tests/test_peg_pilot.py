from copy import deepcopy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np

from experiments import peg_pilot as pp


class PilotTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = json.loads(pp.CONFIG.read_bytes())
        cls.plan = pp.design(cls.cfg)

    def test_plan_is_stable_disjoint_and_balanced(self):
        self.assertEqual(self.plan, pp.design(self.cfg))
        groups, conflicts = pp.partition(self.plan)
        self.assertFalse(conflicts)
        self.assertEqual(len(set(x["group_id"] for x in groups)), 102)
        for key in ("initial_family", "part_id", "fixture_family", "seed", "parent_id"):
            self.assertEqual(len(set(r[key] for r in self.plan["episodes"])), 102)
        for s in pp.STAGES:
            for role, n in self.cfg["counts"].items():
                subset = [r for r in self.plan["episodes"] if r["planned_stage"] == s
                          and r["locked_role"] == role]
                self.assertEqual(len(subset), n)
                self.assertEqual({r["action"] for r in subset}, set(pp.ACTIONS))
                self.assertEqual({r["friction"] for r in subset}, {.3, .7})

    def test_conflict_prevents_collection(self):
        plan = deepcopy(self.plan)
        plan["episodes"][20]["part_id"] = plan["episodes"][0]["part_id"]
        with TemporaryDirectory() as out:
            path = Path(out)
            with self.assertRaisesRegex(ValueError, "independent"):
                pp.freeze(SimpleNamespace(path=path, parameters=self.cfg), plan)
            self.assertFalse((path/"split.json").exists())
            self.assertIn("part_id", (path/"conflicts.csv").read_text())

    def test_visible_mode_and_ambiguity(self):
        def modes(z, f):
            view = dict(vision=dict(values=[dict(tip_m=[0, 0, z])]),
                        wrist=dict(values=[dict(wrench=[0, 0, f, 0, 0, 0])]),
                        planned_stage="inside", true_error=2.)
            return pp.classify(view, self.cfg)[0]
        self.assertEqual(modes(-.001, 0), ["approach"])
        self.assertEqual(modes(.0001, -.02), ["approach", "mouth"])
        self.assertEqual(modes(.001, -.02), ["mouth", "inside"])
        self.assertEqual(modes(.0005, 0), [])
        self.assertEqual(modes(.002, 0), ["inside"])

    def test_initial_penetration_is_retained(self):
        r = deepcopy(self.plan["episodes"][68])
        r["initial"] = [.001, 0, .015]
        with TemporaryDirectory() as out:
            row = pp.simulate(self.cfg, r, Path(out))
            self.assertEqual(row["status"], "initial_penetration")
            self.assertGreater(row["initial_penetration_m"], 0)
            self.assertFalse((Path(out)/"visible.json").exists())

    def test_peaks_between_horizons_and_missing_steps(self):
        trace = np.zeros((801, 14))
        trace[:, 0] = np.arange(len(trace))
        trace[613, -6] = -2
        trace[640, -6] = 1
        trace[800, -1] = .03
        with TemporaryDirectory() as out:
            path = Path(out)
            np.save(path/"trace.npy", trace)
            t, p = pp.labels(path, 600, 40)
            self.assertEqual([x["ms"] for x in t], [20, 40, 60, 80, 100])
            self.assertEqual((t[0]["fx_n"], t[-1]["mz_nm"]), (1, .03))
            self.assertEqual((p["fx_n"], p["force_n_step"]), (-2, 613))
            np.save(path/"trace.npy", trace[:-1])
            with self.assertRaises(ValueError):
                pp.labels(path, 600, 40)

    def test_reversing_future_action_preserves_visible_history(self):
        r = self.plan["episodes"][34]
        with TemporaryDirectory() as out:
            a, b = Path(out)/"a", Path(out)/"b"
            a.mkdir()
            b.mkdir()
            x = pp.simulate(self.cfg, dict(r, delta=[.0001, 0, 0]), a)
            y = pp.simulate(self.cfg, dict(r, delta=[-.0001, 0, 0]), b)
            self.assertEqual(x, y)
            self.assertEqual((a/"visible.json").read_bytes(), (b/"visible.json").read_bytes())
            log = json.loads((a/"sensors.json").read_bytes())
            self.assertEqual(len(log["raw_wrist"]), 201)
            for key in pp.CHANNELS:
                for msg in log["decision"][key]["frames"]:
                    self.assertLessEqual(msg["sampled"], msg["received"])
                    self.assertLessEqual(msg["received"], x["decision_step"])
            diff = np.load(a/"trace.npy") - np.load(b/"trace.npy")
            np.testing.assert_array_equal(diff[:600], 0)
            self.assertAlmostEqual(diff[-1, 4], .0002)

    def test_empty_coverage_is_explicit(self):
        gaps = pp.coverage([], self.cfg)
        self.assertTrue(gaps and all(x["status"] == "missing" for x in gaps))
