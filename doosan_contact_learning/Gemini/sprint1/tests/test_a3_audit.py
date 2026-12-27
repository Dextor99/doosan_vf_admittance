import json
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from assembly_lab.physics import Simulation
from Gemini.sprint1.src.a2_geometry import FIXTURES, design
from Gemini.sprint1.src.a3_archives import D12, Frame, OUT, Window, records, snapshot
from Gemini.sprint1.src.a3_score import contact_center, score
from Gemini.sprint1.src.analyze_a3 import (STEPS, audit, compare, groups, load, metrics,
                                           split, worst)
from Gemini.sprint1.src.a3_theorem import wrap
from policy.v70_signature import classify


class PhysicalEvidence(unittest.TestCase):
    def test_centroid_preserves_normal_weights_including_opposing_lateral_forces(self):
        frame = SimpleNamespace(arms=np.array([[20., 0., -20.], [0., 20., -19.]]),
                                normals=np.array([1., 3.]))
        np.testing.assert_array_equal(contact_center(frame), [5., 15., -19.25])

    def test_native_snapshot_restores_pose_without_stepping(self):
        d = design(FIXTURES[8], (0.,)*5)
        sim = Simulation(d)
        raw = np.zeros((3, 8))
        raw[:, 0] = np.arange(3)*sim.dt
        raw[:, 1:8] = sim.data.qpos
        raw[:, 1:4] *= 1000
        with patch.object(sim, "advance", side_effect=AssertionError("trajectory integration")):
            frame = snapshot(sim, raw, 2, 2, np.zeros(6), np.zeros(6))
            self.assertEqual(frame.modes, ())
            np.testing.assert_array_equal(frame.residual, np.zeros(6))
            with self.assertRaises(ValueError):
                snapshot(sim, raw, 2, 2, np.zeros(6), np.ones(6))

    def test_g3_mode_decision_invariant_to_pose_and_contact_id_truth(self):
        pose = np.array([3., 2., 50., 1., 0., 0., 0.])
        f = np.array([0., 0., 2.])
        arm = np.array([25., 0., -20.])
        w = np.r_[f, np.cross(arm, f)*.001]
        frame = Frame(20, pose, w, w, arm[None], np.array([2.]), f[None],
                      np.zeros((1, 3)), np.zeros((1, 3)), ("post",), np.zeros(6))
        win = Window("artificial", "G3", FIXTURES[6], 3, pose.copy(), [frame], "digest")
        a = score(win)
        frame.modes = ("rim",)
        frame.pose = np.array([1., 0., 38., 1., 0., 0., 0.])
        win.initial[:2] *= -1
        b = score(win)
        self.assertNotEqual(a["correction_deg"], b["correction_deg"])
        self.assertNotEqual(a["true_mode"], b["true_mode"])
        for key in ("mode_result", "post_compatible", "rim_compatible", "separation_margin_mm",
                    "mode_distance_mm", "rho_post_mm", "rho_rim_mm"):
            self.assertEqual(a[key], b[key])

    def test_d12_original_estimator_no_truth_during_selection(self):
        table = records(D12/"windows.csv")
        with np.load(D12/"windows.npz", allow_pickle=False) as data:
            self.assertEqual(len(table), 96)
            n = 0
            for j, row in enumerate(table):
                direction, ix, meta = classify(data["samples"][j], data["poses"][j], data["height"][j])
                self.assertEqual(row["status"], meta["status"])
                self.assertEqual(len(ix), int(row["frames"]))
                if direction is not None:
                    n += 1
                    xy = data["truth"][j]
                    angle = np.degrees(np.arccos(np.clip(-xy@direction/np.linalg.norm(xy), -1, 1)))
                    self.assertAlmostEqual(angle, float(row["error_deg"]))
            self.assertEqual(n, 49)


class PublishedEvidence(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = load()
        cls.valid = [r for r in cls.rows if r["trigger"]]

    def test_accounting_and_tampering(self):
        audit(self.rows)
        self.assertEqual(len(self.valid), 532)
        with self.assertRaises(ValueError):
            audit(self.rows[1:])
        for key in ("contact_point_err_mm", "geom_offset_deg", "sensor_deg", "rho_bound_mm"):
            changed = dict(self.rows[0], **{key: self.rows[0][key]+1})
            with self.assertRaises((AssertionError, ValueError)):
                audit([changed, *self.rows[1:]])

    def test_single_multi_and_strict_premises_are_distinct(self):
        parts = split(self.valid)
        self.assertEqual([len(parts[k]) for k in ("single", "multi", "single_premises")], [323, 209, 217])
        for r in parts["single_premises"]:
            self.assertTrue(r["covered_contact"])
            self.assertFalse(r["is_multipoint"])
            self.assertLessEqual(abs(r["height_err_mm"]), r["dz_bound_mm"])
            self.assertTrue(r["noise_ok"])
        self.assertTrue(any(not r["covered_contact"] for r in parts["multi"]))

    def test_worst_tilt_case_reconciles_window_and_single_frame(self):
        r = worst(self.rows)[0]
        self.assertEqual(r["case"], "D12-23-H40")
        self.assertAlmostEqual(r["legacy_error_deg"], 35.7174444, places=6)
        self.assertEqual(r["multipoint_frames"], 0)
        self.assertAlmostEqual(abs(wrap(sum(r[k] for k in STEPS))), r["legacy_error_deg"])
        self.assertGreater(r["correction_dir_err_deg"], r["legacy_error_deg"])
        self.assertLess(r["contact_azimuth_err_deg"], 15.)
        self.assertIsNone(r["alpha_bound_deg"])

    def test_g3_strict_vs_pointwise_and_state_misses(self):
        g = dict(groups(self.valid))
        self.assertEqual(len(g["G3_3ms"]), 64)
        self.assertTrue(all(r["mode_result"] == "overlap" for r in g["G3_3ms"]))
        self.assertEqual(sum(not r["post_compatible"] for r in g["G3_3ms"]), 1)
        bad = [r for r in self.valid if r["initial_state_covered"] is False]
        self.assertEqual(len(bad), 2)
        self.assertTrue(all(r["is_multipoint"] and r["covered_contact"] for r in bad))

    def test_undefined_angular_guarantee_has_no_finite_denominator(self):
        row = next(r for r in compare(self.rows) if r["group"] == "G4_3ms"
                   and r["bound"] == "alpha_bound_deg" and r["subset"] == "all")
        self.assertEqual(row["finite_n"], 0)
        self.assertIsNone(row["finite_contact_rate"])
        self.assertEqual(row["fallback_mean_width_deg"], 360.)

    def test_metrics_and_tables_are_reproducible(self):
        expected = json.loads((OUT/"metrics.json").read_text(encoding="utf-8"))
        actual = metrics(self.rows)
        for key in actual.keys()-{"environment"}:
            self.assertEqual(actual[key], expected[key], key)
        for name, table in (("coverage_comparison.csv", compare(self.rows)),
                            ("error_decomposition.csv", worst(self.rows))):
            expected = records(OUT/name)
            self.assertEqual(len(expected), len(table))
            for a, b in zip(expected, table):
                for key, value in b.items():
                    if isinstance(value, float):
                        self.assertAlmostEqual(float(a[key]), value)
                    else:
                        self.assertEqual(a[key], "" if value is None else str(value))

    def test_only_approved_artifacts(self):
        allowed = {"REPORT.md", "tests.log", "figures/bearing_error_envelope.png",
                   "inversion_audit.csv", "coverage_comparison.csv", "error_decomposition.csv", "metrics.json"}
        files = [p for p in OUT.rglob("*") if p.is_file()]
        self.assertEqual({p.relative_to(OUT).as_posix() for p in files}, allowed)
        self.assertLessEqual(sum(p.stat().st_size for p in files), 5_000_000)
