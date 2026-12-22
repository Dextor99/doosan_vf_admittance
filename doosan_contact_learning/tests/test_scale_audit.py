import json
import unittest

import numpy as np

from experiments import scale_audit as sa


class ScaleAuditTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = json.loads(sa.CONFIG.read_bytes())
        cls.parents, cls.model = sa.inputs(cls.cfg)

    def test_unique_fitting_families(self):
        self.assertEqual(len({p["group_id"] for p in self.parents}), 12)
        for stage in sa.STAGES:
            subset = [p for p in self.parents if p["planned_stage"] == stage]
            self.assertEqual({p["sector"] for p in subset}, set(range(4)))
            for p in subset:
                self.assertEqual(p["locked_role"], "model_fit")
                self.assertIn(p["group_id"], self.model["fit_groups"])

    def test_source_and_model_tampering(self):
        for field in ("source_sha256", "model_sha256"):
            with self.assertRaises(ValueError):
                sa.inputs(dict(self.cfg, **{field:"invalid"}))

    def test_menu_units(self):
        menu = list(sa.menu(self.cfg["steps_mm"]))
        self.assertEqual(len(menu), 19)
        self.assertEqual(len({tuple(d) for a, mm, d in menu}), 19)
        for _, mm, d in menu:
            self.assertAlmostEqual(np.linalg.norm(d)*1000, mm)
        np.testing.assert_allclose(np.sum([d for a, mm, d in menu], axis=0), 0)

    def test_snapshot_and_baseline(self):
        row = self.parents[4]
        folder = sa.ROOT/"outputs"/"peg_pilot"/self.cfg["source"]/row["episode_id"]
        snap, _ = sa.snapshot(folder, row, self.cfg, "base", .0005)
        ref = np.load(folder/"trace.npy")[600:]
        t = sa.branch(snap, row["delta"])
        zero = sa.branch(snap, (0,0,0))
        np.testing.assert_allclose(t[:,:10], ref[:, [1,2,3,7,8,9,10,11,12,13]], atol=1e-12, rtol=0)
        np.testing.assert_array_equal(t[0,:3], zero[0,:3])
        np.testing.assert_array_equal(t, sa.branch(snap, row["delta"]))
        finer, _ = sa.snapshot(folder, row, self.cfg, "base", .00025)
        self.assertEqual(len(sa.branch(finer, row["delta"])), 401)

    def test_causal_filter_weights(self):
        x = np.arange(49)
        filtered = []
        prev = 0.
        for value in x:
            prev = .4*value+.6*prev
            filtered.append(prev)
        self.assertAlmostEqual(sa.weights() @ x, np.mean(filtered[-8:]))

    def test_unobservable_ties_and_noise(self):
        signals = np.zeros((4,49,3))
        signals[1,:,0] = .001
        signals[2,:,1] = -.002
        q = sa.noisy_order(signals,0.,.01,16,1)
        self.assertEqual((q["excluded"],q["ties"],q["correct"]), (1,32,0))
        self.assertEqual(sa.noisy_order(signals,0.,0.,16,1)["correct"], 32)
        self.assertEqual(sa.noisy_order(signals,.02,0.,16,1), sa.noisy_order(signals,.02,0.,16,1))

    def test_window_keeps_endpoint_and_excludes_previous_boundary(self):
        from experiments.scale_check import effect, compare
        t = np.zeros((41,11))
        t[0,4] = 100
        t[-1,4] = 2
        x = effect(t, np.zeros_like(t), 500)
        np.testing.assert_allclose(x, [[2,0,0],[.05,0,0]])
        self.assertEqual(compare(x,x)["mean_diff_n"],0)
        np.testing.assert_allclose(effect(t,t,500), 0)
