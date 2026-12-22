import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from contact_sim.snapshot import Snapshot
from experiments import branch as b
from experiments.candidates import visible


class BranchTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = json.loads(b.CONFIG.read_bytes())
        jobs, meta, cls.ctx = b.inputs(cls.cfg)
        cls.job = next(j for j in jobs if j[1]["episode_id"] == cls.cfg["pilot_episode"])
        cls.parent = cls.job[1]
        tmp = TemporaryDirectory(dir=b.ROOT/".tmp")
        cls.addClassCleanup(tmp.cleanup)
        cls.folder = Path(tmp.name)/cls.parent["episode_id"]
        cls.d = b.prepare(cls.job, meta, cls.ctx, cls.folder)
        cls.snap = Snapshot.load(cls.folder/"initial.npz")
        cls.view = json.loads((cls.folder/"visible.json").read_bytes())
        cls.actions = [c.action for c in cls.d.result.allowed]

    def test_disjoint_trials_and_absolute_grid(self):
        for invalid in (dict(common=[0, 0]), dict(recheck=[2]), dict(training=True),
                        dict(action_release=True), dict(segment_ms=99)):
            with self.assertRaises(ValueError):
                b.inputs(dict(self.cfg, **invalid))
        f = b.disturbance(self.cfg, 123, 0)
        self.assertEqual(f.shape, (2800, 3))
        self.assertFalse(f[:1200].any())
        self.assertFalse(f[:, 2].any())
        np.testing.assert_array_equal(f[1200], f[1279])
        self.assertFalse(np.array_equal(f[1200], f[1280]))
        self.assertFalse(np.array_equal(f, b.disturbance(self.cfg, 123, 4)))

    def test_unperturbed_matches_archived_physics(self):
        for a, alias in zip(self.actions, ("+z", "-z"), strict=True):
            _, trace, _ = b.segment(self.snap, a, self.view)
            old = np.load(self.job[-1]/self.parent["episode_id"]/(alias+".npy"))
            np.testing.assert_array_equal(trace[:, [0,1,4,5,6,10,11,12,13,14,15]], old)

    def test_restore_and_independent_observations(self):
        source = self.snap.restore()
        source.forces_n = b.disturbance(self.cfg, self.parent["seed"], 0)
        snap = Snapshot.capture(source)
        a, r = self.actions
        end, first, view = b.segment(snap, a, self.view)
        other, retreat, other_view = b.segment(snap, r, self.view)
        np.testing.assert_array_equal(first[0, 2:7], retreat[0, 2:7])
        np.testing.assert_array_equal(end.restore().forces_n, other.restore().forces_n)
        self.assertNotEqual(view, other_view)
        again, repeated, same = b.segment(snap, a, self.view)
        np.testing.assert_array_equal(first, repeated)
        self.assertEqual(view, same)
        self.assertEqual(end.integration, again.integration)
        self.assertEqual(end.metadata, again.metadata)
        self.assertEqual(end.restore().step, 1600)
        self.assertTrue(end.restore().records["sensors"]["pending"])
        path = self.folder/"cut.npz"
        end.save(path)
        _, continuation, _ = b.segment(Snapshot.load(path), a, view)
        np.testing.assert_array_equal(first[-1, 2:7], continuation[0, 2:7])
        np.testing.assert_array_equal(continuation, b.segment(end, a, view)[1])
        np.testing.assert_allclose(continuation[-1, 7:10]-first[-1, 7:10], [0,0,-.0001], atol=1e-16)

    def test_visibility_and_positive_control(self):
        log = json.loads((self.folder/"sensors.json").read_bytes())["decision"]
        for k in b.CHANNELS:
            buf = log[k]["frames"]
            buf.append(dict(buf[-1], received=1201, sampled=1200, value={}))
        sensors = self.job[0]["sensors"]
        self.assertEqual(b.decide(visible(log, sensors), self.ctx), self.d)
        log["vision"]["frames"][0]["value"]["tip_m"][2] = -.002
        self.assertIsNone(b.decide(visible(log, sensors), self.ctx).choice)
        log["wrist"]["frames"].pop(0)
        self.assertIsNone(visible(log, sensors))
        self.assertIsNone(b.decide(None, self.ctx).choice)

    def test_physical_peak_and_retreat(self):
        t = np.zeros((401, len(b.COLUMNS)))
        t[:, 2] = np.linspace(.001, 0., 401)
        t[:, 10] = .01
        t[400, 13] = .003
        r = b.measure(t, self.parent, self.ctx)
        self.assertEqual(r["violations"], "bending_max_nm")
        self.assertEqual(r["best_fit_m"], .001)
        self.assertAlmostEqual(r["retreat_m"], .001)
        self.assertAlmostEqual(r["lateral_impulse_ns"], .001)
        t[:, 4] = .01
        self.assertEqual(b.measure(t, self.parent, self.ctx)["best_fit_m"], 0.)
