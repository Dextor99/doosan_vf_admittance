import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest


from experiments import matching as m


class MatchingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = json.loads(m.CONFIG.read_bytes())
        cls.settings, cls.prior, _, _, _ = m.inputs(cls.cfg)
        cls.plan, cls.groups = m.register(cls.cfg, cls.settings, cls.prior)
        cls.limits = dict.fromkeys(m.FIELDS, 1.)
        cls.base = dict(modes=("mouth",), **dict.fromkeys(m.FIELDS, 0.))

    def test_unique_and_frozen_parent_design(self):
        rows = self.plan["episodes"]
        self.assertEqual(len(set(self.groups.values())), 60)
        self.assertEqual(self.plan, m.register(self.cfg, self.settings, self.prior)[0])
        self.assertEqual(len({r["block"] for r in rows}), 30)
        for a, b in zip(rows[::2], rows[1::2]):
            self.assertEqual(a["block"], b["block"])
            self.assertEqual((a["side"], b["side"]), (-1, 1))
        with self.assertRaises(ValueError):
            m.register(self.cfg, self.settings, self.prior+rows[:1])

    def test_wrist_fixed_boundary_and_strict_difference(self):
        for tip, force, expected in [(1., 2., ""), (1.01, 2., "tip_m"), (0., 1., "weak_contrast")]:
            other = dict(self.base, tip_m=tip, force_n=force)
            r = m.assess("wrist", self.base, other, self.limits)
            self.assertEqual(r["reason"], expected)

    def test_vision_requires_moment_and_force(self):
        other = dict(self.base, tip_m=2., moment_nm=2., force_n=2.)
        self.assertEqual(m.assess("vision", self.base, other, self.limits)["reason"],
                         "force_n|moment_nm")

    def test_history_requires_opposite_trends(self):
        a = dict(self.base, trend_n=-2.)
        for k, bad in [("feedback_m", 2.), ("age_s", 2.), ("tip_m", 2.), ("moment_nm", 2.)]:
            b = dict(self.base, trend_n=2., **{k: bad})
            self.assertIn(k, m.assess("history", a, b, self.limits)["reason"])
        for trend, reason in [(2., ""), (-4., "same_trend")]:
            b = dict(self.base, trend_n=trend)
            self.assertEqual(m.assess("history", a, b, self.limits)["reason"], reason)

    def test_missing_and_ambiguous(self):
        self.assertEqual(m.assess("vision", None, self.base, self.limits)["reason"], "invalid_observation")
        for modes in ((), ("mouth", "inside"), ("approach",), ("inside",)):
            b = dict(self.base, modes=modes, tip_m=2.)
            self.assertEqual(m.assess("vision", self.base, b, self.limits)["reason"], "stage")

    def test_caliper_floors_and_order(self):
        data = [dict.fromkeys(m.FIELDS, i+1.) for i in range(28)]
        for r in data:
            r.update(age_s=0., feedback_m=0.)
        limits = m.calibrate(self.cfg, self.settings, data)
        self.assertEqual(limits["force_n"], 27.)
        self.assertEqual(limits["age_s"], .00025)
        self.assertAlmostEqual(limits["feedback_m"], .00002)
        self.assertEqual(limits, m.calibrate(self.cfg, self.settings, data[::-1]))

    def test_future_and_truth_are_excluded(self):
        p = self.plan["episodes"][40]
        with TemporaryDirectory(dir=m.ROOT/".tmp") as tmp:
            folder = Path(tmp)/p["episode_id"]
            v, _ = m.capture((self.settings, self.cfg, p, Path(tmp), False))
            self.assertEqual(v, m.verify_snapshot(folder, self.cfg))
            frames = json.loads((folder/"frames.json").read_bytes())
            for k in m.CHANNELS:
                frames[k].append(dict(frames[k][-1], sampled=1200, received=1201, value={}))
            altered = m.project(frames, 1200, .00025, self.settings["sensors"])
            altered.update(true_offset=999, Y=999, action="changed")
            a, b = (m.features(x, self.settings) for x in (v, altered))
            self.assertEqual(m.distances(a, b), dict.fromkeys(m.FIELDS, 0.))
            altered["wrist"]["values"][-1]["wrench"][0] += .01
            self.assertGreater(m.distances(a, m.features(altered, self.settings))["force_n"], .009)
            frames["wrist"].pop(0)
            self.assertIsNone(m.project(frames, 1200, .00025, self.settings["sensors"]))
