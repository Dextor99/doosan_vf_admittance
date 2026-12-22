from copy import deepcopy
from dataclasses import replace
import json
from random import Random
import unittest

from experiments import candidates as source
from experiments.baselines import CONFIG
from experiments.peak_data import read
from policy.baselines import compare, rank
from policy.candidates import Candidate, Check, Screen, propose, screen
from policy.envelope import Bounds


class BaselineTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = json.loads(CONFIG.read_bytes())
        cls.menu = json.loads(source.CONFIG.read_bytes())
        cls.jobs, cls.meta, cls.peg = source.inputs(cls.menu)
        cls.actions = propose("peg", cls.menu)
        cls.limits = cls.peg.base["example_limits"]
        cls.view = {"vision": {"values": [{"tip_m": [.000125, 0., 0.]}]}}

    def action(self, name, dx=0., dz=.0001, factor=.5):
        margins = tuple(abs(x)*factor for x in Bounds(**self.limits))
        return Check(Candidate(name, (dx, 0., dz, 0., 0., 0.)), (), margins)

    def ranked(self, method, *checks):
        return rank(method, Screen(("mouth",), checks), "peg", self.view, self.cfg, self.limits)

    def test_different_rankings_same_progress(self):
        straight, aligned = self.action("straight"), self.action("aligned", -.000125)
        analytic = self.ranked("B2", aligned, straight)
        self.assertEqual(analytic.choice, "straight")
        self.assertAlmostEqual(analytic.scores[0].value, .3)
        self.assertAlmostEqual(analytic.scores[1].value, .23)
        g = self.ranked("G", straight, aligned)
        self.assertEqual(g.choice, "aligned")
        self.assertEqual(g.scores[0].residual, 0.)
        self.assertEqual(self.ranked("G", straight, self.action("near", -.000125, .00009999)).choice,
                         "straight")

    def test_clipped_minimum_and_stable_ties(self):
        a, b = self.action("a", factor=2.), self.action("b", factor=1.)
        for method in ("G", "B1", "B2"):
            self.assertEqual(self.ranked(method, b, a).scores, self.ranked(method, a, b).scores)
            self.assertEqual(self.ranked(method, b, a).choice, "a")
        a = replace(a, margins=a.margins[:-1]+(.0002,))
        scores = self.ranked("B1", a, b).scores
        self.assertEqual(scores, self.ranked("B2", a, b).scores)
        self.assertEqual(scores[0].margin, 1.)
        self.assertAlmostEqual(scores[1].margin, .1)
        self.assertEqual(scores[0].action_id, "b")
        self.assertEqual(self.ranked("G", a, b).choice, "a")

    def test_empty_single_and_invalid(self):
        a = self.action("a")
        bad = replace(self.action("bad"), margins=(float("nan"),)*6)
        blocked = replace(bad, reasons=("unsupported_step",))
        for method in ("B1", "B2", "G"):
            self.assertEqual(self.ranked(method, blocked).status, "empty")
            self.assertEqual(self.ranked(method, blocked, a).choice, "a")
            self.assertEqual(self.ranked(method, blocked, a).scores, ())
        with self.assertRaises(ValueError):
            self.ranked("B2", bad, a)
        with self.assertRaises(ValueError):
            self.ranked("B0", a)

    def test_b1_removes_only_box_and_cone(self):
        settings, parent, _, _, path = self.jobs[0]
        log = read(path, self.meta, parent["episode_id"]+"/sensors.json")["decision"]
        view = source.visible(log, settings["sensors"])
        peg = replace(self.peg, base=dict(self.peg.base, fixed_angle_rad=.005))
        b1, b2, g = compare("peg", self.menu, view, self.actions, peg, self.cfg)
        self.assertIs(b2.result, g.result)
        self.assertEqual(b2.result, screen("peg", self.menu, view, self.actions, peg))
        zero = deepcopy(view)
        zero["vision"]["values"][-1].update(half_width_m=[0.]*3, half_angle_rad=0.)
        self.assertEqual(b1.result, screen("peg", self.menu, zero, self.actions, self.peg))
        self.assertNotEqual(b1.result, b2.result)
        zero["vision"]["values"][-1]["axis"] = [0., 0., -1.]
        for r in compare("peg", self.menu, zero, self.actions, peg, self.cfg):
            self.assertTrue(all(c.reasons == ("invalid_geometry",) for c in r.result.checks))

    def test_archive_invariance(self):
        rng = Random(27)
        changes = 0
        for settings, parent, _, _, path in self.jobs:
            log = read(path, self.meta, parent["episode_id"]+"/sensors.json")["decision"]
            view = source.visible(log, settings["sensors"])
            before = compare("peg", self.menu, view, self.actions, self.peg, self.cfg)
            log["true_offset_m"] = [1., 2., 3.]
            for k in ("vision", "pose", "wrist"):
                frames = log[k]["frames"]
                frames.append(dict(frames[-1], sampled=1200, received=1201, value={}))
            actions = list(self.actions)
            rng.shuffle(actions)
            after = compare("peg", self.menu, source.visible(log, settings["sensors"]),
                            actions, self.peg, self.cfg)
            self.assertEqual(before, after)
            b1, b2, g = before
            self.assertIs(b2.result, g.result)
            self.assertEqual(b2.choice, g.choice)
            self.assertEqual(len(b1.result.allowed), 2)
            changes += b1.choice != b2.choice
        self.assertEqual(changes, 8)
