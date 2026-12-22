from copy import deepcopy
from dataclasses import replace
import csv
import json
from random import Random
import unittest

from experiments.candidates import CONFIG, inputs, visible
from experiments.peak_data import read
from experiments.records import ROOT
from policy.candidates import Candidate, choose, propose, screen, unique
from policy.envelope import Bounds


class CandidateTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = json.loads(CONFIG.read_bytes())
        cls.jobs, cls.meta, cls.peg = inputs(cls.cfg)
        cls.actions = propose("peg", cls.cfg)
        settings, parent, _, _, path = cls.jobs[0]
        cls.log = read(path, cls.meta, parent["episode_id"]+"/sensors.json")["decision"]
        cls.sensors = settings["sensors"]
        cls.view = visible(cls.log, cls.sensors)

    def check(self, view, **changes):
        return screen("peg", self.cfg, view, self.actions, replace(self.peg, **changes))

    def test_menus_independent_and_masked(self):
        cfg = deepcopy(self.cfg)
        cfg["peg"]["clearance_m"] *= 2
        for task, count in (("surface", 12), ("placement", 6)):
            actions = propose(task, cfg)
            self.assertEqual(actions, propose(task, self.cfg))
            self.assertEqual(len({a.delta for a in actions}), count)
            self.assertTrue(all(a.delta[3:] == (0.,)*3 for a in actions))
            result = screen(task, cfg, self.view, actions, self.peg)
            self.assertTrue(all(c.reasons == ("invalid_model",) for c in result.checks))
        self.assertEqual(len(self.actions), 11)

    def test_aliases_conflicts_and_menu_tampering(self):
        a, b = self.actions[:2]
        alias = Candidate("aaa", a.delta)
        self.assertEqual(unique([a, alias, a]), (alias,))
        self.assertEqual(unique([alias, a]), (alias,))
        with self.assertRaises(ValueError):
            unique([a, Candidate(a.action_id, b.delta)])
        for actions in (self.actions[1:], self.actions[1:]+(alias,)):
            with self.assertRaises(ValueError):
                screen("peg", self.cfg, self.view, actions, self.peg)
        with self.assertRaises(ValueError):
            screen("peg", dict(self.cfg, action_release=True), self.view, self.actions, self.peg)

    def test_exit_and_single_never_score(self):
        def fail(_):
            self.fail("unexpected score")
        self.assertEqual(choose(self.check(None), fail).status, "empty")
        view = deepcopy(self.view)
        view["pose"]["values"][-1]["reference_m"][2] = .02
        result = self.check(view)
        self.assertEqual([c.action.action_id for c in result.allowed], ["retreat"])
        self.assertIn("unreachable", next(c for c in result.checks if c.action.action_id == "advance_1_zero").reasons)
        self.assertEqual(choose(result, fail).status, "single")
        self.assertEqual(choose(result, fail).action_id, "retreat")

    def test_only_screened_choices_and_stable_ties(self):
        result = self.check(self.view)
        seen = []
        tied = choose(result, lambda c: seen.append(c.action.action_id) or 1.)
        self.assertEqual(seen, ["advance_1_zero", "retreat"])
        self.assertEqual(tied.action_id, min(seen))
        self.assertEqual(choose(result, lambda c: -c.action.delta[2]).action_id, "retreat")
        with self.assertRaises(ValueError):
            choose(result, lambda c: float("nan"))

    def test_invalid_inputs_and_ambiguous_modes(self):
        for channel, field, value, reason in [
            ("vision", "axis", [0, 0, -1], "invalid_geometry"),
            ("vision", "half_width_m", [0, -1, 0], "invalid_geometry"),
            ("vision", "tip_m", [0, 0, 0], "unsupported_mode"),
            ("wrist", "wrench", [float("nan")]*6, "invalid_observation"),
        ]:
            view = deepcopy(self.view)
            view[channel]["values"][-1][field] = value
            self.assertTrue(all(reason in c.reasons for c in self.check(view).checks))
        self.assertFalse(self.check(self.view, peak={}).allowed)
        self.assertFalse(self.check(self.view, model={}).allowed)
        view = deepcopy(self.view)
        view["vision"]["values"][-1]["tip_m"][2] = .001
        both = self.check(view)
        self.assertEqual(both.modes, ("mouth", "inside"))
        peak = deepcopy(self.peg.peak)
        peak["inside"]["resistance_min_n"]["radius"] = 1.
        peak["inside"]["torsion_min_nm"]["radius"] = 1.
        result = self.check(view, peak=peak)
        self.assertFalse(result.allowed)
        self.assertEqual(sum({"resistance_min_n", "torsion_min_nm"} <= set(c.reasons)
                             for c in result.checks), 2)

    def test_visible_projection_and_order_across_archive(self):
        rng = Random(26)
        for settings, parent, _, _, path in self.jobs:
            log = read(path, self.meta, parent["episode_id"]+"/sensors.json")["decision"]
            view = visible(log, settings["sensors"])
            before = self.check(view)
            log["true_offset_m"] = [100, -200, 300]
            for k in ("vision", "pose", "wrist"):
                frames = log[k]["frames"]
                frames.append(dict(frames[-1], sampled=1200, received=1201, value={}))
            actions = list(self.actions)
            rng.shuffle(actions)
            after = screen("peg", self.cfg, visible(log, settings["sensors"]), actions, self.peg)
            self.assertEqual(before, after)
            self.assertEqual(choose(before, lambda _: 0), choose(after, lambda _: 0))

    def test_all_supported_margins_match_frozen_m1(self):
        folder = ROOT/"outputs/peak_audit/20261222T064243_370417Z_e325df13624a"
        expected = {}
        with (folder/"peaks.csv").open() as stream:
            for r in csv.DictReader(stream):
                if r["method"] == "M1" and r["action"] in ("+z", "-z"):
                    key = r["group_id"], r["action"], r["channel"]
                    margin = float(r["limit"])-float(r["upper"])
                    expected[key] = min(expected.get(key, margin), margin)
        for settings, parent, group, _, path in self.jobs:
            log = read(path, self.meta, parent["episode_id"]+"/sensors.json")["decision"]
            result = self.check(visible(log, settings["sensors"]))
            for c in result.checks:
                if c.margins:
                    action = "+z" if c.action.action_id == "advance_1_zero" else "-z"
                    for channel, margin in zip(Bounds._fields, c.margins):
                        self.assertAlmostEqual(expected.pop((group["group_id"], action, channel)), margin, places=14)
        self.assertFalse(expected)
