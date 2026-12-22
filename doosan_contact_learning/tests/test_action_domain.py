import json
import unittest
from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from experiments import action_domain as domain
from policy.action_domain import basic, menu, support


class DomainTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = json.loads(domain.CONFIG.read_bytes())
        cls.scope, cls.model, cls.source, cls.plan, cls.groups = domain.inputs(cls.cfg)

    def test_whole_actions(self):
        proposed = menu(self.cfg)
        self.assertEqual(len(proposed), 11)
        for mode in ("inside", "mouth"):
            matches = {name: support(self.scope, [mode], d) for name, d in proposed.items()}
            self.assertEqual({k: v.source_action for k, v in matches.items() if v.in_domain},
                             {"advance_1_zero": "+z", "retreat": "-z"})
            self.assertEqual(Counter(m.reason for m in matches.values()),
                             dict(basic_action=2, combination=8, unsupported_step=1))
        actions, mapping = domain.actions(self.cfg, self.scope)
        self.assertEqual((len(actions), len(mapping)), (16, 11))
        self.assertEqual(len(set(actions.values())), 16)

    def test_domain_intersection_and_unsupported_inputs(self):
        for name, d in basic(.0001).items():
            self.assertEqual(support(self.scope, ["inside", "mouth"], d).source_action, name)
            for modes in (["approach"], ["mouth", "unknown"], [], iter(())):
                self.assertFalse(support(self.scope, modes, d).in_domain)
        for d in ((.0001, 0, .0001), (0, 0, -.0002), (0, .00005, 0)):
            self.assertFalse(support(self.scope, ["mouth"], d).in_domain)
        for d in ((0, 0, np.nan), (0,)*6):
            with self.assertRaises(ValueError):
                support(self.scope, ["mouth"], d)
        with self.assertRaises(ValueError):
            menu(dict(self.cfg, advance_ratios=[.2, .2]))

    def test_split_and_preflight_guards(self):
        self.assertEqual(len({g["group_id"] for g in self.groups}), 154)
        self.assertEqual(Counter(g["split_role"] for g in self.groups),
                         dict(model_fit=42, residual_cal=42, diagnostic=42, validation=28))
        with self.assertRaisesRegex(ValueError, "part_id"):
            domain.inputs(dict(self.cfg, seed=52061))
        for change in (dict(action_release=True), dict(clearance_m=.0006), dict(diagnostic_per_mode=0)):
            with self.assertRaises(ValueError):
                domain.register(dict(self.cfg, **change), self.source, [])
        for g in self.groups:
            if g["split_role"] != "validation":
                with self.assertRaisesRegex(ValueError, "validation only"):
                    domain.collect(({}, {}, g, {}, None))

    def test_snapshot_repeat_and_action_order(self):
        r = next(r for r in self.plan["episodes"] if r["locked_role"] == "validation")
        g = next(g for g in self.groups if g["episode_id"] == r["episode_id"])
        cfg = dict(self.source.cfg, physics_dt_s=.00025)
        actions = {"zero": (0, 0, 0), "combo": menu(self.cfg)["advance_2_-x"]}
        with TemporaryDirectory(dir=domain.ROOT) as a, TemporaryDirectory(dir=domain.ROOT) as b:
            first = domain.collect((cfg, r, g, actions, Path(a)))
            second = domain.collect((cfg, r, g, dict(reversed(actions.items())), Path(b)))
            self.assertEqual(first, second[::-1])
            self.assertEqual(first[0]["displacement_m"], 0)
            self.assertGreater(first[1]["displacement_m"], 0)
            for name in actions:
                file = Path(r["episode_id"])/(name+".npy")
                np.testing.assert_array_equal(np.load(Path(a)/file), np.load(Path(b)/file))
