from copy import deepcopy
import json
import unittest
from unittest.mock import patch

from experiments import candidates
from experiments.lookahead import CONFIG, inputs
from policy.lookahead import conventional, mechanism, projected


class LookaheadTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = json.loads(CONFIG.read_bytes())
        cls.analytic, cls.menu, cls.controller = inputs(cls.cfg)
        cls.cases = list(candidates.cases(cls.menu))
        _, _, _, cls.view, cls.peg = cls.cases[0]

    def decide(self, view, clock=lambda: 0):
        return mechanism("peg", view, self.peg, self.menu, self.analytic, self.cfg, clock)

    def test_timeout_at_boundary_and_after_one_path(self):
        for times, status in [([0, 50, 50, 50, 50, 50], "timeout_exit"),
                              ([0, 4, 4, 5, 5, 6, 6, 6, 51], "timeout_B2"),
                              ([0, 4, 4, 5, 5, 6, 6, 6, 7, 52], "timeout_B2")]:
            ticks = iter(times)
            _, (_, b2, look) = self.decide(self.view, lambda: next(ticks)*1_000_000)
            self.assertEqual(look.status, status)
            self.assertEqual(look.choice, b2.choice)
            self.assertEqual(look.paths, ())
            self.assertEqual(look.choice is None, status == "timeout_exit")

    def test_projection_does_not_mutate_observation(self):
        original = deepcopy(self.view)
        out = projected(self.view, self.peg.model, "mouth", (0., 0., .0001))
        for channel, field in [("vision", "tip_m"), ("pose", "reference_m")]:
            self.assertAlmostEqual(out[channel]["values"][-1][field][2] -
                                   self.view[channel]["values"][-1][field][2], .0001)
        self.assertNotEqual(out["wrist"]["values"], self.view["wrist"]["values"])
        self.assertEqual(self.view, original)

    def test_future_set_can_change_decision(self):
        def no_next_after_advance(view, model, mode, delta):
            return None if delta[2] > 0 else view
        with patch("policy.lookahead.projected", side_effect=no_next_after_advance):
            _, (_, b2, look) = self.decide(self.view)
        self.assertEqual(b2.choice, "advance_1_zero")
        self.assertEqual(look.choice, "retreat")
        self.assertEqual(look.paths[0]["next_status"], "empty")

    def test_order_and_unobserved_data(self):
        view = dict(self.view, future_load=123, true_offset_m=[7, 8, 9])
        expected = self.decide(self.view)
        with patch("policy.lookahead.propose", return_value=tuple(reversed(candidates.propose("peg", self.menu)))):
            self.assertEqual(expected, self.decide(view))

    def test_empty_and_single_skip_projection(self):
        with patch("policy.lookahead.projected", side_effect=AssertionError):
            _, ds = self.decide(None)
            self.assertTrue(all(d.status == "empty" for d in ds))
            view = deepcopy(self.view)
            view["pose"]["values"][-1]["reference_m"][2] = .02
            _, ds = self.decide(view)
            self.assertTrue(all(d.status == "single" and d.choice == "retreat" for d in ds))

    def test_protocol(self):
        for change in (dict(action_release=True), dict(segments=3), dict(budget_ms=0),
                       dict(segment_ms=20), dict(discount=1.5), dict(timeout="continue")):
            with self.assertRaises(ValueError):
                mechanism("peg", self.view, self.peg, self.menu, self.analytic, dict(self.cfg, **change))

    def test_b0_feedback_and_finite_search(self):
        cfg = self.cfg["b0"]
        delta, state = conventional("peg", self.view, cfg, self.controller)
        self.assertEqual(delta[2], .00002)
        self.assertNotEqual(conventional("peg", self.view, cfg, self.controller, state)[0], delta)
        self.assertIsNone(conventional("peg", None, cfg, self.controller)[0])
        for task, _, _, view, peg in self.cases:
            if peg:
                continue
            delta, _ = conventional(task, view, cfg, self.controller)
            if task == "surface":
                self.assertGreater(delta[2], 0)
            else:
                self.assertGreater(delta[2], 0)
                loaded = deepcopy(view)
                loaded["wrist"]["values"][-1]["wrench"][2] = -1.
                self.assertEqual(conventional(task, loaded, cfg, self.controller)[0], (.00004, 0., 0.))
                self.assertIsNone(conventional(task, loaded, cfg, self.controller, attempt=4)[0])
