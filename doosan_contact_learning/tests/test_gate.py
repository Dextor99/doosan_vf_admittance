import json
import unittest

from experiments.gate import CONFIG, select, validate
from experiments.gate_review import compare, confusion, interval, paired


class GateTest(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CONFIG.read_bytes())
        self.state = dict(episode_id="A", allowed="b|a", block="1",
                          G="b", B2="b", lookahead="b", selected="a")
        self.rows = [dict(phase="selection", episode_id="A", first=a, trial=t, Y=t)
                     for a in "ab" for t in range(4)]

    def test_protocol(self):
        validate(self.cfg)
        for override in (dict(check_trials=[0]), dict(reserved_trials=[4]), dict(training=True),
                         dict(action_release=True)):
            with self.assertRaises(ValueError):
                validate(dict(self.cfg, **override))

    def test_selection(self):
        states = [dict(self.state, allowed=a) for a in ("", "b|a")]
        select(states, self.rows[::-1], range(4))
        self.assertEqual([s["selected"] for s in states], ["", "a"])
        for bad in (self.rows[:-1], self.rows*2, self.rows+[dict(self.rows[0], first="c")],
                    [dict(self.rows[0], phase="check")]+self.rows[1:]):
            with self.assertRaises(ValueError):
                select([self.state], bad, range(4))

    def test_recheck_keeps_negative_and_missing(self):
        states = {"A": self.state, "B": dict(self.state, allowed="", selected="")}
        means = {("A", "a"): 1., ("A", "b"): 0.}
        checks = {("A", "a"): -1., ("A", "b"): 0.}
        with self.assertRaises(ValueError):
            compare(states, means, {}, self.cfg)
        rows = compare(states, means, checks, self.cfg)
        self.assertFalse(rows[0]["eligible"])
        self.assertIsNone(rows[1]["check_G"])
        self.assertEqual(interval(rows, "check_G", self.cfg),
                         dict(n=1, mean=-1., low=-1., high=-1.))
        self.state["G"] = ""
        rows = compare(states, means, checks, self.cfg)
        self.assertIsNone(rows[0]["gain"])
        self.assertEqual(interval(rows, "check_G", self.cfg)["n"], 0)

    def test_pair(self):
        p = dict(block="1", kind="history", episode_a="A", episode_b="B", reason="")
        states = {"A": self.state, "B": dict(allowed="a|b")}
        means = {("A", "a"): 1., ("A", "b"): 0., ("B", "a"): 0., ("B", "b"): 1.}
        rows = paired(states, [p, dict(p, reason="distance")], means, dict.fromkeys(means, 0))
        self.assertEqual([r["selection"] for r in rows], ["reversed", "unmatched"])
        self.assertEqual(rows[0]["check"], "tie")
        states["B"]["allowed"] = "b"
        self.assertEqual(paired(states, [p], {}, {})[0]["check"], "insufficient")

    def test_denominators(self):
        rows = [dict(allowed=a, actual_ok=b, grid_ok=True)
                for a, b in [(True, False), (False, True), (False, False), (False, False)]]
        r = confusion(rows)
        self.assertEqual((r["false_pass_rate"], r["false_reject_rate"], r["good_in_rejected"],
                          r["between_samples"], r["between_passed"]), (1, 1, 1/3, 3, 1))
        self.assertIsNone(confusion([])["false_pass_rate"])
