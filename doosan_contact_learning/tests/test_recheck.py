import unittest

from experiments.recheck_review import ADVANCE, aggregate, r2_table


class RecheckTest(unittest.TestCase):
    def setUp(self):
        self.states = {"a": dict(group_id="g", block="b", allowed=ADVANCE+"|retreat"),
                       "b": dict(group_id="h", block="c", allowed="")}
        self.rows = [dict(group_id="g", episode_id="a", first=k, trial=t, Y=y, phase="reserved",
                          exit=stop, first_ok="True")
                     for t in range(5, 9)
                     for k, y, stop in [(ADVANCE, -1, "empty"), ("retreat", 1, "horizon")]]

    def test_negative_and_empty(self):
        means, details = aggregate(self.states, self.rows[::-1], range(5, 9))
        self.assertEqual(means, {("a", ADVANCE):-1., ("a", "retreat"):1.})
        self.assertEqual(len(details), 4)
        self.assertTrue(all(r["gap"] == -2 and r["both_ok"] and r["exits_differ"] for r in details))

    def test_reject_leakage(self):
        for change in (dict(group_id="h"), dict(trial=4), dict(phase="selection"),
                       dict(first="rejected"), dict(Y=float("nan")), dict(episode_id="b")):
            with self.assertRaises(ValueError):
                aggregate(self.states, [dict(self.rows[0], **change)]+self.rows[1:], range(5, 9))

    def test_incomplete_or_duplicate(self):
        for data in (self.rows[1:], self.rows*2):
            with self.assertRaises(ValueError):
                aggregate(self.states, data, range(5, 9))

    def test_reversal_not_error(self):
        data = [dict(mode="inside", supported="True", prior="undecided",
                     reversal="True", wrong="False", tie="False")]
        table = r2_table(data)
        for r in table:
            self.assertEqual(r["wrong"], 0)
            self.assertEqual(r["reversal"], int(r["mode"] == "inside" and
                                               r["subset"] in ("supported", "all", "undecided")))
