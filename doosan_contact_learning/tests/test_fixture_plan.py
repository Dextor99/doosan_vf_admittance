import csv
import unittest

from docs.fixture_plan import PLAN, check


class FixturePlanTests(unittest.TestCase):
    def setUp(self):
        with PLAN.open(encoding="utf-8", newline="") as stream:
            self.rows = list(csv.DictReader(stream))

    def test_complete_design_only(self):
        check(self.rows)
        self.assertEqual(len(self.rows), 15)
        self.assertEqual({r["verified_resolution"] for r in self.rows}, {""})

    def test_rejects_incomplete_or_mixed_evidence(self):
        for changed in (dict(verified_resolution="0"), dict(reference=""),
                        dict(unit="N"), dict(independent_check=""), dict(missing_if=""),
                        dict(target_resolution=".011"), dict(design_interval="NaN")):
            with self.subTest(changed=changed), self.assertRaises(ValueError):
                check([dict(self.rows[0], **changed)] + self.rows[1:])
        for invalid in (self.rows[:-1], self.rows + self.rows[:1]):
            with self.assertRaises(ValueError):
                check(invalid)
