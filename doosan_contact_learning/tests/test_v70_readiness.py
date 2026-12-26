import unittest
from experiments.v70_readiness import check_lineage, validate, SLOTS, lines, LINEAGE


class ManifestTests(unittest.TestCase):
    def setUp(self):
        self.rows = lines(SLOTS)

    def test_subset(self):
        summary = validate(self.rows)
        self.assertEqual(summary["parents"],192)
        self.assertEqual(summary["assigned"],0)
        self.rows[48]["parent_id"] = self.rows[0]["parent_id"]
        with self.assertRaises(ValueError):
            validate(self.rows)

    def test_method(self):
        self.rows[1]["method"] = self.rows[0]["method"]
        with self.assertRaises(ValueError):
            validate(self.rows)

    def test_reuse(self):
        for r in self.rows:
            r["physical_input_id"] = "same"
        with self.assertRaises(ValueError):
            validate(self.rows)

    def test_provenance(self):
        data = [dict(parent_id=k,physical_input_id=k,partition=k,
                     **{f:k for f in LINEAGE}) for k in ("dev","holdout","calibration")]
        plan = [dict(stage=r["partition"],**r) for r in data[:2]]
        check_lineage(plan,data)
        with self.assertRaises(ValueError):
            check_lineage(plan,data[:2])
        for name in LINEAGE:
            with self.assertRaises(ValueError):
                check_lineage(plan,[*data[:2],dict(data[2],**{name:"holdout"})])
