import json
import unittest

import numpy as np

from experiments import peak_audit as audit
from experiments import peak_calibrate as cal
from experiments import peak_data as data
from experiments import peak_diagnostic as diagnostic


class PeakTests(unittest.TestCase):
    def test_signed_channels_and_shared_endpoints(self):
        w = np.zeros((401, 6))
        w[80] = [3, 4, -2, .003, -.004, .006]
        w[0, 2] = 7
        w[-1, 5] = -.007
        peak, time = cal.peaks(w)
        np.testing.assert_allclose(peak[0], [7, 2, 5, 0, .006, .005])
        np.testing.assert_allclose(peak[1], [0, 2, 5, 0, .006, .005])
        self.assertEqual(time[0, 0], 0)
        np.testing.assert_array_equal(time[:2, 5], [20, 20])
        self.assertEqual((peak[-1, 3], time[-1, 3]), (.007, 100))
        with self.assertRaises(ValueError):
            cal.peaks(w[:-1])
        w[100, 0] = np.nan
        with self.assertRaises(ValueError):
            cal.peaks(w)

    def test_family_max_and_paired_error(self):
        rows = {i: dict(peak=np.zeros((5, 6)), upper=np.ones((5, 6)),
                        residual=np.zeros((5, 6)), conditional=np.zeros((5, 6)),
                        bending_error=i-3) for i in range(16)}
        rows[15]["peak"][2, 4] = 1.5
        rows[3]["conditional"][1, :2] = [3, 4]
        scores = cal.scores(rows, range(11))
        self.assertEqual(scores["torsion_max_nm"], .5)
        self.assertEqual(scores["resistance_max_n"], 0)
        self.assertEqual(scores["conditional_force"], 5)
        self.assertEqual(scores["absolute_nm"], 7)
        self.assertEqual(scores["paired_nm"], 10)

    def test_mode_quantiles_and_duplicate_family(self):
        records = [dict(group_id=i, mode="mouth" if i < 21 else "inside", force=i)
                   for i in range(42)]
        params = cal.freeze(records, .9)
        self.assertEqual(params["mouth"]["force"]["radius"], 19)
        self.assertEqual(params["inside"]["force"]["radius"], 40)
        records[0]["group_id"] = 41
        with self.assertRaises(ValueError):
            cal.freeze(records, .9)

    def test_split_guards(self):
        cfg = json.loads(data.CONFIG.read_bytes())
        plan, split, settings, *_ = data.inputs(cfg)
        def select(role):
            return data.jobs(plan, split, settings, None, role)
        for role in ("model_fit", "validation"):
            with self.assertRaises(ValueError):
                select(role)
        ids = [j[2]["group_id"] for j in select("residual_cal")]
        frozen = dict(config=cfg, action_release=False, ids=ids)
        diagnostic.verify(frozen, select("diagnostic"), cfg)
        with self.assertRaises(ValueError):
            diagnostic.verify(frozen, select("residual_cal"), cfg)
        with self.assertRaises(ValueError):
            diagnostic.verify(dict(frozen, action_release=True), select("diagnostic"), cfg)
        split["assignments"][0]["split_role"] = "other"
        with self.assertRaises(ValueError):
            select("diagnostic")

    def test_joint_and_distinct_failure_denominators(self):
        x = np.zeros((3, 6))
        x[0, 1] = .01
        x[1, 4] = .0001
        result = list(audit.coverage_table({("inside","M0","all16","full"): x}))
        self.assertEqual([r["hits"] for r in result], [3, 2, 3, 3, 2, 3, 1])
        self.assertIsNone(result[-1]["worst"])
        rows = [dict(passed=p, actual_ok=a, depth_delta_m=d)
                for p, a, d in [(True, False, 3), (True, True, 1), (False, True, 2)]]
        self.assertEqual(audit.screen(rows), dict(actions=3, passed=2, actual_ok=2, false_pass=1,
                         false_reject=1, depth_loss_m=1, lost_all=0))
        self.assertIsNone(audit.screen(rows[2:])["depth_loss_m"])
        self.assertEqual(audit.screen(rows[2:])["lost_all"], 1)

    def test_sets_and_strata(self):
        split = data.inputs(json.loads(data.CONFIG.read_bytes()))[1]
        self.assertEqual([len(s) for s in audit.subsets(split).values()], [16, 7, 11, 2])
        flags = np.array([True, False, False, False, True])
        self.assertEqual(audit.segment_mask("early", "+x", flags).sum(), 2)
        self.assertFalse(audit.segment_mask("axial", "zero", flags).any())
        self.assertTrue(audit.segment_mask("axial", "advance_2_zero", flags).all())
        np.testing.assert_array_equal(audit.segment_mask("no_switch", "+x", flags), ~flags)
