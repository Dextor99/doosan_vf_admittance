from copy import deepcopy
import json
import unittest
from unittest.mock import patch

import numpy as np

from experiments import identify_dual as d


class DualIdentificationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = json.loads(d.CONFIG.read_bytes())
        cls.source = d.Archive(cls.cfg)
        cls.train = list(cls.source.samples("stiff_250","model_fit"))
        cls.model,cls.ranks = d.fit([dict(s,targets=s["mean"]) for s in cls.train],
                                   dict(cls.cfg,label="mean",variant="stiff_250"))
        cls.model["fit_groups"] = [s["group_id"] for s in cls.train]
        cls.case = next(s for s in cls.source.samples("stiff_250","validation")
                        if s["modes"]==["inside"] and s["action"]!="zero")

    def test_archive_role_guard_before_payload(self):
        with patch.object(self.source,"read",side_effect=AssertionError("payload opened")):
            with self.assertRaisesRegex(ValueError,"reserved"):
                list(self.source.samples("stiff_250","residual_cal"))
        self.assertNotIn("error",self.case)
        self.assertNotIn(self.case["group_id"],self.model["fit_groups"])
        with self.assertRaisesRegex(ValueError,"invalid fit"):
            d.fit(self.train+[self.case],self.cfg)

    def test_full_rank_and_declared_zero_control(self):
        for r in self.ranks:
            if r["mode"]=="approach":
                self.assertEqual(r["kind"],"unidentified_zero_control")
                self.assertEqual(r["effective_rank"],12)
            else:
                self.assertEqual(r["effective_rank"],13)
                self.assertEqual(r["kind"],"ridge")
        self.assertEqual(len(set(self.model["fit_groups"])),84)

    def test_nonzero_rank_deficiency_fails_closed(self):
        rows = [dict(s,targets=s["mean"].copy()) for s in self.train]
        rows[0]["targets"][0,0] = .01
        with self.assertRaisesRegex(ValueError,"insufficient rank"):
            d.fit(rows,self.model["source"])

    def test_no_label_or_group_mixing(self):
        s = self.case
        for label,other in (("point",s),("mean",dict(s,group_id="wrong"))):
            with self.assertRaisesRegex(ValueError,"mismatch"):
                list(d.score(self.model,s,label,other))
        with self.assertRaises(ValueError):
            list(d.score(dict(self.model,fit_groups=[s["group_id"]]),s,"mean",s))

    def test_matched_effect_and_peak(self):
        s = self.case
        rows = list(d.score(self.model,s,"mean",s))
        self.assertEqual(len(rows),10)
        self.assertTrue(all(r["grid_gap"]==0 for r in rows))
        np.testing.assert_allclose(rows[0]["effect"],
            np.linalg.norm((s["mean"]-s["zero_mean"])[0,:3]))
        for row in d.audit_families(rows):
            self.assertGreaterEqual(row["physical_peak"]+1e-12,row["sampled_peak"])
        with self.assertRaises(ValueError):
            d.audit_families(rows[:-1])

    def test_prediction_ignores_outcomes_and_responds_to_observation(self):
        s = deepcopy(self.case)
        def predict():
            return d.predict(self.model,"inside",100,s["view"],s["delta"])
        before = predict()
        s["mean"] *= 2
        s["view"].update(true_error=[1,2,3],future_load=100)
        np.testing.assert_array_equal(before,predict())
        s["view"]["wrist"]["values"][-1]["wrench"][0] += .1
        self.assertFalse(np.array_equal(before,predict()))

    def test_sign_and_zero_controls(self):
        self.assertIsNone(d.sign_agreement(0,1,1e-12))
        self.assertEqual(d.sign_agreement(-1,-.1,1e-12),1)
        self.assertEqual(d.sign_agreement(-1,0,1e-12),0)
        s = dict(self.case,action="zero",delta=[0]*3,mean=self.case["zero_mean"])
        stats = d.aggregate(list(d.score(self.model,s,"mean",s)))
        self.assertEqual(stats["active"],0)
        self.assertEqual(stats["direction_tests"],0)
        self.assertIsNone(stats["effect"])

    def test_group_weighting(self):
        row = next(d.score(self.model,self.case,"mean",self.case))
        a,b = dict(row,err=3.),dict(row,group_id="b",err=4.)
        self.assertAlmostEqual(d.aggregate([a,a,b])["err"],np.sqrt(12.5))
