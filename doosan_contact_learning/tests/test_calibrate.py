import json
import unittest
from unittest.mock import patch

import numpy as np

from experiments import calibrate as c
from experiments.calibration_data import CONFIG, SCOPE, independent, inputs


class CalibrationTests(unittest.TestCase):
    def test_quantile(self):
        q = c.quantile(range(21,0,-1),.9)
        self.assertEqual(q,dict(n=21,rank=20,radius=20.,maximum=21.))
        for scores in ([],[1]*8,[-1]*21,[np.nan]*21):
            with self.assertRaises(ValueError):
                c.quantile(scores,.9)
        lo,hi = c.wilson(28,35)
        self.assertAlmostEqual(lo,.641,places=3)
        self.assertAlmostEqual(hi,.900,places=3)

    def test_disjoint(self):
        old = dict.fromkeys((*SCOPE,"seed"),1)
        new = dict.fromkeys(old,2)
        independent([new],[old])
        for key in old:
            with self.assertRaises(ValueError):
                independent([{**new,key:1}],[old])
        with self.assertRaisesRegex(ValueError,"digest mismatch"):
            inputs(dict(json.loads(CONFIG.read_bytes()),scope_sha256="0"*64))

    def test_role_and_fit_exclusion(self):
        with self.assertRaises(ValueError):
            next(c.samples([],None,"validation","base_250",{}))
        with self.assertRaises(ValueError):
            c.calibrate({},[dict(role="diagnostic")],.9)
        with self.assertRaises(ValueError):
            next(c.audit({},"",dict(role="residual_cal"),{},[]))
        with self.assertRaises(ValueError):
            c.predictions(dict(source=dict(variant="v"),fit_groups=["g"]),
                          dict(variant="v",group_id="g"),"mouth")

    @patch.object(c,"predictions")
    def test_family_max(self,forecast):
        def mock_prediction(model,s,mode):
            err = np.zeros((5,6))
            err[2,:2] = [3,4]
            err[4,5] = -s["value"]
            return None,err,None
        forecast.side_effect = mock_prediction
        rows = [dict(group_id=i,role="residual_cal",value=i,modes=c.STAGES) for i in range(9)]
        params,scores = c.calibrate({},[dict(rows[0],value=10),*rows],.9)
        for mode in c.STAGES:
            self.assertEqual(scores[mode][0]["segments"],2)
            self.assertEqual(params[mode]["force"]["radius"],5)
            self.assertEqual(params[mode]["moment"]["n"],9)
            self.assertEqual(params[mode]["moment"]["radius"],10)

    @patch.object(c,"predictions")
    def test_hidden_peak(self,forecast):
        self.assertEqual(c.box_radius([[1,-2,0],[0,0,0],[0,0,0]],[1,2,0]),5)
        forecast.return_value = (np.zeros((5,6)),)*3
        s = dict(role="diagnostic",episode_id="e",group_id="g",action="zero",
                 view={"vision":{"values":[dict(half_width_m=[1,0,0])]}},
                 stride=2,w=np.zeros((11,6)),modes=["inside"])
        s["w"][3,5] = 1.5
        curves = {str(t):dict(C=np.eye(3)) for t in c.TIMES}
        m = dict(modes={"inside":{b:dict(horizons=curves) for b in c.BLOCKS}})
        params = {"inside":{b:dict(radius=1.) for b in c.BLOCKS}}
        rows = list(c.audit(m,"test",s,params,["residual","combined"]))
        result = c.aggregate(rows[::2])
        self.assertEqual(result["covered_but_missed"],1)
        self.assertEqual(result["peak_force_hits"],1)
        self.assertIsNone(result["moment_width_ratio"])
        self.assertEqual([r["peak_ms"] for r in rows if r["missed"]],[30])
        self.assertEqual(c.aggregate(rows[1::2])["peak_joint_hits"],1)
        with self.assertRaises(ValueError):
            c.aggregate(rows[2::2])
