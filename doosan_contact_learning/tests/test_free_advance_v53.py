from copy import deepcopy
import json
import unittest
import numpy as np

from experiments import free_advance_v53 as a1
from experiments import episode


class FreeAdvanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.case = next(episode.cases(json.loads(episode.CONFIG.read_bytes())))

    def setUp(self):
        self.view = deepcopy(self.case.initial[1])
        self.v = self.view["vision"]["values"][-1]
        self.v.update(tip_m=[0.,0.,.0005],axis=[0.,0.,1.])
        self.p = self.view["pose"]["values"][-1]
        self.p.update(center_m=[0.,0.,-.0115],previous_cmd_m=[0.,0.,-.0115])
        for v in self.view["wrist"]["values"]:
            v["wrench"] = [0.,0.,-.003,0.,0.,0.]

    def choose(self):
        return a1.free_choice(self.view,self.case.context)

    def test_old_empty_new_free(self):
        self.assertFalse(episode.screen("peg","B2",self.view,self.case.context,0).commands)
        cmd,reason = self.choose()
        self.assertEqual((cmd.action_id,cmd.delta[2],reason),("free_z",.0001,""))

    def test_hold_at_cumulative_target(self):
        self.p["center_m"][2] = self.p["previous_cmd_m"][2] = .0051-a1.PEG_HALF_LENGTH_M
        cmd,_ = self.choose()
        self.assertEqual((cmd.action_id,cmd.delta),("hold",(0.,)*6))
        self.p["previous_cmd_m"][2] += .00002
        self.assertEqual(self.choose(),(None,"command_range"))

    def test_stop_on_uncertain_tracking_or_clearance(self):
        self.p["center_m"][2] -= .00011
        self.assertEqual(self.choose(),(None,"tracking"))
        self.p["center_m"] = self.p["previous_cmd_m"][:]
        self.v["tip_m"][0] = .0004
        self.assertEqual(self.choose(),(None,"uncertain_clearance"))

    def test_no_contact_fallback(self):
        for v in self.view["wrist"]["values"]:
            v["wrench"][2] = -.012
        self.assertEqual(self.choose(),(None,"contact_or_load"))

    def test_invalid(self):
        self.assertEqual(a1.free_choice(None,self.case.context),(None,"invalid_observation"))
        self.v["half_width_m"][1] = np.nan
        self.assertEqual(self.choose(),(None,"invalid_observation"))
        self.v["half_width_m"][1] = .0001
        self.view["vision"]["age_s"] = .081
        self.assertEqual(self.choose(),(None,"invalid_observation"))

    def test_signed_load(self):
        w = np.array([[3.,4.,-2.,0.,1.,.1],[0.,1.,1.,0.,0.,-.3]])
        np.testing.assert_allclose(a1.loads(w),[-1,2,5,-.3,.1,1])
