from copy import deepcopy
from dataclasses import replace
import json
import unittest

import numpy as np

from experiments import translation_v53 as b


class TranslationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.case = next(b.episode.cases(json.loads(b.episode.CONFIG.read_bytes())))
        cls.gains = json.loads((b.ROOT/"configs/closed_loop.json").read_bytes())["controller"]
        cls.gains["max_speed_m_s"] = [.001,.001]

    def setUp(self):
        self.view = deepcopy(self.case.initial[1])
        self.vision = self.view["vision"]["values"][-1]
        self.vision["tip_m"] = [.0006,0.,.0003]
        self.pose = self.view["pose"]["values"][-1]
        self.depth(.0003)
        self.force(0.,0.)

    def force(self,x,z):
        for v in self.view["wrist"]["values"]:
            v["wrench"] = [x,0.,z,0.,0.,0.]

    def depth(self,z):
        last = [.0006,0.,z-b.PEG_HALF_LENGTH_M]
        self.pose.update(previous_cmd_m=last,center_m=last[:])

    def policy(self,m):
        return b.Controller(m,.0005,self.case.context,self.gains)

    def test_signed_axes_and_settle(self):
        for sign in (-1,1):
            for i in (0,1):
                ctl = self.policy("vision")
                xy = [0.,0.]
                xy[i] = sign*.0006
                self.vision["tip_m"] = [*xy,.0003]
                cmd,_ = ctl.decide(self.view)
                self.assertAlmostEqual(cmd.delta[i],-sign*b.STEP)
                self.assertEqual(cmd.delta[2],0.)
                self.vision["tip_m"] = [0.,0.,.0003]
                self.assertEqual(ctl.decide(self.view)[0].action_id,"insert")

    def test_admittance_vs_axial(self):
        self.force(-.03,-.02)
        cmd,_ = self.policy("admittance").decide(self.view)
        self.assertLess(cmd.delta[0],0.)
        self.assertLessEqual(abs(cmd.delta[0]),b.STEP)
        self.assertEqual(self.policy("axial").decide(self.view)[0].delta[:2],(0.,0.))

    def test_reenter_once(self):
        ctl = self.policy("recover")
        self.force(0.,-.02)
        self.assertLess(ctl.decide(self.view)[0].delta[2],0)
        self.depth(-.00015)
        self.force(0.,0.)
        self.assertEqual(ctl.decide(self.view)[0].action_id,"center")
        self.vision["tip_m"][0] = 0.
        self.assertEqual(ctl.decide(self.view)[0].action_id,"insert")
        self.force(0.,-.02)
        self.assertEqual(ctl.decide(self.view),(None,"blocked_again"))
        self.assertEqual(ctl.recoveries,1)

    def test_unload_limit(self):
        ctl = self.policy("recover")
        self.force(0.,-.02)
        self.depth(-.00015)
        for _ in range(2):
            self.assertEqual(ctl.decide(self.view)[0].delta[2],0.)
        self.assertEqual(ctl.decide(self.view),(None,"unload_failed"))

    def test_observation_and_box(self):
        ctl = self.policy("vision")
        self.assertEqual(ctl.decide(None),(None,"invalid_observation"))
        self.pose["previous_cmd_m"][0] = .03
        self.assertEqual(ctl.decide(self.view),(None,"command_range"))
        self.view["vision"]["age_s"] = .1
        self.assertEqual(ctl.decide(self.view),(None,"invalid_observation"))

    def test_hold(self):
        self.depth(.0051)
        self.assertEqual(self.policy("axial").decide(self.view)[0].delta,(0.,)*6)

    def test_long_clock_verifies_time_and_step(self):
        snap = self.case.initial[0]
        info = json.loads(snap.metadata)
        info["step"] = 22400
        t = 0.
        for _ in range(22000):
            t += b.branch.DT
        state = np.frombuffer(snap.integration).copy()
        state[0] = t
        for _ in range(400):
            state[0] += b.branch.DT
        self.assertGreater(abs(state[0]-22400*b.branch.DT),1e-12)
        late = replace(snap,metadata=json.dumps(info),integration=state.tobytes())
        fixed = b.boundary_clock(late,22400,t)
        self.assertEqual(fixed.integration[8:],late.integration[8:])
        self.assertEqual(fixed.restore().data.time,22400*b.branch.DT)
        with self.assertRaises(ValueError):
            b.boundary_clock(late,22401,t)
        with self.assertRaises(ValueError):
            b.boundary_clock(late,22400,t+b.branch.DT)

    def test_plan(self):
        self.assertEqual([r["stratum"] for r in b.fixtures(False)],["axis","+X","-X","+Y","-Y"])
        self.assertEqual(len(b.fixtures(True)),20)
