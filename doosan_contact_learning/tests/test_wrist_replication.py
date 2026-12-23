import json
import unittest
import mujoco as mj
import numpy as np
from experiments.wrist_review import CFG, FORK, visible, select, design, yr
from experiments.wrist_replication import config, plant, step


class WristTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CFG.read_bytes())
        self.trace = np.zeros((FORK+10,38))

    def test_grouping(self):
        cases = list(design(self.cfg))
        self.assertEqual(len(cases),48)
        for a,b in zip(cases[::2],cases[1::2]):
            self.assertEqual(a['offset'],-b['offset'])
            for k in ('x','y','mu','tool_yaw','shear'):
                self.assertEqual(a[k],b[k])

    def test_visibility(self):
        def obs():
            return visible(self.trace,self.cfg["profiles"]["reference"],64,1,2)
        before = obs()
        self.trace[:,0:20] = 3
        self.trace[573:,32:] = 4
        self.trace[577:] = 5
        for x,y in zip(before,obs()):
            np.testing.assert_array_equal(x,y)

    def test_quantization(self):
        self.trace[:,35] = 49e-6
        w,_,_ = visible(self.trace,[2,0,0,0,0,100],2,1,2)
        self.assertFalse(w.any())

    def test_timing(self):
        with self.assertRaises(ValueError):
            visible(self.trace,[0]*6,1,1,2)

    def test_fallback(self):
        w = np.zeros((5,8,6))
        w[:,:,3] = np.array([0,20,-20,20,-20])[:,None]*1e-6
        w[3:,:,1] = np.array([-.004,.004])[:,None]
        decisions = select(w,np.zeros(5),np.zeros((5,8,4)))
        np.testing.assert_array_equal(decisions["moment"],[0,1,2,2,1])
        np.testing.assert_array_equal(decisions["shifted"],[0,1,2,0,0])

    def test_replay(self):
        case = next(c for c in design(self.cfg) if c["family"]=="skew")
        m,_ = plant(config("placement"),case)
        d = mj.MjData(m)
        target = np.array([0.,0.,.0003,.002])
        d.qpos[:] = np.r_[target,target]
        target[1] = 10e-6
        snap = yr.snapshot(m,d)
        def replay():
            state = yr.restore(m,snap)
            return np.array([step(m,state,target,np.zeros(4),i>=30) for i in range(35)])
        t = replay()
        np.testing.assert_array_equal(t,replay())
        self.assertTrue(0<t[5,21]<target[1])
        self.assertFalse(t[30:,8:12].any())
        np.testing.assert_allclose(t[:30,32:35],-(t[:30,8:11]-[0,0,.1962])*[1,-1,-1],atol=1e-8)
