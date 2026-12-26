import unittest
import numpy as np
from policy.v70_ablation import select, ACTIONS
from experiments.v70_ablation import OUT
from experiments.v70_ablation_audit import replay
from assembly_lab.v7_joint import disturbance


class MaskTests(unittest.TestCase):
    def setUp(self):
        self.old = np.array([3.,2.,-5.])
        self.frame = np.array([-1.,1.,5.])
        self.w = np.tile([0.,0.,1.,0.,-.022,0.],(6,1))
        self.p = np.tile([50.,1.,0.,0.,0.],(6,1))

    def test_no_vision(self):
        a,s,_ = select("no_vision",None,None,self.w,self.p,30,None,None)
        b,_,_ = select("no_vision",self.old,self.frame,self.w,self.p,30,0,1)
        self.assertEqual(a,b)
        self.assertEqual(s["source"],"none")
        np.testing.assert_array_equal(ACTIONS[a["A"]],[4,0,0])
        self.assertIsNone(a["C"])

    def test_late_frame(self):
        a,s,_ = select("full",self.old,self.frame,self.w,self.p,30,11,10)
        b,_,_ = select("no_frame",self.old,None,self.w,self.p,30,None,None)
        c,_,_ = select("full",None,self.frame,self.w,self.p,30,10,10)
        self.assertEqual(a,b)
        self.assertNotEqual(a,c)
        self.assertEqual(s["source"],"old")

    def test_contact_masks(self):
        a,_,_ = select("no_contact",None,self.frame,None,None,None,1,1)
        b,_,_ = select("no_moment",None,self.frame,self.w[:,:3],self.p,30,1,1)
        self.assertEqual(a,b)
        self.assertEqual(a["A"],a["C"])
        self.assertFalse(ACTIONS.flags.writeable)

    def test_release_replay(self):
        with np.load(OUT/"p35_h20.npz") as f:
            raw = np.vstack((f["prefix"],f["a268"]))
            fork = len(f["prefix"])-1
        noise = disturbance(71)
        release = len(raw)-301
        self.assertEqual(replay(raw,release,fork,noise,20),"ok")
        with self.assertRaises(ValueError):
            replay(raw,release-20,fork,noise,20)
        raw[20,8] = 13
        with self.assertRaises(ValueError):
            replay(raw,release,fork,noise,20)
