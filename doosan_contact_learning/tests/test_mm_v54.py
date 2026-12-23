import json
import unittest
import numpy as np
from experiments.mm_paired import CFG,design,World
from experiments.mm_surface import follow,design as surfaces
from contact_sim.paired_v54 import direction


class MillimetreTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = json.loads(CFG.read_bytes())
        cls.cases = [c for c in design(cls.cfg) if c["profile"]=="base" and
                     c["task"]=="P" and c["camera_mm"]==3 and c["block"]==0]

    def test_design(self):
        cfg = self.cfg
        self.assertEqual(len(list(design(cfg))),192)
        self.assertEqual(cfg["camera_mm"],[0,1,3,5])
        self.assertEqual(cfg["controller"]["actions_mm"],[1,2,4])
        for c in design(cfg):
            self.assertAlmostEqual(np.hypot(c["camera_x"],c["camera_y"]),c["camera_mm"])

    def test_mirrored_inputs(self):
        a,b = [World(self.cfg,c) for c in self.cases]
        np.testing.assert_array_equal(a.tr[:360,:21],b.tr[:360,:21])
        np.testing.assert_array_equal(a.tr[:a.k,3:6],b.tr[:b.k,3:6])
        self.assertAlmostEqual(a.center[0],-b.center[0])

    def test_opposite_actions(self):
        for c in self.cases:
            w = World(self.cfg,c)
            l,left = w.run("left")
            r,right = w.run("right")
            np.testing.assert_array_equal(l[:w.k],r[:w.k])
            self.assertEqual(left["completed"],c["error_x"]>0)
            self.assertEqual(right["completed"],c["error_x"]<0)
            self.assertEqual(left["move_x"],-2)

    def test_measurement_arrival(self):
        w = World(self.cfg,self.cases[0])
        tr,r = w.run("active")
        self.assertLessEqual(r["probe_mm"],2+1e-10)
        self.assertLess(r["last_sample_ms"],r["arrival_ms"])
        self.assertLess(r["arrival_ms"],r["decision_ms"])
        self.assertFalse(tr[:w.delay,12:18].any())

    def test_force_unknown(self):
        a = np.zeros((4,6))
        a[:,2] = 4
        for m in ("current","filtered","moment","history"):
            np.testing.assert_array_equal(direction(a,m),[0,0])
        a[:,4] = -.02
        np.testing.assert_array_equal(direction(a,"current"),[0,0])
        np.testing.assert_array_equal(direction(a,"history"),[-1,0])

    def test_surface_no_lateral_oracle(self):
        c = next(c for c in surfaces(self.cfg) if c["axis"]=="lateral" and c["camera_mm"]==5)
        a,r = follow(self.cfg,c,"recover")
        b,s = follow(self.cfg,dict(c,lateral_mm=0),"recover")
        np.testing.assert_array_equal(a[:,:10],b[:,:10])
        self.assertEqual(r["coverage"],0)
        self.assertTrue(s["coverage"]>0)
        self.assertTrue(r["backtrack"])

    def test_replay(self):
        w = World(self.cfg,self.cases[0])
        a,_ = w.run("vision")
        w.run("left")
        w.continuations.clear()
        b,_ = w.run("vision")
        np.testing.assert_array_equal(a,b)

    def test_lateral_probe_limits(self):
        c = next(c for c in design(self.cfg) if c["task"]=="I" and c["camera_mm"]==3)
        w = World(self.cfg,c)
        for method,sign in (("probe_left",-1),("probe_right",1)):
            t,r = w.run(method)
            self.assertLessEqual(r["probe_mm"],2+1e-10)
            self.assertTrue(np.all(sign*t[t[:,18]==2,3]>=0))

    def test_unavailable_before_force(self):
        w = World(self.cfg,self.cases[0])
        t,r = w.run("vision")
        np.testing.assert_array_equal(t[:w.delay,12:18],0)
        self.assertFalse(r["probe"])
        self.assertEqual(r["decision_ms"],620)
