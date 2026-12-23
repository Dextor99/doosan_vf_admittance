import json
import unittest
import numpy as np
from experiments.peg_factorial import CFG,design,settings,World
from experiments.cross_v54 import cameras,visual_action
from experiments.cross_surface import surface,choose
from experiments.factorial_review import check


class FactorialTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CFG.read_bytes())

    def test_crossed_grid(self):
        first = [c for c in design(self.cfg,"main") if c["variant"]=="first"]
        self.assertEqual(len(first),100)
        for mm in (0,1,3,5):
            for b in range(8 if mm else 1):
                cells = {(c["chamfer_mm"],c["mu"]) for c in first if c["camera_mm"]==mm and c["block"]==b}
                self.assertEqual(cells,{(1,.18),(1,.30),(2,.18),(2,.30)})

    def test_stress_one_factor(self):
        d = {c["variant"]:c for c in design(self.cfg,"stress") if c["geometry"]=="3_0_0_0"}
        self.assertEqual(len(d),9)
        for name,radius in (("parallel",4),("opposite",2),("normal",10**.5)):
            self.assertAlmostEqual(np.hypot(d[name]["error_x"],d[name]["error_y"]),radius)
        self.assertEqual(settings(self.cfg,d["control"])["control_lag_ms"],40)
        self.assertEqual(settings(self.cfg,d["lag"])["control_lag_ms"],0)

    def test_equal_information_and_step(self):
        case = next(c for c in design(self.cfg,"main") if c["camera_mm"]==5)
        w = World(settings(self.cfg,case),case)
        a,r = w.run("moment")
        b,s = w.run("moment4")
        np.testing.assert_array_equal(a[:w.k],b[:w.k])
        self.assertAlmostEqual(s["move_x"],2*r["move_x"])
        self.assertAlmostEqual(s["move_y"],2*r["move_y"])
        self.assertAlmostEqual(np.hypot(s["move_x"],s["move_y"]),4)

    def test_occlusion_and_latency(self):
        f = cameras(1,0,30)
        self.assertEqual(visual_action(f,1179),0)
        self.assertEqual(visual_action(f,1180),-6)
        self.assertEqual(visual_action(cameras(1,3,30),1200),0)

    def test_surface_information(self):
        self.assertEqual(choose("revisit",np.ones(4),None),0)
        self.assertEqual(choose("vision",np.ones(4),10),0)
        c = dict(camera_mm=5,block=0,profile="base",lateral_mm=5)
        a,_,x = surface(self.cfg,c,"uniform","filtered")
        b,_,y = surface(self.cfg,dict(c,lateral_mm=-5),"uniform","filtered")
        np.testing.assert_array_equal(a[:,2:],b[:,2:])
        self.assertEqual(x["dy_mm"],y["dy_mm"])
        _,_,z = surface(self.cfg,c,"guide","filtered")
        self.assertEqual(z["dy_mm"],-4)

    def test_portable_accounting(self):
        check()
