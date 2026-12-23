import json
import unittest
import numpy as np
from contact_sim.fixture import ChamferBore
from experiments.path_v53 import CFG,design,initial,first_depth
from experiments.path_calibration import field_check
from policy.path_v53 import choose,excess,path_bounds,recover
from tasks.biaxial_geometry import normals


class PathTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CFG.read_bytes())
        self.f = ChamferBore(bore_radius_m=.00545)
        self.xy = np.array([.000288,-.000216])
        self.a = np.radians([1.2,1.6])

    def test_monotonic_at_seam_and_empty(self):
        for a in (self.a,-self.a,np.zeros(2)):
            g = np.array([excess(self.xy,a,d,self.f) for d in np.linspace(-.00045,.0052,101)])
            self.assertTrue((g[:-1]<=g[1:]+1e-14).all())
        d = first_depth(self.xy,self.a,self.f,.0052)
        self.assertLess(abs(max(excess(self.xy,self.a,d,self.f))),1e-9)
        self.assertIsNone(first_depth(self.xy,-self.a,self.f,.0052))

    def test_robust_containment(self):
        rng = np.random.default_rng(53)
        for f in (self.f,ChamferBore(rotation_rad=.09)):
            b = path_bounds(self.xy,self.a,f,self.cfg,True)
            for _ in range(100):
                v = rng.normal(size=2)
                v /= np.linalg.norm(v)
                a = self.a+np.radians(.12)*v
                e = self.xy+.00003*np.roll(v,1)
                g = excess(e,a,rng.uniform(-.00045,.0052),f)
                self.assertTrue((g<=-b).all())

    def test_selection(self):
        for u,frac in ((40e-6,.5),(80e-6,0)):
            p,_ = choose(self.xy,self.a,u,self.f,self.cfg,"select")
            self.assertEqual(p["frac"],frac)
            self.assertLessEqual(np.hypot(p["ux"],p["uy"]),u+1e-15)
        p,_ = choose(self.xy*2,self.a,0,self.f,self.cfg,"select")
        self.assertFalse(p["clear"])
        self.assertGreater(p["force"],0)
        p,_ = choose(self.xy,self.a,0,self.f,dict(self.cfg,wrist_m=0),"always")
        self.assertIsNone(p)

    def test_phase_gate(self):
        args = self.xy,self.a,.004,self.f
        self.assertIsNone(recover(*args,np.zeros(3),np.ones(3)))
        self.assertEqual(recover(*args,np.array([.005,0,0]))[0],"correct")
        self.assertEqual(recover(*args,np.array([.005,0,0]),np.ones(3))[0],"unload")

    def test_design_isolation(self):
        self.assertEqual(sum(len(j[-1]) for j in design()),228)
        c = next(design())[2]
        x,a,obs,seen = initial(c,"remount")
        np.testing.assert_array_equal(x,obs)
        self.assertAlmostEqual(a[1]-seen[1],np.radians(.1))

    def test_timing_and_resolution(self):
        item = dict(block="a",sample=0,arrival=1,adoption=2,decision=3,effect=4,
                    arm=.012,position_error=0,angle_error_rad=np.radians(.1),execution_error=0)
        good,bad = field_check([item,dict(item,arrival=3)])
        self.assertTrue(good["causal"] and good["resolve_80"])
        self.assertFalse(good["resolve_40"] or bad["causal"])

    def test_field_independence_and_missing(self):
        from experiments.path_field import analyze,HEADER
        row = dict.fromkeys(HEADER,"0")
        row.update(phase="fit",missing="",stop="",sample_id="1")
        twin = dict(row,phase="check",sample_id="2")
        with self.assertRaises(ValueError):
            analyze([row,twin])
        out = analyze([row,dict(twin,date="1"),dict(twin,date="1",sample_id="3",missing="lost")])
        self.assertEqual(out[1]["host_internal_m"],0)
        self.assertNotIn("force_n",out[2])

    def test_clock_alignment(self):
        from experiments.path_v53 import pose
        _,_,c,_ = next(design())
        xy,a,obs,seen = initial(c,"remount")
        true = pose(np.r_[xy,.00545,a])
        base = pose(np.r_[obs,.00545,seen])
        after = pose(np.r_[obs,.00545,0.,0.])
        command = true+(after-base)
        np.testing.assert_allclose(command[3:],a-seen,atol=1e-14)
