import json
from math import radians, sin, cos, pi
import unittest

import mujoco as mj
import numpy as np

from contact_sim.pitch import model_for, inertia, PitchCheckpoint, segment
from contact_sim.fixture import ChamferBore
from experiments.pitch_v53 import CONFIG,ROOT,commands,design
from tasks.pitch_geometry import axis, pivot, required_gap, excess, measure, score, H,R


CFG = json.loads(CONFIG.read_bytes())
EP = json.loads((ROOT/"configs/endpoints.json").read_bytes())["peg"]
FIX = ChamferBore(bore_radius_m=.00545)


class PitchGeometry(unittest.TestCase):
    def test_pivot_and_inverse(self):
        for sign in (-1,1):
            a = sign*radians(2)
            for arm in (-H,0,H):
                center = pivot(np.zeros(3),0.,a,arm)
                self.assertAlmostEqual((center-H*axis(a))[0],-(arm+H)*sin(a))
                np.testing.assert_allclose(pivot(center,a,0.,arm),0,atol=1e-16)

    def test_ideal_and_translation(self):
        a = radians(2)
        self.assertAlmostEqual(required_gap(.00036,a,.004,0)*1000,.503,places=3)
        self.assertAlmostEqual(required_gap(.00036,-a,.004,0)*1000,.363,places=3)
        self.assertLess(required_gap(.00036,a,.004,.0001),.00045)
        self.assertAlmostEqual(required_gap(.00036,a,.004,.001)*1000,.073,places=3)
        with self.assertRaises(ValueError):
            required_gap(0,pi/2,0,0)

    def test_finite_slab_and_vertical_chamfer(self):
        points = [[.001,0,.018,0],[.001,0,-.018,0],[.001,0,.0167,0],[.001,0,.012,0]]
        d = excess(points,FIX)
        self.assertTrue(np.isneginf(d[:2]).all())
        np.testing.assert_allclose(d[2:],[-.00015,.00055],atol=1e-13)

    def test_shaft_conflict_and_mirror(self):
        a = radians(2)
        points = [[sign*(.0004+H*sin(a)),0,H*cos(a),sign*a] for sign in (-1,1)]
        depth,valid,delta = measure(points,[0,0],FIX,EP)
        self.assertFalse(valid.any())
        np.testing.assert_allclose(depth,.005,atol=1e-15)
        np.testing.assert_allclose(delta,required_gap(.0004,a,.004,0)-.00045,atol=1e-12)

    def test_rim_does_not_complete(self):
        a = radians(2)
        q = [[H*sin(a),0.,H*cos(a)+.0001,a]]
        depth,valid,_ = measure(q,[0],FIX,EP)
        self.assertGreater(depth[0]+R*sin(a),.005)
        self.assertLess(depth[0],.005)
        self.assertTrue(valid[0])

    def test_cap_clipped_at_entry(self):
        a = radians(2)
        # A tilted rim intersects the plate while its face center is still above it.
        q = [[H*sin(a)+.0017,0,.0051+H*cos(a),a]]
        depth,valid,_ = measure(q,[0],FIX,EP)
        self.assertLess(depth[0],0.)
        self.assertFalse(valid[0])

    def test_hold_withdraw_and_penetration(self):
        z = np.full(101,.005)
        valid = np.ones(101,bool)
        self.assertEqual(score(z,valid,.001,EP)["terminal"],"completed")
        self.assertFalse(score(z[:-1],valid[:-1],.001,EP)["terminal"])
        z[15] = .0049
        self.assertEqual(score(z,valid,.001,EP)["terminal"],"withdrawn")
        valid[0] = False
        self.assertEqual(score(z,valid,.001,EP)["terminal"],"outside_or_penetration")
        self.assertFalse(measure([[0,0,H,0]],[.000056],FIX,EP)[1][0])

    def test_vertical_polygon_seam(self):
        f = ChamferBore(rotation_rad=pi/32)
        self.assertAlmostEqual(excess([[.0005,0,H,0]],f)[0],.0005*cos(pi/32)-.0005)

    def test_empty_or_inverted_invalid(self):
        with self.assertRaises(ValueError):
            excess([[0,0,H,pi]],FIX)
        with self.assertRaises(ValueError):
            measure([[0,0,H,0]],[-1],FIX,EP)


class PitchPlant(unittest.TestCase):
    def setUp(self):
        self.m,_,_ = model_for(CFG)
        self.d = mj.MjData(self.m)
        self.d.qpos[2] = .03
        self.d.ctrl[:] = self.d.qpos
        mj.mj_forward(self.m,self.d)

    def test_mass_and_inertia(self):
        self.assertEqual(self.m.nv,4)
        self.assertAlmostEqual(self.m.body("peg").inertia[1],inertia(.1))

    def test_pure_offset_and_couple(self):
        for x,y in ((.02,0.),(.02,-.02),(-.02,.02)):
            self.d.qfrc_applied[:]=0
            for force,arm in ((x,H),(y,-H)):
                mj.mj_applyFT(self.m,self.d,np.array([force,0.,0.]),np.zeros(3),
                              np.array([0.,0.,.03+arm]),self.m.body("peg").id,self.d.qfrc_applied)
            mj.mj_forward(self.m,self.d)
            np.testing.assert_allclose(self.d.qacc,[(x+y)/.1,0.,0.,(x-y)*H/inertia(.1)],atol=1e-10)
        self.d.qfrc_applied[:] = [.02,0,0,0]
        mj.mj_forward(self.m,self.d)
        np.testing.assert_allclose(self.d.qacc,[.2,0.,0.,0.],atol=1e-12)

    def test_zero_pitch_matches_three_slide(self):
        model,_,_ = model_for(CFG,hinge=False)
        old = mj.MjData(model)
        old.qpos[:] = self.d.qpos[:3]
        old.ctrl[:] = self.d.ctrl[:3]
        old.ctrl[2] -= .0002
        self.d.ctrl[2] -= .0002
        for _ in range(400):
            mj.mj_step(model,old)
            mj.mj_step(self.m,self.d)
        np.testing.assert_allclose(self.d.qpos[:3],old.qpos,atol=1e-14,rtol=0)
        self.assertEqual(self.d.qpos[3],0.)

    def test_command_convention(self):
        ref = np.array([.0006,0.,.00545,.03])
        t,end,_,_ = commands(ref,ref[:3],.03,True,"vision",0,False)
        for r in t:
            np.testing.assert_allclose(r[:3]-H*axis(r[3]),ref[:3],atol=1e-15)
        self.assertLess(end[-1],ref[-1])
        with self.assertRaises(ValueError):
            commands(ref,ref[:3],0.,False,"vision",0,False)
        with self.assertRaises(ValueError):
            commands(ref,[0.,np.nan,0.],.03,True,"vision",0,False)
        self.assertEqual(len(set(design())),29)

    def test_checkpoint_isolated(self):
        targets = np.tile(self.d.qpos,(5,1))
        targets[:,3] = .01
        rows = segment(self.m,self.d,targets)
        snap = PitchCheckpoint.capture(self.m,self.d,rows[-161:,:4],targets[0],False,1)
        a,q,_,_,_ = snap.restore(self.m)
        b,r,_,_,_ = snap.restore(self.m)
        q[0] = 123
        self.assertNotEqual(q[0,0],r[0,0])
        np.testing.assert_array_equal(segment(self.m,a,targets),segment(self.m,b,targets))
        with self.assertRaises(ValueError):
            snap.restore(model_for(CFG,"fine")[0])

    def test_pivot_virtual_work(self):
        from contact_sim.wrench import Wrench
        a = radians(-2)
        wrist = H*axis(a)
        tip = -wrist
        wrench = Wrench([.04,.002,.01],[.001,-.003,.002])
        moved = wrench.shift(wrist,tip)
        omega = np.array([0.,.1,0.])
        v = np.array([.001,0.,-.001])
        vt = v+np.cross(omega,tip-wrist)
        self.assertAlmostEqual(wrench.force@v+wrench.moment@omega,
                               moved.force@vt+moved.moment@omega)

    def test_independent_rim_and_wall_sampling(self):
        # Dense rim planes plus exact ring intersections with slab boundaries.
        # This reference does not use the clipped support maximizer.
        t = np.arange(4096)*(2*pi/4096)
        u,v = R*np.cos(t),R*np.sin(t)
        phi = np.arange(32)*2*pi/32
        for x,z,a in ((.001,.01708,.03),(-.0004,.012,-.035),(.0008,.016,.04),
                      (.0006,-.0168,.035),(.0003,-.012,-.05)):
            low = np.maximum(-H,(-.005-z+sin(a)*u)/cos(a))
            high = np.minimum(H,(.005-z+sin(a)*u)/cos(a))
            neck = (.004-z+sin(a)*u)/cos(a)
            best = -np.inf
            for along in (low,high,np.clip(neck,low,high)):
                px = x+cos(a)*u+sin(a)*along
                pz = z-sin(a)*u+cos(a)*along
                radial = (px[:,None]*np.cos(phi)+v[:,None]*np.sin(phi)).max(axis=1)
                best = max(best,np.max((radial-FIX.bore_radius_m-np.maximum(pz-.004,0))[low<=high]))
            exact = excess([[x,0.,z,a]],FIX)[0]
            self.assertGreaterEqual(exact+1e-14,best)
            self.assertLess(exact-best,2e-8)
