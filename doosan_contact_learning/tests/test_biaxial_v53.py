import json
import unittest
import mujoco as mj
import numpy as np
from contact_sim.biaxial import model_for
from tasks.biaxial_geometry import H,direction,face_excess,least_shift,normals
from tasks.pitch_geometry import excess
from experiments.biaxial_plan import CONFIG,design,predict
from experiments.biaxial_v53 import commands


class Biaxial(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model,cls.f,_ = model_for(json.loads(CONFIG.read_bytes()))

    def test_frame(self):
        data = mj.MjData(self.model)
        for angles in ((0,0),(.5,0),(0,-.3),(.4,-.5),(-.8,.1)):
            data.qpos[3:] = angles
            mj.mj_forward(self.model,data)
            np.testing.assert_allclose(data.geom("peg").xmat.reshape(3,3)[:,2],direction(angles),atol=1e-14)

    def test_projection(self):
        A = np.vstack((np.eye(2),-np.eye(2)))
        for b,u in (([-1,-2,3,4],[-1,-2]),([1,2,-.5,3],[.5,0]),([1]*4,[0,0])):
            np.testing.assert_allclose(least_shift(A,np.array(b)),u)
        self.assertIsNone(least_shift(A,np.array([-1]*4)))

    def test_plane_and_translation(self):
        q = np.array([[.0002,-.0003,H+z,0,b] for b in (-.035,0,.035) for z in (.003,0,-.001)])
        g = face_excess(q,self.f)
        np.testing.assert_allclose(g.max(axis=1),excess(q[:,[0,1,2,4]],self.f),atol=1e-15)
        q[:,3] = .025
        g = face_excess(q,self.f)
        q[:,:2] += [.0002,-.0001]
        np.testing.assert_allclose(face_excess(q,self.f),g+normals(self.f)@[.0002,-.0001],atol=1e-15)

    def test_pairs(self):
        cases = design()
        self.assertEqual(len(cases),46)
        for i in range(0,24,2):
            p,t = [predict(c,self.f,False,5.) for c in cases[i:i+2]]
            self.assertAlmostEqual(p["minimum_mm"],t["minimum_mm"])
            if i<6:
                self.assertEqual(p["feasible"],i==4)
            if 6<=i<18:
                self.assertEqual(p["minimum_mm"],0.)

    def test_tip_budget(self):
        a = np.array([.03,.04])
        ref = np.r_[.0006,0.,.00545,a]
        remaining = .00004
        for i in range(6):
            ctrl,ref,_,phase,remaining = commands(ref,ref[:3],a,True,remaining,i,False)
            tip = ctrl[:,:3]-H*direction(ctrl[:,3:])
            np.testing.assert_allclose(tip[-1],ref[:3],atol=1e-16)
            if i<4:
                np.testing.assert_allclose(tip[:,0],.0006)
        self.assertEqual(phase,"insert")
        self.assertAlmostEqual(ref[0],.00056)
        self.assertEqual(remaining,0.)
