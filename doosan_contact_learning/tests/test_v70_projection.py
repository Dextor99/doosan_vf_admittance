import unittest
import numpy as np
from policy.v70_projection import diagnose, project, walls, bounds, profile
from experiments.v70_certificate import upper


class ProjectionTests(unittest.TestCase):
    def test_feasible_witness(self):
        for x,kind in (([0.,0.,0.],"xy"),([1.,0.,2.],"yaw")):
            cam = np.array(x)
            actual,action = diagnose(cam,np.zeros(3))
            self.assertEqual(actual,kind)
            self.assertLessEqual(np.linalg.norm(action[:2]),4+1e-9)
            self.assertLessEqual(abs(action[2]),6)
            self.assertGreaterEqual(bounds(cam,action[None],1.25,1.25)[0][0],.1-1e-9)

    def test_two_exclusions(self):
        for x,kind in (([6.,0.,0.],"bore_limit"),([1.,1.,8.],"joint_limit")):
            self.assertEqual(diagnose(np.array(x),np.zeros(3)),(kind,None))

    def test_intersections(self):
        n,_ = profile()
        b = np.full(len(n),10.)
        p = np.array([1.,5.])
        result = project(p,n,b,(np.zeros(2),np.array([2.,0.])),(1.,1.))
        np.testing.assert_allclose(result,[1.,0.])
        self.assertIsNone(project(p,n,b,(np.zeros(2),np.array([2.1,0.])),(1.,1.)))

    def test_relaxation_dominates_samples(self):
        cam = np.array([1.,1.,8.])
        grid,values = upper(cam)
        self.assertLess(max(values),.1)
        rng = np.random.default_rng(951)
        t = rng.uniform(-2,2,(len(grid),2))
        actions = np.c_[t,grid+rng.uniform(-.025,.025,len(t))]
        actual = bounds(cam,actions,1.25,1.25)[0]
        self.assertTrue((actual<=np.array(values)+1e-8).all())
        self.assertEqual(walls(cam,grid).shape,(241,6))
