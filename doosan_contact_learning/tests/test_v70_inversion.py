import unittest
import numpy as np
from policy.v70_wrench_bound import invert,post_bound
from experiments.v70_inversion import angle


class BoundTests(unittest.TestCase):
    def test_exact_wrench(self):
        r = np.array([15.,20.,-20.])
        f = [1.,-2.,5.]
        w = np.r_[f,np.cross(r*.001,f)]
        b = invert(w,-20,0,22,28,0,0)
        np.testing.assert_allclose(b["center"],r[:2])
        self.assertEqual(b["alpha"],0.)
        self.assertTrue(b["compatible"])

    def test_adversarial_noise(self):
        rng = np.random.default_rng(416)
        for _ in range(200):
            phi = rng.uniform(-np.pi,np.pi)
            point = np.r_[rng.uniform(22,28)*np.array([np.cos(phi),np.sin(phi)]),rng.uniform(-21,-19)]
            force = rng.uniform([-1,-1,.5],[1,1,9])
            noise = rng.normal(size=(2,3))
            noise /= np.linalg.norm(noise,axis=1)[:,None]
            w = np.r_[force+noise[0]*.18,np.cross(point*.001,force)+noise[1]*.006]
            result = invert(w,-20,1,22,28)
            self.assertTrue(result["compatible"])
            self.assertLessEqual(np.linalg.norm(result["center"]-point[:2]),result["rho"])
            if result["alpha"] is not None:
                self.assertLessEqual(angle(point[:2],result["center"]),result["alpha"])

    def test_limits(self):
        self.assertIsNone(invert(np.zeros(6),-20,1,22,28))
        self.assertIsNone(invert([0,0,.4,0,0,0],-20,1,22,28)["alpha"])
        with self.assertRaises(ValueError):
            post_bound(np.ones(6),np.zeros(5))
