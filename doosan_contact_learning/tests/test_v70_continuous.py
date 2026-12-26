import unittest
import numpy as np
from experiments.v70_continuous import menu
from assembly_lab.v7_height import inputs
from policy.v70_continuous import bounds, choose, BORE
from policy.v70_joint import margins


class ContinuousTests(unittest.TestCase):
    def test_attainment_and_interior(self):
        rng = np.random.default_rng(119)
        for span in (0,1.5,60,180):
            camera = np.array([1.,-1.,179.])
            actions = rng.uniform([-4,-4,-360],[4,4,360],(32,3))
            worst,_,errors = bounds(camera,actions,1.,span)
            actual = margins(camera+errors,actions).diagonal()
            np.testing.assert_allclose(actual,worst,atol=1e-8)
            trial = rng.uniform(-1,1,(200,3))
            trial[:,:2] /= np.maximum(1,np.linalg.norm(trial[:,:2],axis=1,keepdims=True))
            trial[:,2] *= span
            self.assertTrue(np.all(margins(camera+trial,actions)>=worst-1e-8))

    def test_impossibility_and_keep(self):
        camera = np.zeros(3)
        actions,cost = menu(camera)
        selected,d = choose(camera,actions,1*cost,3.,0.)
        self.assertIsNone(selected["C"])
        self.assertAlmostEqual(max(d["robust"]),BORE-3)
        selected,_ = choose(camera,actions,cost,.5,.5)
        self.assertEqual(selected["C"],selected["A"])

    def test_case_25(self):
        _,camera,_,_ = inputs(25)
        actions,cost = menu(camera)
        selected,d = choose(camera,actions,cost,5.,3.)
        self.assertIsNone(selected["C"])
        self.assertLess(d["robust"][331],-1.74)

    def test_invalid(self):
        for span in (-1,181,np.nan):
            with self.assertRaises(ValueError):
                bounds(np.zeros(3),np.zeros((1,3)),1.,span)
