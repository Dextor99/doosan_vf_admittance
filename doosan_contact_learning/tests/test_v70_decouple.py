import unittest
import numpy as np
from experiments.v70_decouple import make, mass, sides, polygon, evaluate, choices, limit, GROUPS
from assembly_lab.physics import Simulation


class GeometryTests(unittest.TestCase):
    def test_mass_and_outline(self):
        for kind in GROUPS:
            sim = Simulation(make(48,kind),3)
            self.assertEqual(sim.model.nv,6)
            self.assertAlmostEqual(sim.model.body_mass[sim.ids[3]],mass())
            self.assertEqual(sim.norm,0)
            if kind!="post":
                n,b = sides(kind)
                np.testing.assert_allclose(b-(n@polygon(kind).T).max(1),GROUPS[kind])
                self.assertNotIn("cylinder",[p.shape for p in sim.design.parts])

    def test_separation(self):
        data = np.zeros((601,15))
        data[:,3:5] = [20,1]
        data[:,-1] = 1.
        for k in GROUPS:
            self.assertEqual(evaluate(data,300,k)["result"],"ok")
        data[:,1] = 1.5
        self.assertEqual(evaluate(data,300,"post")["result"],"ok")
        self.assertEqual(evaluate(data,300,"D1")["result"],"gap")
        self.assertEqual(evaluate(data,300,"clip")["result"],"gap")

    def test_direction_and_limits(self):
        w = np.array([0,0,1,0,-.02,0.])
        inner = choices(np.zeros(3),w,"post")
        outer = choices(np.ones(3),w,"D1")
        np.testing.assert_array_equal(outer["force"],-inner["force"])
        np.testing.assert_array_equal(limit([9,0,-12]),[8,0,-8])
