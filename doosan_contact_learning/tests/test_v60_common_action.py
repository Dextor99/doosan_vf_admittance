import math
import unittest
from experiments.v60_common_action import run, solve, angle_grid_bounds


class CommonAction(unittest.TestCase):
    @classmethod
    def setUpClass(cls): cls.data=run()

    def test_old_geometry(self):
        d=self.data
        self.assertAlmostEqual(d['old_pair_interval']['margin_mm'],.8571191866,places=8)
        self.assertAlmostEqual(d['old_pair_interval']['translation_mm'][0],-1.051750494,places=8)
        self.assertAlmostEqual(d['old_pair_endpoints']['margin_mm'],.8590266263,places=8)
        self.assertAlmostEqual(d['old_three']['margin_mm'],-.15,places=8)
        self.assertTrue(all(v['margin_mm']>0 for v in d['old_two_each']))

    def test_rectangle(self):
        d=self.data['rectangle']
        exact=.2+20*math.sin(math.radians(3))-10*(1-math.cos(math.radians(3)))
        self.assertAlmostEqual(d['c_vf'],exact,places=9)
        self.assertAlmostEqual(d['c_vfm'],.2,places=9)
        self.assertEqual([v['angle_deg'] for v in d['vfm']],[3,-3])
        self.assertEqual(d['vf']['angle_deg'],0)
        self.assertAlmostEqual(d['c_vf']-d['c_vfm']-2*d['delta'],.8330144724,places=8)

    def test_invariance_and_empty(self):
        p=[(-20,-10),(20,-10),(20,10),(-20,10)]
        x=solve(p,0,[(0,0,3)],[0])['margin_mm']
        self.assertAlmostEqual(solve(p,3,[(0,0,3)],[0])['margin_mm'],x+3)
        with self.assertRaises(ValueError): solve(p,0,[],[0])

    def test_continuous_bounds(self):
        p=[(-20,-10),(20,-10),(20,10),(-20,10)]
        bound=angle_grid_bounds(p,0,[(0,0,-3),(0,0,3)],[-3,0,3],radius=.2)
        dense=solve(p,0,[(0,0,-3),(0,0,3)],[x/10 for x in range(-30,31)],radius=.2)
        self.assertLessEqual(bound['lower_mm'],dense['margin_mm']+1e-9)
        self.assertGreaterEqual(bound['upper_mm'],dense['margin_mm']-1e-9)
        with self.assertRaises(ValueError): angle_grid_bounds(p,0,[(0,0,0)],[0])
