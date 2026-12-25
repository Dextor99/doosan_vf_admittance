import math
import unittest
from experiments.v60_bore_action import solve_angle, solve_grid, run
from experiments.v60_common_action import solve


class BoreAction(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report = run()
        cls.big = [(-50,-50),(50,-50),(50,50),(-50,50)]

    def test_bore_opposite_displacements(self):
        common=solve_angle(self.big,10,[(-4,0,0),(4,0,0)],0,3,limit=10)
        self.assertLessEqual(common['lower_mm'],-1+1e-7)
        self.assertGreaterEqual(common['upper_mm'],-1-1e-7)
        self.assertLess(common['upper_mm']-common['lower_mm'],.01)
        for x in [-4,4]:
            single=solve_angle(self.big,10,[(x,0,0)],0,3,limit=10)
            self.assertAlmostEqual(single['lower_mm'],3,places=6)
            self.assertAlmostEqual(single['upper_mm'],3,places=6)

    def test_matches_outer_analytic(self):
        p=[(-31,-43),(14,-43),(31,-26),(31,26),(14,43),(-31,43)]
        for angle,expected in [(5,.1110912344),(5.4,-.1091577122)]:
            states=[(0,0,-angle),(0,0,angle)]
            outer=solve(p,3,states,[0],limit=2)
            result=solve_angle(p,3,states,0,3,limit=2)
            self.assertAlmostEqual(outer['margin_mm'],expected,places=8)
            self.assertLessEqual(result['lower_mm'],expected+1e-7)
            self.assertGreaterEqual(result['upper_mm'],expected-1e-7)
            self.assertLess(result['upper_mm']-result['lower_mm'],1e-7)

    def test_continuous_bounds_and_individual_witness(self):
        c=self.report['cases']
        self.assertEqual(c['shared_yaw_5']['status'],'positive')
        self.assertEqual(c['shared_yaw_5p4']['status'],'negative')
        for k in ['single_yaw_plus_5p4','single_yaw_minus_5p4']:
            self.assertGreater(c[k]['lower_mm'],1)
            self.assertGreaterEqual(c[k]['upper_mm'],c[k]['lower_mm'])
        self.assertEqual(c['shared_opposite_shift_4']['status'],'negative')
        self.assertEqual(c['separated_shift_4']['status'],'positive')
        self.assertGreater(c['shared_yaw_5p4']['upper_mm']+.1,0)

    def test_circle_angular_refinement(self):
        coarse=solve_angle(self.big,10,[(3,4,0)],0,3,limit=1,sides=8)
        fine=solve_angle(self.big,10,[(3,4,0)],0,3,limit=1,sides=64)
        exact=3-math.sqrt(13)
        self.assertLessEqual(coarse['lower_mm'],exact+1e-7)
        self.assertGreaterEqual(coarse['upper_mm'],exact-1e-7)
        self.assertLessEqual(fine['upper_mm']-fine['lower_mm'],coarse['upper_mm']-coarse['lower_mm']+1e-8)
        with self.assertRaises(ValueError):solve_grid(self.big,3,[(0,0,0)],[0],3)

    def test_fixed_post_creates_gap_plateau(self):
        for row,expected in zip(self.report['fixed_post_gap_sweep'],[0,1,2,3,3,3]):
            self.assertAlmostEqual(row['lower_mm'],expected,places=6)
            self.assertAlmostEqual(row['upper_mm'],expected,places=6)
