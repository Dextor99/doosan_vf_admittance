import unittest

import numpy as np

from contact_sim.v70_fixture import build, P, N, W, POST, BN, BB, rot
from experiments.v70_active import Plant, features, SCALE
from experiments.v70_pairs import score, branch
from experiments.v70_verify import accepted
from policy.v70_menu import GRID, margin, rank


class P0Tests(unittest.TestCase):
    def test_two_polygon_pairs(self):
        poses = np.random.default_rng(27).uniform([-5,-5,-.2],[5,5,.2],(50,3))
        direct = [min((W-(P@rot(a).T+[x,y])@N.T).min(),
                      (BB-(POST-[x,y])@rot(a)@BN.T).min()) for x,y,a in poses]
        np.testing.assert_allclose(margin(poses),direct,atol=1e-10)

    def test_release_gates(self):
        raw = np.zeros((300,15))
        raw[:,10] = .5
        raw[150:,14] = 1
        self.assertTrue(accepted(raw))
        self.assertEqual(score(raw,'')['reason'],'ok')
        for row,col,value in [(10,10,0),(10,14,1),(299,14,0),(125,3,.2),(200,0,1.1),
                              (177,2,1.1),(10,8,13),(299,13,.51)]:
            fault = raw.copy()
            fault[row,col] = value
            self.assertFalse(accepted(fault))
            self.assertNotEqual(score(fault,'')['reason'],'ok')

    def test_sensor_and_following(self):
        p = np.array([0.,0.,34.,0.])
        sim = Plant(build(),p,3,True)
        sim.cycle(p+[.4,0,0,.01])
        raw = np.array(sim.raw)
        np.testing.assert_array_equal(sim.pose,raw[8,:4])
        np.testing.assert_array_equal(raw[:3,4:8],np.tile(p,(3,1)))
        self.assertEqual(raw[3,7],.01)
        self.assertAlmostEqual(features(p,np.zeros(6),raw[3,4:8])[17],.1)

    def test_no_action_outside_set(self):
        choices,_,_,worst = rank(np.zeros(4),np.zeros(6),[20,0,0],np.zeros((6,19)),SCALE)
        self.assertLess(worst.max(),0)
        self.assertIsNone(choices['V7'])
        self.assertEqual(branch(None,None,None),'no_candidate')

    def test_robust_keeps_feasible_first(self):
        choices,_,_,worst = rank(np.zeros(4),np.zeros(6),[1,0,.087],np.zeros((6,19)),SCALE)
        self.assertGreater(worst[choices['A']],0)
        self.assertEqual(choices['A'],choices['V7'])
        self.assertAlmostEqual(GRID[choices['A'],2],np.radians(-5))
