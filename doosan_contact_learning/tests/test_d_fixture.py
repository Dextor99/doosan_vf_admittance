import unittest
import numpy as np
from experiments.d_fixture import VERSION, N, D, G, P, R, BORE, offset, margins, yaw_limit


@unittest.skipUnless(VERSION == 1, "V1 cases")
class Fixture(unittest.TestCase):
    def test_offsets(self):
        np.testing.assert_allclose(offset(0), P)
        np.testing.assert_allclose(np.ptp(offset(G),axis=0),[72,96])
        np.testing.assert_allclose((offset(G)@N.T).max(axis=0),D+5)
        self.assertEqual(BORE-R,5)

    def test_contact_isolation(self):
        self.assertTrue(all(d>0 for d in margins(3,0,0)))
        self.assertAlmostEqual(margins(6,0,0,True)[1],1)
        self.assertAlmostEqual(margins(6,0,0)[1],-1)
        outer,inner=margins(0,0,7.5)
        self.assertLess(outer,0)
        self.assertGreater(inner,0)
        self.assertGreater(margins(0,0,7.5,True)[0],0)
        self.assertAlmostEqual(yaw_limit(False),6.98628573)
        self.assertAlmostEqual(yaw_limit(True),8.47690774)


class FixtureV2(unittest.TestCase):
    def test_three_mm(self):
        import json, os, subprocess, sys
        data = json.loads(subprocess.check_output(
            [sys.executable, '-m', 'experiments.d_fixture'],
            env=dict(os.environ, D_FIXTURE_VERSION='2')))
        np.testing.assert_allclose((np.array(data['wall_xy_mm'])@N.T).max(axis=0),D+3)
        self.assertEqual(data['inner_clearance_mm'],3)
        self.assertEqual(data['entry_inner_clearance_mm'],5)
        self.assertAlmostEqual(data['yaw_straight_deg'],4.10696713)
        self.assertAlmostEqual(data['yaw_mouth_deg'],5.53071946)
        cases = {tuple(c['xy_yaw']):c for c in data['examples']}
        self.assertEqual(cases[4,0,0]['straight_outer_inner'],[-1,-1])
        self.assertGreater(cases[0,0,5]['entry_outer_inner'][0],0)
        self.assertLess(cases[0,0,5]['straight_outer_inner'][0],0)
