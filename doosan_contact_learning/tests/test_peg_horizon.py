import json
from math import cos, pi, sin
import unittest
from unittest.mock import patch

import numpy as np

from experiments import branch, horizon_review, peg_horizon
from policy.episode import Menu


class HorizonTests(unittest.TestCase):
    def test_extend_same_disturbance(self):
        cfg = json.loads(branch.CONFIG.read_bytes())
        before = branch.disturbance(cfg,401000,0)
        extended = peg_horizon.continuation(cfg,401000)
        np.testing.assert_array_equal(extended[:len(before)],before)
        self.assertEqual(len(extended),branch.START+52*branch.STEPS)
        self.assertEqual(cfg["max_segments"],4)

    def test_polygon_throat_and_tolerance(self):
        f = dict(clamp_rad=.2,peg_radius_m=.005,bore_radius_m=.0055)
        ep = dict(tolerance_m=.000055,faces=32)
        def gap(angle):
            return peg_horizon.throat_gap(.000555*cos(angle),.000555*sin(angle),f,ep)
        self.assertAlmostEqual(gap(.2),0)
        self.assertLess(gap(.2+pi/32),0)
        self.assertAlmostEqual(gap(.2+pi/16),0)

    def test_first_suggestion_and_empty(self):
        rows = [dict(index=i,choice="",rejected='{"a":"limit"}') for i in range(2)]
        a = Menu({"a":1},{},{})
        b = Menu({},{"a":"limit"},{})
        with patch.object(horizon_review.episode,"screen",side_effect=[a,b,a,b]):
            self.assertEqual(horizon_review.replay(rows,[{},{}],()),(2,(0,"a",None)))
        with patch.object(horizon_review.episode,"screen",side_effect=[a,b]):
            with self.assertRaises(ValueError):
                horizon_review.replay(rows,[{}],())

    def test_replay_mismatch(self):
        row = dict(index=0,choice="a",rejected="{}")
        with patch.object(horizon_review.episode,"screen",return_value=Menu({},{},{})):
            with self.assertRaises(ValueError):
                horizon_review.replay([row],[{}],())
