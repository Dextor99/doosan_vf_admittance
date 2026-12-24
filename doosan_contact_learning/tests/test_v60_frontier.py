import itertools
import math
import unittest
from policy.sensing_frontier import ORDER, classify, switch_windows


class Switching(unittest.TestCase):
    def test_exact_thresholds(self):
        for values in itertools.product([0,1,2,math.inf], repeat=4):
            bounds = {k:(v,v) for k,v in zip(ORDER,values)}
            observed = set()
            for budget in (0,1,2):
                affordable = tuple(k for k,v in zip(ORDER,values) if v <= budget)
                observed.add(affordable)
                for key, window in switch_windows(bounds).items():
                    self.assertEqual(affordable == key,
                                     bool(window and window[0] <= budget < window[1]))
            expected = all(ORDER[:j] in observed for j in range(1,4))
            self.assertEqual(classify(bounds),'GUARANTEED' if expected else 'IMPOSSIBLE')

    def test_overlapping_bounds(self):
        self.assertEqual(classify(dict.fromkeys(ORDER,(0,1))),'UNKNOWN')
        self.assertEqual(classify(dict(VM=(0,1),V=(1,2),M=(3,3),blind=(4,5))),'UNKNOWN')
        self.assertEqual(classify(dict(VM=(2,3),V=(0,4),M=(0,2),blind=(5,6))),'IMPOSSIBLE')
        with self.assertRaises(ValueError):
            classify(dict.fromkeys(ORDER,(0,float('nan'))))

    def test_joint_overhead(self):
        b = dict(VM=(1.15,1.15),V=(1.277642,)*2,M=(1.315939,)*2,blind=(math.inf,)*2)
        self.assertEqual(classify(b),'GUARANTEED')
        b['VM'] = (1.35,)*2
        self.assertEqual(classify(b),'IMPOSSIBLE')
        self.assertIsNone(switch_windows(b)[('VM',)])
