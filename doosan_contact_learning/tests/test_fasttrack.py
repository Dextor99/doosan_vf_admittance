import unittest
from dataclasses import replace
from contact_sim.observation_queue import Decision
from policy.fasttrack import Prefix, select, margin
from policy.recovery_baselines import Rules
from experiments.fasttrack import groups, expand

class FastTrack(unittest.TestCase):
    def test_plan(self):
        g = groups()
        self.assertEqual(sum(map(len,g.values())),4896)
        self.assertTrue(all(len(expand(v))==64 for v in g.values()))
        self.assertFalse(any(r['pilot']=='1' for v in g.values() for r in v))

    def test_route(self):
        obs = Prefix((2,0,0),(0,0,0))
        self.assertGreater(margin(obs),0)
        self.assertLess(margin(Prefix((5,0,0),(0,0,0))),0)
        good = dict(pass_rate=1,time=2900,impulse=1)
        layer = dict(parents=8,high=good,probe=dict(good,time=2600))
        e = Decision('A',1400,2480,())
        def action(ms,model):
            return select(replace(e,remaining_ms=ms),obs,model,Rules(240)).kind
        self.assertEqual(action(2480,{'covered':layer}),'probe')
        self.assertEqual(action(2479,{'covered':layer}),'look')
        self.assertEqual(action(1674,{}),'exit')
        self.assertEqual(action(2480,{}),'look')
        for change in (dict(time=2900),dict(pass_rate=.99),dict(impulse=1.1)):
            self.assertEqual(action(2480,{'covered':dict(layer,probe=dict(layer['probe'],**change))}),'look')
