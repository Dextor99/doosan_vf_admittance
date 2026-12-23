import json
import unittest
import numpy as np
from contact_sim.paired_v54 import forced_axis, direction
from experiments.peg_first_step import CFG, parents, Outer, settings
from experiments.first_step_review import rules, rank, summarize, CHANNELS


class FirstStepTests(unittest.TestCase):
    def test_grid(self):
        grid = list(parents(json.loads(CFG.read_bytes())))
        self.assertEqual(len({c['parent'] for c in grid}),600)
        for c in grid:
            self.assertAlmostEqual(np.hypot(c['error_x'],c['error_y']),
                                   abs(c['camera_mm']+c['shift_mm']))

    def test_gate(self):
        v = np.zeros(6)
        np.testing.assert_array_equal(forced_axis(v),[1,0])
        self.assertEqual(rules(v),dict(gate4=0,gate2=0,adaptive=0))
        v[2],v[3] = 1,.006
        self.assertEqual(rules(v)['adaptive'],4)
        v[0] = .45
        self.assertEqual(rules(v)['adaptive'],2)
        for m in (.006,.005):
            v[3] = m
            np.testing.assert_array_equal(direction(v[None,:],'moment'),forced_axis(v))

    def test_fork(self):
        cfg = json.loads(CFG.read_bytes())
        c = next(parents(cfg))
        world = Outer(settings(cfg,c),c)
        base,_ = world.run_loop('vision','50')
        for mm in (2,4):
            tr,r = world.run_loop(f'forced{mm}','50')
            self.assertAlmostEqual(np.hypot(r['move_x'],r['move_y']),mm)
            np.testing.assert_array_equal(base[:world.k],tr[:world.k])
        np.testing.assert_array_equal(world.run_loop('vision','50')[0],base)

    def test_pair_denominators(self):
        def episode(mm,reason):
            return dict(mm=mm,ok=reason=='ok',reason=reason,impulse_ns=mm,time_s=1,
                        camera_mm='1',shift_mm='0',variant='first',**dict.fromkeys(CHANNELS,0))
        group = {0:episode(0,'load'),2:episode(2,'ok'),4:episode(4,'unseated')}
        self.assertLess(rank(group[4]),rank(group[0]))
        choices,rows = summarize({'a':group})
        self.assertEqual(choices[0]['oracle'],2)
        oracle = next(r for r in rows if r['method']=='oracle')
        self.assertEqual((oracle['wins'],oracle['losses'],oracle['delta_time_s']),(1,0,''))
