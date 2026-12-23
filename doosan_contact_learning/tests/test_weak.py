import json
import unittest
from tempfile import TemporaryDirectory
from pathlib import Path

import numpy as np

from experiments.peg_weak import CFG, parents, choices, config, simulate
from experiments.weak_review import compare, summarize, verify_trace


class WeakTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CFG.read_bytes())

    def test_grid(self):
        grid = list(parents(self.cfg))
        self.assertEqual(len({c['parent'] for c in grid}),1600)
        self.assertEqual(len({c['seed'] for c in grid}),200)
        for c in grid:
            self.assertAlmostEqual(c['error_x']**2+c['error_y']**2,c['camera_mm']**2+c['mount_mm']**2)
            p = config(self.cfg,c)['profiles']['base']
            self.assertEqual(p['delay_ms'],c['delay_ms'])
            self.assertEqual(p['bias_n'],.4)
            self.assertEqual(p['drift_n_s'],.02)
            self.assertEqual(p['force_sd_n'],.1 if c['noise']=='base' else .3)

    def test_frozen_boundaries(self):
        for fz,gate,weak in [(.499,0,0),(.5,0,2),(.999,0,2),(1.,4,4)]:
            v = np.array([.6,0,fz,0,0,0])
            self.assertEqual(choices(v),dict(gate4=gate,weak2=weak))

    def test_pair_denominators(self):
        a = dict(parent='a',seed_group='1',mount_mm='1',delay_ms='10',noise='base',
                 camera_mm='3',gate4='0',weak2='2',mm='0',reason='ok',fz=.7,
                 error_x='3',error_y='0',move_x=0.,move_y=0.,
                 true_fz=0.,true_force=0.,impulse_ns=1.,time_s=1.)
        b = dict(a,mm='2',reason='load',impulse_ns=8.,move_y=2.)
        loss = compare(a,b)
        self.assertTrue(loss['worse'])
        self.assertFalse(loss['away'])
        self.assertTrue(loss['false_trigger'] and loss['no_contact'] and loss['loss'])
        c = dict(a,true_fz=.6,true_force=.6)
        win_impulse = compare(c,dict(b,reason='ok',impulse_ns=.8))
        total = summarize([loss,win_impulse])[0]
        self.assertEqual((total['both'],total['loss'],total['weak_stop']),(1,1,1))
        self.assertAlmostEqual(total['delta_impulse_ns'],-.2)
        self.assertEqual(summarize([loss])[0]['delta_time_s'],'')

    def test_delayed_trace(self):
        c = next(c for c in parents(self.cfg) if c['delay_ms']==30)
        with TemporaryDirectory(dir=CFG.parent.parent/'outputs') as folder:
            root = Path(folder)
            rows = simulate((self.cfg,c,root))
            with np.load(root/(c['parent']+'.npz')) as data:
                for r in rows:
                    tr = data[f"a{r['mm']}"]
                    verify_trace(tr,r)
                    tr[0,0] += 1
                    with self.assertRaises(ValueError):
                        verify_trace(tr,r)
