import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from experiments.peg_direction import CFG, ROOT, grid, methods, simulate, window
from experiments.peg_weak import simulate as simulate_single
from experiments.direction_review import audit, compare, peg_reason, summarize


class DirectionTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CFG.read_bytes())

    def test_new_noise_grid(self):
        cases = list(grid(self.cfg))
        self.assertEqual(len({c['parent'] for c in cases}),3200)
        self.assertEqual(len({c['seed'] for c in cases}),400)
        for a,b in zip(cases[::2],cases[1::2]):
            self.assertEqual(b['seed']-a['seed'],200)
            self.assertEqual((a['batch'],b['batch']),('original','fresh'))
            for k in ('error_x','error_y','noise','delay_ms','geometry'):
                self.assertEqual(a[k],b[k])

    def test_only_direction_changes(self):
        frames = np.zeros((4,6))
        frames[:3,0] = -1.
        frames[-1,:3] = [.7,0,.6]
        m = methods(frames)
        self.assertEqual(m['weak2_single'],'forced2')
        self.assertEqual(m['weak2_mean4'],'mean2')
        self.assertEqual(m['weak2_guard'],'vision')
        self.assertEqual(m['gate4_mean4'],'vision')
        frames[-1,2] = 1.2
        self.assertEqual(methods(frames)['gate4_mean4'],'mean4')
        frames[:3,0] = .1
        self.assertEqual(methods(frames)['gate4_guard'],'forced4')

    def test_orthogonal_guard(self):
        frames = np.zeros((4,6))
        frames[0,:2] = [-1,1]
        frames[-1,:3] = [1,0,2]
        self.assertEqual(methods(frames)['gate4_guard'],'vision')

    def test_window_excludes_later_samples(self):
        tr = np.zeros((650,22))
        tr[:,12:18] = np.arange(650)[:,None]
        for delay in (10,30):
            v = window(tr,delay)
            np.testing.assert_array_equal(v[:,0],np.arange(600,620,5)-delay-47.5)
            tr[620:] = 1e9
            np.testing.assert_array_equal(window(tr,delay),v)

    def test_independent_endpoints(self):
        r = dict(error_x=0,error_y=0,chamfer_mm=2)
        tr = np.zeros((151,22))
        self.assertEqual(peg_reason(tr,r,False),'unseated')
        tr[-150:,2] = -15.
        self.assertEqual(peg_reason(tr,r,False),'ok')
        tr[1,0] = 4
        self.assertEqual(peg_reason(tr,r,False),'geometry')
        self.assertEqual(peg_reason(tr,r,True),'load')

    def test_fork_and_audit(self):
        c = next(c for c in grid(self.cfg) if c['parent']=='54061400_42_1_10_base')
        with TemporaryDirectory(dir=ROOT/'outputs') as folder:
            root = Path(folder)
            archive = root/'single'
            archive.mkdir()
            baseline = simulate_single((self.cfg,c,archive))
            old = {r['method']:{k:str(v) for k,v in r.items()} for r in baseline}
            rows = simulate((self.cfg,c,root,archive,old))
            group = {r['method']:{k:str(v) for k,v in r.items()} for r in rows}
            actions = audit(group,c,old,root)
            pairs = list(compare(c,actions))
            self.assertEqual(len(pairs),6)
            self.assertTrue(all(r['subset']=='weak_loss' for r in pairs))
            self.assertEqual(actions['weak2_mean4']['method'],'mean2')
            self.assertEqual(actions['weak2_single']['reason'],'load')
            self.assertEqual(pairs[3]['delta_ns'],'')
            self.assertTrue(pairs[3]['gate_loss'])
            self.assertEqual(summarize(pairs)[0]['n'],1)
