import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from experiments.peg_trigger import CFG, ROOT, grid, methods, simulate
from experiments.trigger_review import audit, compare, summarize


class TriggerTests(unittest.TestCase):
    def test_grid(self):
        cases = list(grid(json.loads(CFG.read_bytes())))
        self.assertEqual(len({c['parent'] for c in cases}),4800)
        self.assertEqual(len({c['seed'] for c in cases}),600)
        self.assertEqual(sum(c['batch']=='confirm' for c in cases),1600)

    def test_rescue_only_changes_direction_condition(self):
        frames = np.zeros((4,6))
        frames[:3,0] = .8
        frames[-1,2] = 1
        self.assertEqual(methods(frames),dict(last='vision',mean='vision',rescue='mean4'))
        frames[:3,2] = 2
        frames[-1,2] = .999
        self.assertEqual(methods(frames),dict(last='vision',mean='mean4',rescue='vision'))

    def test_thresholds_and_removal(self):
        frames = np.zeros((4,6))
        frames[:,2] = 1
        for k,val in [(0,.45),(4,.006)]:
            frames[-1,k] = val
            self.assertEqual(methods(frames),dict(last='mean4',mean='vision',rescue='mean4'))
            frames[-1,k] = 0

    def test_shared_trajectory_and_audit(self):
        c = next(c for c in grid(json.loads(CFG.read_bytes())) if c['batch']=='confirm')
        with TemporaryDirectory(dir=ROOT/'outputs') as folder:
            root = Path(folder)
            rows = simulate((json.loads(CFG.read_bytes()),c,root,None,{}))
            group = {r['method']:{k:str(v) for k,v in r.items()} for r in rows}
            self.assertEqual(len(group),1)
            records = list(compare(c,audit(group,c,{},root)))
            self.assertEqual(len(records),3)
            self.assertFalse(any(r['fire'] for r in records))
            group['vision']['sample_force_n'] = '12'
            with self.assertRaises(AssertionError):
                audit(group,c,{},root)

    def test_losses_and_misses(self):
        c = next(grid(json.loads(CFG.read_bytes())))
        hold = dict(method='vision',reason='load',sample_force_n=1.,impulse_ns=3.,time_s=1.)
        move = dict(hold,method='mean4',reason='ok')
        pairs = list(compare(c,dict(last=hold,rescue=move,mean=move)))
        row = next(r for r in summarize(pairs) if r['level']=='miss' and r['rule']=='mean')
        self.assertEqual((row['win'],row['added'],row['delta_ns']),(1,1,''))
        dropped = list(compare(c,dict(last=move,rescue=move,mean=hold)))[1]
        self.assertTrue(dropped['removed'] and dropped['loss'])
