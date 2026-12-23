import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from experiments.yaw_sequence import (CFG, ROOT, decide, design, identity, simulate, probe_fz, score)
from experiments.sequence_review import KEYS, audit_archive, pair


class SequenceTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CFG.read_bytes())

    def test_coverage(self):
        cases = list(design(self.cfg))
        self.assertEqual(len({identity(c,s) for c in cases for s in (-1,0,1)}),288)
        self.assertEqual(len(KEYS),32)

    def test_mask_and_thresholds(self):
        with self.assertRaises(ValueError):
            decide(np.ones(3),'both',1540,1539)
        np.testing.assert_allclose(decide(np.full(3,np.nan),'none',1540,1540),0)
        np.testing.assert_allclose(decide(np.array([0,2,np.nan]),'xy',1540,1540),[0,-2,0,0])
        np.testing.assert_allclose(decide(np.array([np.nan,np.nan,-3]),'yaw',1540,1540),
                                   [0,0,0,np.pi/30])
        np.testing.assert_allclose(decide(np.array([1,0,2]),'both',1540,1540),0)

    def test_no_future_force(self):
        tr = np.zeros((1900,19))
        tr[1770:1790:5,10] = 2
        tr[1786:,10] = 90
        self.assertEqual(probe_fz(tr,np.zeros((400,6))),2)

    def test_relative_hold_and_timeout(self):
        c = dict(yaw=0.,error_x=0.,error_y=0.)
        tr = np.zeros((3100,19))
        tr[2800:,2] = -.01
        tr[-150:,15] = 1
        self.assertEqual(score(tr,c,2800,'')['reason'],'ok')
        self.assertEqual(score(tr[:-1],c,2800,'timeout')['reason'],'timeout')
        tr[-1,0] = .007
        self.assertEqual(score(tr,c,2800,'')['reason'],'geometry')

    def test_exit_is_loss(self):
        r = dict(reason='exit',sample='2280',dx=0,dy=0,turn=0)
        p = pair(dict(reason='ok'),r)
        self.assertTrue(p['exit'] and p['loss'] and not p['both'])
        self.assertEqual(p['delta_ns'],'')

    def test_replay(self):
        c = next(design(self.cfg))
        with TemporaryDirectory(dir=ROOT/'outputs') as tmp:
            root = Path(tmp)
            results = simulate((self.cfg,c,root))
            for s in (0,1,-1):
                name = identity(c,s)
                g = {(r['cost'],r['view'],r['policy']):{k:str(v) for k,v in r.items()}
                     for r in results if r['parent']==name}
                self.assertEqual(g.keys(),KEYS)
                audit_archive(root,name,c,g,self.cfg)
