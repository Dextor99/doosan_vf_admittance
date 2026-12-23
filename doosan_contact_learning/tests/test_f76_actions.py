import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from contact_sim.mm_v54 import noise
from experiments.peg_menu import CFG, ROOT, ACTIONS, Outer, grid, settings
from experiments.menu_numeric import match
from experiments.menu_review import classify, visible
from experiments.cross_v54 import decision
from experiments.yaw_recovery import select
from experiments.joint_yaw import simulate
from experiments.joint_review import verify_trace


class MenuTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CFG.read_bytes())

    def test_coverage_and_pairing(self):
        cases = {c['parent']:c for c in grid(self.cfg)}
        self.assertEqual(len(cases),5500)
        for c in cases.values():
            if c['batch']=='novel':
                other = cases[c['parent'].replace('novel','colored')]
                self.assertEqual([c[k] for k in ('error_x','error_y','seed','mu')],
                                 [other[k] for k in ('error_x','error_y','seed','mu')])
                self.assertIn(c['mu'],(.22,.26))

    def test_noise_sensitivity(self):
        c = next(c for c in grid(self.cfg) if c['batch']=='colored')
        x = noise(settings(self.cfg,c),c)[:,0]
        y = noise(settings(self.cfg,dict(c,batch='novel')),c)[:,0]
        self.assertGreater(np.corrcoef(x[1:],x[:-1])[0,1],.7)
        self.assertLess(abs(np.corrcoef(y[1:],y[:-1])[0,1]),.15)

    def test_online_and_forced_menu(self):
        frames = np.zeros((4,6))
        g = {m:dict(reason='ok' if m=='forced4' else 'load') for m in ACTIONS}
        r = classify(g,frames)
        self.assertEqual((r['main'],r['full'],r['gated_full']),(0,1,False))
        frames[:,2] = 1
        frames[:3,0] = .8
        self.assertEqual(visible(frames),dict(baseline='mean4',short='mean2',adaptive='mean2',last='mean4'))
        frames[-1,0] = .6
        self.assertTrue(classify(g,frames)['gated_full'])

    def test_frozen_direction(self):
        c = next(grid(self.cfg))
        w = Outer(settings(self.cfg,c),c)
        with self.assertRaises(ValueError):
            w.run_loop('mean4','50',fixed_axis=[2.,0.])
        _,r = w.run_loop('mean4','50',fixed_axis=[0.,-1.])
        self.assertEqual((r['move_x'],r['move_y']),(0,-4))

    def test_matching(self):
        jobs = list(match(self.cfg))
        self.assertEqual(len(jobs),28)
        self.assertEqual(sum(a[3]['method']==b[3]['method'] for a,b in zip(jobs[::2],jobs[1::2])),13)


class JointTests(unittest.TestCase):
    def test_arrival_and_visibility(self):
        self.assertEqual(decision({},'hidden'),0)
        self.assertEqual(decision({},'visible',1179),0)
        self.assertEqual(decision({'angle_1120':4},'visible',1180),-6)
        self.assertEqual(decision({},'recovered',1189),0)
        self.assertEqual(decision({'angle_1130':-4},'recovered',1190),6)

    def test_fallback(self):
        axis = np.array([1.,0.])
        for pos in [np.zeros(2),np.array([-1.,0.]),np.array([0.,1.])]:
            a = select(axis,{'angle_1120':5},pos)
            np.testing.assert_array_equal(a['hidden'][0],axis)
            self.assertEqual(a['hidden'][1],0)
            self.assertEqual(a['fallback'][1],-6)
            np.testing.assert_array_equal(a['fallback'][0],-pos if pos[1] else axis)

    def test_joint_fork(self):
        with TemporaryDirectory(dir=ROOT/'outputs') as tmp:
            records = simulate((json.loads(CFG.read_bytes()),0,0,.18,Path(tmp)))
            self.assertEqual(len(records),9)
            self.assertEqual(len({r['prefix'] for r in records}),1)
            for r in records:
                with np.load(Path(tmp)/f"{r['parent']}_{r['mm']}_{r['turn']}.npz") as data:
                    verify_trace(data['trace'],{k:str(v) for k,v in r.items()})


class FieldTests(unittest.TestCase):
    def test_units_visibility_time_and_split(self):
        from experiments.field_f76 import HEADER,analyze
        r = dict.fromkeys(HEADER,'1')
        r.update(split='fit',missing_reason='',visible='0',camera_x_mm='',camera_y_mm='',
                 ry_mm='0',rz_mm='0',rx_mm='100',fy_n='2',fz_n='0',mz_nm='.3')
        result = analyze([r])[0]
        self.assertAlmostEqual(result['tip_mz_nm'],.1)
        self.assertNotIn('camera_error_mm',result)
        with self.assertRaises(ValueError):
            analyze([r,dict(r,split='check',frame_id='2',sample_s='2')])
        with self.assertRaises(ValueError):
            analyze([dict(r,arrival_s='2')])
        self.assertEqual(analyze([dict(r,missing_reason='unavailable')])[0]['missing_reason'],'unavailable')
