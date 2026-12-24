import csv
import json
import unittest
from hashlib import sha256
from math import radians
import numpy as np

from contact_sim.observation_queue import Frame, project
from experiments import yaw_sequence as old
from experiments.recovery_forks import split_view
from experiments.v60_replay import camera, force, BASE
from policy.recovery_baselines import Rules, delay_quantile, choose

AGES = dict(vision=500,wrench=30,tracking=30)
RULES = Rules(240)


def decide(policy, stage, remaining, frames=(), now=1800):
    event = project(frames,stage=stage,now_ms=now,deadline_ms=now+remaining,max_age_ms=AGES)
    return choose(policy,event,RULES)


def image(v, arrival=1800):
    return Frame('vision',1,1700,arrival,v,'C')


def probe(z):
    return [Frame('wrench',i,1770+i*5,1780+i*5,(0,0,z,0,0,0),'B') for i in range(4)]


class Recovery(unittest.TestCase):
    def test_reserves(self):
        self.assertEqual(delay_quantile([240,60]*20),240)
        for method in ('B4','B5'):
            for remaining,kind in [(2470,'probe'),(2469,'look'),(1670,'look'),(1669,'direct')]:
                self.assertEqual(decide(method,'A',remaining).kind,kind)
            self.assertEqual(decide(method,'B',2070,probe(1)).kind,'retreat')
            self.assertEqual(decide(method,'B',2069,probe(1)).kind,'direct')
            self.assertEqual(decide(method,'B',2070,probe(.99)).kind,'direct')
            self.assertEqual(decide(method,'B',2070,probe(1)[:-1]).kind,'exit')
            for left,kind in [(1350,'correct'),(1349,'hold')]:
                self.assertEqual(decide(method,'C',left,[image((2,0,3))]).kind,kind)

    def test_no_future(self):
        for method in ('once','look','retry','exit','B4','B5','W'):
            for arrival in (1860,2040):
                later = image((3,0,6),arrival)
                self.assertEqual(decide(method,'A',2400,[later]),decide(method,'A',2400))
                if method not in ('once','look'):
                    self.assertEqual(decide(method,'B',2200,probe(1)+[later]),
                                     decide(method,'B',2200,probe(1)))
            self.assertIsNone(choose(method,None,RULES))

    def test_proportional(self):
        for v,expected in [((.49,0,.99),(0,0,0)),((1,0,-2),(-.75,0,1.5)),
                           ((3,4,12),(-1.2,-1.6,-6)),((None,None,2),(0,0,-1.5))]:
            np.testing.assert_allclose(decide('B5','C',1500,[image(v)]).delta,expected)
        self.assertEqual(decide('exit','C',1500,[image((1,1,None))]).kind,'exit')
        self.assertEqual(decide('B4','C',1500,[image((2,0,3))]).delta,(-2.,0.,-6.))

    def test_blind(self):
        frames = probe(2)+[image((2,0,3))]
        forks = split_view(frames,1800,3800,AGES,RULES)
        self.assertEqual(forks['W'][0].recent_wrench(),forks['retry'][0].recent_wrench())
        self.assertEqual(forks['retry'][1].kind,'correct')
        self.assertEqual(forks['W'][1].kind,'hold')
        with self.assertRaises(ValueError):
            choose('W',forks['retry'][0],RULES)
        self.assertEqual(split_view(frames,1800,3800,AGES,RULES,stopped=True),
                         dict(W=(None,None),retry=(None,None)))

    def test_archived_snapshot_order(self):
        # One known development fixture with a nonzero correction. Never an S1 parent.
        cfg = json.loads(old.CFG.read_text())
        c = next(old.design(cfg))
        w = old.World(cfg,c)
        target = old.START+w.first
        target[:2] += 1/np.sqrt(2)
        w.move(target,200)
        fork = w.snap()
        labels = {('once','both'):'D', ('retry','none'):'W', ('retry','both'):'retry'}
        with (BASE/'episodes.csv').open() as f:
            archive = {labels[r['policy'],r['view']]:r['digest'] for r in csv.DictReader(f)
                       if r['parent']==old.identity(c,1) and r['cost']=='60'
                       and (r['policy'],r['view']) in labels}

        def execute(branch):
            w.rewind(fork)
            if branch != 'D':
                w.move_z(-2,400)
                frames = force(w.tr,w.err)
                self.assertEqual(decide('retry','B',2000,frames).kind,'retreat')
                w.move_z(6,400)
                w.hold(80)
                sample = w.i
                w.hold(60)
                frames.append(camera(w.tr,c,w.cam[1],sample,w.i,'both','C'))
                action = split_view(frames,w.i,3800,AGES,RULES)[branch][1]
                if action.kind == 'correct':
                    dx,dy,turn = action.delta
                    w.move(w.cmd+[dx,dy,0,radians(turn)],200)
            w.insert()
            return w.tr[:w.i].copy()

        results = {key:execute(key) for key in ('D','W','retry')}
        for key in ('retry','W','D'):
            np.testing.assert_array_equal(execute(key),results[key])
            self.assertEqual(sha256(results[key].tobytes()).hexdigest(),archive[key])
            np.testing.assert_array_equal(results[key][:1400],results['D'][:1400])
        np.testing.assert_array_equal(results['W'][:2340],results['retry'][:2340])
        self.assertFalse(np.array_equal(results['W'][2340:],results['retry'][2340:]))
