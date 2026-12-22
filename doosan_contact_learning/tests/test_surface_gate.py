import json
import unittest

import numpy as np

from experiments.surface_gate import CONFIG, design, forces, advance, inputs, peaks, MENU
from experiments.surface_gate_review import comparison, index
from contact_sim.surface import SurfaceRun


class SurfaceGateTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CONFIG.read_bytes())
        self.families = design(self.cfg)

    def test_disjoint_balanced(self):
        self.assertEqual(len({f["seed"] for f in self.families}-set(range(320300,320336))),60)
        for shape in ("flat","slope","arc"):
            for level in ("regular","edge"):
                part = [f for f in self.families if (f["shape"],f["level"])==(shape,level)]
                self.assertEqual(len(part),10)
                self.assertEqual(sum(f["offset_m"]>0 for f in part),5)
        for override in (dict(training=True),dict(check_trials=[3,4,5,6]),dict(seed=1)):
            with self.assertRaises(ValueError):
                design(dict(self.cfg,**override))

    def test_external_clock(self):
        # Development fixture only. Never launch the diagnostic batch in tests.
        from experiments.surface import plan
        env = inputs(self.cfg)[0]
        run = SurfaceRun(env,next(plan(env)))
        run.advance(80,MENU["nominal"])
        snapshot = run.snapshot()
        f = forces(123,0,.004)
        self.assertFalse(np.array_equal(f,forces(123,4,.004)))
        np.testing.assert_allclose(np.linalg.norm(f,axis=1),.004)
        advance(run,160,"nominal",f)
        other = SurfaceRun.restore(snapshot)
        advance(other,32,"nominal",f)
        advance(other,128,"nominal",f)
        np.testing.assert_array_equal(run.trace,other.trace)
        advance(other,80,"nominal",np.zeros_like(f))
        advance(run,80,"nominal",f)
        self.assertFalse(np.array_equal(run.data.qpos,other.data.qpos))

    def test_missing_rejected_or_leaked(self):
        states = [dict(episode_id="e",allowed="nominal")]
        data = [dict(episode_id="e",first="nominal",trial=4,Y=1.,phase="check")]
        self.assertEqual(index(states,data,"check",[4]),{("e","nominal",4):1.})
        for invalid in ([],data*2,[dict(data[0],first="left")],[dict(data[0],phase="selection")],
                        [dict(data[0],trial=3)],[dict(data[0],Y=float("nan"))]):
            with self.assertRaises(ValueError):
                index(states,invalid,"check",[4])

    def test_strict_threshold_reversal_and_empty(self):
        states = [dict(episode_id="e",allowed="a|b",selected="a",G="b",B1="b",B2="b",P="b"),
                  dict(episode_id="x",allowed="",selected="")]
        def phase(value,trials):
            return {("e",a,t):v for t in trials for a,v in [("a",value),("b",0.)]}
        for value,eligible in ((.02,False),(.03,True),(-.01,False),(0.,False)):
            table,_,pairs = comparison(states,phase(.1,range(4)),phase(value,range(4,8)),self.cfg)
            self.assertEqual(table[0]["check_best"],value)
            self.assertEqual(table[0]["eligible"],eligible)
            self.assertIsNone(table[1]["check_best"])
            self.assertEqual(pairs[0]["reversal"],value<0)
            self.assertEqual(pairs[0]["tie"],value==0)

    def test_intermediate_violation(self):
        t = np.zeros((400,21))
        t[199,2] = .00012
        r = peaks(t,dict(max_normal_n=.48,max_moment_nm=.0005,path_band_m=.0001))
        self.assertFalse(r["actual_ok"])
        self.assertTrue(r["grid_ok"])
