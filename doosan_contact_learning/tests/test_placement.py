import json
import tempfile
import unittest
from pathlib import Path

import mujoco as mj
import numpy as np

from contact_sim.placement import SlotRun, outline, walls
from experiments.placement import CONFIG, design, restore, save_snapshot
from experiments.placement_review import controls, label, loads
from policy.placement import MENU, commands, decide, follow


class PlacementTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CONFIG.read_bytes())
        self.ep = json.loads((CONFIG.parent/"endpoints.json").read_bytes())["placement"]
        self.f = dict(next(design(self.cfg)),x_m=0.,y_m=0.,yaw_rad=0.,clearance_m=.00015)
        self.run = SlotRun(self.cfg,self.f)
        self.model = dict(weights=np.zeros((7,10)),radius=np.array([.02,.0001]))

    def test_slot_open_and_keyed(self):
        poly = outline(self.cfg)
        normals,_,limits = walls(poly)
        self.assertAlmostEqual(limits[-1],.002)
        self.assertAlmostEqual(poly[:,0].min(),-.004)
        self.assertTrue(np.all(normals@poly.T<=limits[:,None]+1e-12))
        for yaw,contact in ((0.,False),(np.pi,True)):
            run = SlotRun(self.cfg,dict(self.f,yaw_rad=yaw))
            self.assertEqual(run.model.nv,3)
            for z in (.00005,.001,.00295):
                run.data.qpos[2] = -z
                mj.mj_forward(run.model,run.data)
                self.assertEqual(run.data.ncon>0,contact)
        self.run.data.qpos[2] = -.00301
        mj.mj_forward(self.run.model,self.run.data)
        self.assertGreater(self.run.data.ncon,0)

    def test_independent_hold_and_counterexamples(self):
        with tempfile.TemporaryDirectory() as folder:
            good,mirror,blocked,short = controls(self.cfg,self.ep,Path(folder))
            self.assertTrue(good["constrained"])
            self.assertFalse(good["completed"])
            for r in (mirror,blocked):
                self.assertEqual(r["failure"],"overload")
                self.assertEqual(r["ph"],0.)
            self.assertGreater(short["ph"],.95)
            self.assertFalse(short["constrained"])
            t = np.load(Path(folder)/"aligned.npy")
            self.assertGreater(t[:,15].max(),0)
            self.assertLess(t[:,9].min(),0.)

    def test_restore_after_seating(self):
        run = self.run
        for dz in (.00125,.00125,.0008):
            run.advance((0,0,dz))
        self.assertEqual(run.outcome(self.ep)["phase"],"seated")
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            save_snapshot(run,folder)
            run.advance((0,0,0))
            expected = np.asarray(run.trace)
            restore(run,folder)
            run.advance((0,0,-.0005))
            self.assertEqual(run.outcome(self.ep)["failure"],"lost_seat")
            restore(run,folder)
            run.advance((0,0,0))
            np.testing.assert_array_equal(run.trace,expected)
            self.assertTrue(run.outcome(self.ep)["constrained"])

    def test_delays_and_leakage(self):
        run = self.run
        run.advance((0,0,0),.02)
        v = run.view()
        self.assertEqual(v["vision"]["age_s"],.004)
        self.assertEqual(len(v["wrist"]["values"]),8)
        self.assertNotIn("clearance_m",str(v))
        for stream in run.messages.values():
            stream.append(dict(stream[-1],sampled=82,received=84,value={}))
        self.assertEqual(v,run.view())
        run.messages["pose"].clear()
        self.assertIsNone(follow(run.view()))
        self.assertFalse(commands(run.view()))

    def test_menu_and_rank(self):
        self.run.advance((0,0,0),.02)
        v = self.run.view()
        checks,choices = decide(v,self.cfg,self.model)
        self.assertEqual(choices,decide(v,self.cfg,self.model,reversed(MENU))[1])
        self.assertEqual(set(choices),{"B1","B2","G","P"})
        self.assertEqual(set(decide(v,self.cfg,self.model,["straight"])[1].values()),{"straight"})
        self.assertFalse(decide(v,self.cfg,dict(self.model,radius=np.ones(2)))[1])
        v["vision"]["values"][-1]["axis"] = [-1.,0.,0.]
        self.assertFalse(commands(v))
        self.assertIsNone(follow(v))

    def test_split_and_bad_trace(self):
        self.assertEqual(len({r["seed"] for r in design(self.cfg)}),36)
        with self.assertRaises(ValueError):
            list(design(dict(self.cfg,training=True)))
        with self.assertRaises(ValueError):
            loads(np.zeros((399,16)))

    def test_failure_terminal(self):
        run = self.run
        run.advance((.0004,0.,0.))
        run.advance((0.,0.,.0015))
        step = run.step
        run.advance((0.,0.,0.))
        self.assertEqual(step,run.step)
        r = label(run,self.ep,0.)
        self.assertEqual(r["E"],0)
        self.assertLess(r["Y"],-1)
