import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from assembly_lab.design import Design, ROOT
from assembly_lab.studies import prepare, execute
from assembly_lab.v7_contact import evaluate, hypotheses
from experiments.v70_sixd import verify


class NativeSixD(unittest.TestCase):
    def test_moment_shift_and_gating(self):
        # -20 mm height and -25 mm X arm, both signs of tangential load.
        for fx in (-1.,1.):
            w = np.tile([fx,0,1,0,.025-.020*fx,0],(5,1))
            np.testing.assert_array_equal(hypotheses(w,50)["六轴力矩"],[-4,0])
            for frames,height in ((w,40),(w[:2],50)):
                self.assertFalse(np.any(hypotheses(frames,height)["六轴力矩"]))

    def test_seat_requires_support_and_attitude(self):
        q = np.tile([0.,0.,.02,1.,0.,0.,0.],(601,1))
        f = np.ones(len(q))
        self.assertEqual(evaluate(q,f,300),"ok")
        f[150] = 0
        self.assertEqual(evaluate(q,f,300),"unsupported")
        f[150] = 1
        q[-1,3:5] = [np.cos(.02),np.sin(.02)]
        self.assertEqual(evaluate(q,f,300),"depth")

    def test_inter_sample_loss(self):
        from assembly_lab.v7_contact import support_min
        history = np.ones((30,17))
        history[-5,12] = 0
        self.assertEqual(support_min(history,20),1)
        self.assertEqual(support_min(history,2),0)
        history[-5,12] = 1
        history[-1,12] = 0
        self.assertEqual(support_min(history,2),1)

    def test_inner_polygon_is_not_an_ideal_circle(self):
        from assembly_lab.design import demo
        from experiments.v70_sixd_geometry import margins, sections
        q = np.array([[0.,0.,.02,1.,0.,0.,0.]])
        parts = sections(demo("d"))
        outer,inner = margins(q,parts)
        self.assertAlmostEqual(outer,3.,places=4)
        self.assertGreater(inner,2.94)
        self.assertLess(inner,2.97)
        q[0,0] = .0032
        self.assertLess(min(margins(q,parts)),0)

    def test_native_archive(self):
        with TemporaryDirectory(dir=ROOT/".tmp") as path:
            folder = prepare("sixd", Design([]),-1,store=Path(path))
            run = execute(folder)
            rows = verify(folder)
            self.assertEqual(len(set(r["prefix"] for r in rows)),1)
            self.assertEqual(rows[0]["reason"],"load")
            self.assertEqual(rows[2]["reason"],"ok")
            self.assertEqual(rows[2]["dx"],-4.)
            self.assertEqual(run.rows[2]["events"][1][0],run.extra["fork"]*.5)
            with np.load(folder/"trial_003.npz") as tr:
                self.assertEqual(tr["qpos"].shape[1],7)
                self.assertGreater(abs(tr["pitch_deg"]).max(),.01)
                self.assertEqual(tr["released"].sum(),300)
