from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from assembly_lab.design import ROOT, Design
from assembly_lab.studies import prepare, execute
from assembly_lab.v7_height import scene, inputs, clearance, guarded
from experiments.v70_height_audit import verify


class HeightTests(unittest.TestCase):
    def test_pose_and_post_clearance(self):
        for i in range(32):
            xy,camera,err,outer = inputs(i)
            radius = np.linalg.norm(camera[:2]-xy)
            self.assertTrue(3<=radius<=5 if outer else .5<=radius<=3)
            for h in (20,30,40):
                d = scene(i,h)
                self.assertEqual(d.parts[2].pos[2]+d.parts[2].size[1]/2,h)
                self.assertEqual(d.parts[3].pos[2]-20-h,45-h)
                self.assertAlmostEqual(d.parts[3].angles[2],camera[2]+err)
        with self.assertRaises(ValueError):
            scene(0,40,"H20 分段")
        path = scene(16,20,"H20 分段").parts[3].trajectory
        self.assertAlmostEqual(sum(r[0] for r in path),1.35)
        self.assertAlmostEqual(sum(r[3] for r in path),-45.25)

    def test_corner_gate_uses_only_loaded_frames(self):
        poses = np.tile([41.1,1.,0.,0.,0.],(6,1))
        choices = {"按柱高辨向":12,"B4-A":7}
        w = np.zeros((6,6))
        w[1:4,2] = 1
        self.assertAlmostEqual(clearance(poses),1.1)
        poses[-1,0] = 38
        self.assertEqual(guarded(choices,{"stable":True},w,poses)[0],12)
        poses[1,1:] = np.roll(Rotation.from_euler("x",.5,degrees=True).as_quat(),1)
        self.assertEqual(guarded(choices,{"stable":True},w,poses)[0],7)
        self.assertEqual(guarded(choices,{"stable":False},w,poses)[0],12)

    def test_five_method_summary(self):
        from contextlib import redirect_stdout
        from io import StringIO
        from unittest.mock import patch
        from experiments import v70_height_audit as audit
        with TemporaryDirectory(dir=ROOT/".tmp") as tmp:
            folder = Path(tmp)
            (folder/"folders.txt").write_text("".join(f"record{k}\n" for k in range(48)))
            fake = [dict(parent=16,height=20,outer=0,method=method,common="",
                         contact="post",reason="ok",verified=True,direction="toward")
                    for method in (*audit.METHODS,"槽口检查")]
            out = StringIO()
            with patch.object(audit,"load_report",return_value={"extra":{"parent":16}}), \
                 patch.object(audit,"verify",return_value=fake), redirect_stdout(out):
                audit.main(folder)
            self.assertIn("vs direct 槽口检查",out.getvalue())

    def test_probe_stop_is_shared(self):
        with TemporaryDirectory(dir=ROOT/".tmp") as tmp:
            folder = prepare("height",Design([]),-1,dict(parent="2"),store=Path(tmp))
            execute(folder)
            rows = verify(folder,2,20)
            self.assertEqual([r["common"] for r in rows],["load"]*4)
            self.assertEqual(len({r["prefix"] for r in rows}),1)

    def test_lateral_gate_rejects_high_side_load(self):
        from assembly_lab.v7_contact import lateral_excess
        w = np.tile([.05,.04,1.], (10,1))
        self.assertLess(lateral_excess(w,.18),.2)
        w[:,0] = 2.
        self.assertGreater(lateral_excess(w,.18),.2)

    def test_level_replay(self):
        with TemporaryDirectory(dir=ROOT/".tmp") as tmp:
            folder = prepare("height",Design([]),-1,
                             dict(parent="16",height="30",tilt="参考调平",lateral="启用"),store=Path(tmp))
            execute(folder)
            rows = verify(folder,16,30)
            self.assertEqual(len(rows),5)
            self.assertTrue(rows[-1]["verified"])
            with np.load(folder/"trial_005.npz") as t:
                self.assertGreater(np.hypot(t["roll_deg"][0],t["pitch_deg"][0]),.1)
                self.assertLess(np.hypot(t["roll_deg"][-1],t["pitch_deg"][-1]),.01)
