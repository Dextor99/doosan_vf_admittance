import unittest
from tempfile import TemporaryDirectory
from pathlib import Path

import numpy as np

from assembly_lab.design import Design, ROOT
from assembly_lab.studies import prepare, execute
from assembly_lab.v7_joint import inputs, disturbance
from policy.v70_joint import select, margins, continuous, compatible, LATERAL
from experiments.v70_joint_audit import audit


class JointTest(unittest.TestCase):
    def test_same_start_and_noise(self):
        for i in range(0,48,2):
            for a,b in zip(inputs(i),inputs(i+1)):
                np.testing.assert_array_equal(a,b)
        self.assertFalse(disturbance(0).any())
        self.assertTrue(disturbance(1).any())
        np.testing.assert_array_equal(disturbance(1),disturbance(1))

    def test_empty_and_uninformative(self):
        camera = np.array([15.,0,5])
        self.assertEqual(len(compatible(camera,None)[1]),16)
        w = np.tile([0,0,1,0,.025,0.],(6,1))
        j,data = select(camera,w,[50,50])
        self.assertFalse(len(data["keep"]))
        self.assertIsNone(j["V7"])
        self.assertIsNone(continuous(data["states"][data["keep"]],5))

    def test_geometry_and_common_order(self):
        self.assertEqual(len(LATERAL),217)
        self.assertLessEqual(np.linalg.norm(LATERAL,axis=1).max(),4+1e-9)
        states = np.array([[5,0,5.],[5.,.1,4.]])
        action = continuous(states,5)
        self.assertGreater(margins(states,action[None]).min(),.1)
        self.assertIsNone(continuous(np.array([[9.,0,5]]),5))
        camera = np.array([6.,0.,5.])
        w = np.tile([0,0,1,0,.025,0.],(6,1))
        choices,d = select(camera,w,[50,50])
        self.assertEqual(choices["B4-A"],choices["B5-N"])
        self.assertEqual(choices["B4-A"],choices["V7"])
        empty,d = select(np.array([5.,0.,5.]),w,[50,50])
        self.assertEqual(len(d["keep"]),0)
        self.assertIsNone(empty["V7"])

    def test_native_replay_and_lp(self):
        with TemporaryDirectory(dir=ROOT/".tmp") as tmp:
            paths = []
            for mode in ("原四法","补充对照"):
                folder = prepare("joint",Design([]),-1,dict(parent="9",mode=mode),store=Path(tmp))
                execute(folder)
                paths.append(folder)
            first = audit(9,paths[0])
            second = audit(9,paths[1],paths[0])
            self.assertEqual(first[2]["reason"],"no_candidate")
            self.assertGreater(first[2]["lp_lo"],.1)
            self.assertGreaterEqual(second[1]["worst"],.1)
            self.assertTrue(second[1]["checked"])
