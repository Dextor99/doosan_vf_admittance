import unittest
import numpy as np
from experiments.info_evidence import accuracy
from experiments.info_surface import coverage,choices
from experiments.info_offset import hidden
from experiments.info_geometry import sample
from experiments.route_b_fork import config
from experiments.info_slot import choice,room


class InfoTests(unittest.TestCase):
    def test_gap_and_backtrack(self):
        ep = config("endpoints")["surface"]
        for back in (False,True):
            x = np.r_[np.arange(6),np.arange(4,-1,-1) if back else [],np.arange(1 if back else 6,21)]*.0005
            tr = np.zeros((len(x),21))
            tr[:,16] = x
            tr[:,19:] = 1.
            tr[5:,12] = .3
            m = coverage(tr,ep,5)
            self.assertAlmostEqual(m["miss_mm"],2.5)
            self.assertAlmostEqual(m["back_mm"],2.5 if back else 0.)
            self.assertAlmostEqual(m["final_mm"],10 if back else 7.5)
            self.assertEqual(m["bound_s"] is None,back)
            self.assertIsNotNone(m["gap_s"])

    def test_tool_hidden(self):
        w = np.zeros((8,6))
        w[:,3] = 25e-6
        d = hidden(dict(wrench=w,tool_yaw=0))
        self.assertEqual(d["history"],"maintain")
        self.assertEqual(d["moment"],"plus")
        self.assertEqual(d["rounded"],"maintain")
        self.assertEqual(accuracy(np.zeros(3),1),.5)
        self.assertAlmostEqual(accuracy(np.array([2.]),1.),.841344746,places=7)

    def test_surface_visibility(self):
        wrist = dict(values=[dict(wrench=[0,0,-.36,0,0,0])]*8,relative_s=np.arange(-8,0)*.002)
        self.assertEqual(choices(dict(wrist=wrist))["trend"],"ease")
        wrist["relative_s"][-1] = 0
        with self.assertRaises(ValueError):
            choices(dict(wrist=wrist))

    def test_yaw(self):
        cfg = config("placement")
        self.assertEqual(choice(.036),"minus")
        self.assertEqual(choice(-.012),"maintain")
        self.assertAlmostEqual(room(cfg,[0,0],0),.00015)
        self.assertLess(room(cfg,[.000095,0],.018),0)

    def test_continuous_design(self):
        a = list(sample(937103))
        self.assertEqual(len(a),24)
        self.assertFalse({c["angles"] for c in a[:12]} & {c["angles"] for c in a[12:]})
