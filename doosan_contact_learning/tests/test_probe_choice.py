import unittest
import json
import numpy as np
from experiments.choice_review import CFG, design, policies, signals, FORK, DECIDE
from experiments.active_probe import metrics, config, motion


class ChoiceTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CFG.read_bytes())

    def test_crossed_design(self):
        cases = list(design(self.cfg))
        self.assertEqual(len(cases),48)
        for b in range(12):
            rows = [c for c in cases if c["block"]==b]
            self.assertEqual(len({r["x"] for r in rows}),1)
            self.assertEqual(len({(r["slot_error"],r["sign"]) for r in rows}),4)

    def test_timing(self):
        traces = [np.zeros((k,38)) for k in (FORK,DECIDE,DECIDE)]
        a = signals(traces,1,self.cfg,"combined")
        for t in traces:
            t[:,0:20] = 12
            t[-23:,32:] = 1
        b = signals(traces,1,self.cfg,"combined")
        np.testing.assert_array_equal(a,b)

    def test_trigger_bias(self):
        v = np.array([25.,-25.])
        p = policies(18e-6,v,"hidden",v,v,v,v-30,np.zeros(2))
        np.testing.assert_array_equal(p["post_only"],[1,2])
        np.testing.assert_array_equal(p["calibrated"],[8,8])
        np.testing.assert_array_equal(p["fusion"],p["calibrated"])
        np.testing.assert_array_equal(p["vision"],[1,1])

    def test_first_violation(self):
        t = np.zeros((FORK+2400+481,38))
        t[:,2] = .001
        t[FORK+2400:,19] = 1
        t[5:8,12] = 1.
        r = metrics(t,config("placement"),config("endpoints")["placement"],decision=FORK,extra=True)
        self.assertEqual(r["first_bad"],5)
        self.assertEqual(r["until_ns"],.00025)
        self.assertEqual(r["time_ms"],865)

    def test_probe_extent(self):
        t = np.zeros(4)
        self.assertEqual(motion(t,"probe")[-1][0][0],40e-6)
        self.assertEqual(motion(t,"probe",probe_x=28e-6)[-1][0][0],28e-6)
