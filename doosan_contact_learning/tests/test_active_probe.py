import unittest
import numpy as np
from experiments.active_probe import motion, FORK, DECIDE, RELEASE, metrics, config
from experiments.probe_review import policies, visible, summarize


class ActiveProbeTests(unittest.TestCase):
    def test_equal_budget(self):
        initial = np.array([1e-6,2e-6,-15e-6,.002])
        for path in ("wait","probe"):
            segments = motion(initial,path)
            self.assertEqual(sum(n for _,n in segments),DECIDE-FORK)
            self.assertEqual(segments[-1][0][3],.002)
        self.assertEqual(RELEASE+480,3700)
        np.testing.assert_array_equal(motion(initial,"wait")[0][0],initial)
        np.testing.assert_array_equal(motion(initial,"probe")[-1][0],[40e-6,0,-15e-6,.002])

    def test_nested_decisions(self):
        first = dict.fromkeys(("shifted","tool_error","fy","plus","minus"),np.array([0,0,1,2]))
        later = dict(shifted=np.array([2,0,2,1]))
        p = policies(first,dict(shifted=np.zeros(4,int)),later)
        np.testing.assert_array_equal(p["active"],[5,4,1,2])
        np.testing.assert_array_equal(p["blind"],[4,4,1,2])
        np.testing.assert_array_equal(p["delayed"],[1,1,1,2])
        np.testing.assert_array_equal(p["always_probe"],[5,4,5,4])
        np.testing.assert_array_equal(p["fixed"],p["blind"]%3)

    def test_no_future(self):
        t = np.zeros((DECIDE+2,38))
        def observe(at):
            return visible(t,[2,4,1,1,15,0],8,1,2,fork=at)
        before,after = observe(FORK),observe(DECIDE)
        t[DECIDE-7:,32:] = 1
        t[DECIDE-3:,:32] = 1
        for x,y in zip(after,observe(DECIDE)):
            np.testing.assert_array_equal(x,y)
        t[FORK:DECIDE-7,35] = .001
        self.assertFalse(np.array_equal(after[0],observe(DECIDE)[0]))
        for x,y in zip(before,observe(FORK)):
            np.testing.assert_array_equal(x,y)

    def test_late_drive(self):
        t = np.zeros((RELEASE+481,38))
        t[RELEASE:,19] = 1
        t[-1,10] = .1
        with self.assertRaisesRegex(ValueError,"late drive"):
            metrics(t,config("placement"),config("endpoints")["placement"])

    def test_matched_bootstrap(self):
        rows = []
        for method in ("fixed","active"):
            for sign in (-1,1):
                row = dict.fromkeys(("probe","gain","loss","changed","overload","violation",
                                     "sense_bad","contact","peak_n","peak_nm","impulse_ns","sense_ns"),0)
                rows.append(dict(row,method=method,sign=sign,profile="p",block=0,family="f",
                                 rate=float(method=="active" and sign==1)))
        _,contrast = summarize(rows,dict(seed=10,blocks=1,families=["f"],profiles=["p"]))
        self.assertEqual([contrast[0][k] for k in ("delta","lo","hi")],[.5]*3)
