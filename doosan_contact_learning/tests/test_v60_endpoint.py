import unittest
from unittest.mock import patch
import numpy as np
from experiments import yaw_sequence as old
from experiments.independent_endpoint import nominal_d


def fixture(n):
    a = np.zeros((n, 5))
    a[:, 2] = -10
    a[-150:, 4] = 1
    return a


def old_tick(n, force=0):
    w = old.World.__new__(old.World)
    w.i, w.stop = min(n, old.LIMIT)-1, ""
    w.tr = np.zeros((old.LIMIT, 19))
    w.m = w.spec = None
    w.d = unittest.mock.Mock(qfrc_applied=np.zeros(3))
    w.ctl = dict(max_n=1, max_nm=1)
    with patch.object(old, "yaw_step", return_value=(np.zeros(4), np.array([force]+[0]*5), 0)):
        w.step(np.zeros(4))
    return w.stop


class Endpoint(unittest.TestCase):
    def test_deadline(self):
        for correction in (0, 200):
            for tau in (169, 170, 171):
                n = 3430 + correction + tau
                self.assertEqual(old_tick(n), "timeout" if n >= 3800 else "")
                self.assertEqual(nominal_d(fixture(n), n-300, 3800),
                                 "timeout" if n > 3800 else "ok")

    def test_priority(self):
        self.assertEqual(old_tick(3800, 2), "load")
        self.assertEqual(nominal_d(fixture(3800), 3500, 3800, stop="load"), "load")

    def test_windows(self):
        a = fixture(301)
        self.assertEqual(nominal_d(a[:-1], 1, 301), "unreleased")
        self.assertEqual(nominal_d(a, 1, 301, fresh=False), "unknown")
        self.assertEqual(nominal_d(a, 1, 301, available_ms=302), "timeout")
        self.assertEqual(nominal_d(a, 1, 301, available_ms=300), "unknown")
        for i, j, val, reason in [(0,0,2.1,"geometry"), (150,2,-8,"unseated"),
                                 (151,2,-8,"unstable"), (150,4,1,"early_release"),
                                 (300,4,np.nan,"unknown")]:
            b = a.copy()
            b[i,j] = val
            self.assertEqual(nominal_d(b, 1, 301), reason)
        a[:,4] = 0
        self.assertEqual(nominal_d(a, 1, 301), "unreleased")
