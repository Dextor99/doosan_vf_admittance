import json
import unittest
import numpy as np
from experiments.peg_response import CFG, World, Outer, update, metrics, frozen, design, settings


class ResponseTests(unittest.TestCase):
    def setUp(self):
        cfg = json.loads(CFG.read_bytes())
        self.case = next(design(cfg,'numeric'))
        self.cfg = settings(cfg,self.case)

    def test_frozen_identity(self):
        tr,_ = World(self.cfg,self.case).run('moment4')
        np.testing.assert_array_equal(frozen(World(self.cfg,self.case),tr),tr)

    def test_clock(self):
        tr,_ = World(self.cfg,self.case).run('moment')
        half = frozen(World(dict(self.cfg,dt_ms=.5),self.case),tr)
        np.testing.assert_allclose(half[1::2,3:6],tr[:,3:6],atol=1e-10)
        with self.assertRaises(ValueError):
            tr[500,3] += 1
            frozen(World(self.cfg,self.case),tr)

    def test_saturation_and_decay(self):
        x = np.zeros(2)
        for _ in range(30):
            y = update(x,np.array([3.,4.]),'variable')
            self.assertLessEqual(np.linalg.norm(y-x),.100001)
            x = y
        np.testing.assert_allclose(x,[1.2,1.6])
        np.testing.assert_allclose(update(x,np.zeros(2),'variable'),x*np.exp(-.005))

    def test_outer_prefix_and_reset(self):
        w = Outer(self.cfg,self.case)
        a,_ = w.run_loop('moment','off')
        b,_ = w.run_loop('moment','50')
        c,_ = w.run_loop('moment','off')
        np.testing.assert_array_equal(a,c)
        n = np.flatnonzero(a[:,18]==5)[0]
        np.testing.assert_array_equal(a[:n],b[:n])
        self.assertTrue(np.any(a[n:,3:5]!=b[n:len(a),3:5]))

    def test_peak_window(self):
        tr = np.zeros((20,22))
        tr[7,6:8] = 3,4
        self.assertEqual(metrics(tr,.5),dict(peak=5,peak_ms=3.5,phase=0,mean5=.5,contact_ms=3.5))
