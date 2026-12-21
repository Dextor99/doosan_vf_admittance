import json
import unittest

import numpy as np

from experiments.sensitivity import CONFIG, settings, compare, metrics, simulate


class SensitivityTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CONFIG.read_text())

    def test_config_and_grid(self):
        self.assertEqual(len(settings(self.cfg)), 40)
        for invalid in (dict(steps_s=[.001,.003]), dict(segments=[32,32]),
                        dict(tolerances=[0,1e-6]), dict(offset_m=.0004),
                        dict(offset_m=.002), dict(steps_s=[.001,True])):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                settings(dict(self.cfg, **invalid))

    def test_impulse_excludes_terminal_solve(self):
        rows = [dict(contacts=1, constraint_x_n=-3, constraint_y_n=0, constraint_z_n=4,
                     time_s=i*.001, depth_m=.001, penetration_m=.00001, constraint_norm_n=5,
                     geom_pairs="32/0") for i in range(3)]
        rows[-1].update(constraint_z_n=40, constraint_x_n=0, constraint_norm_n=40)
        result = metrics(rows, "+x", .001)
        self.assertAlmostEqual(result["axial_impulse_ns"], .008)
        self.assertAlmostEqual(result["inward_impulse_ns"], .006)
        self.assertAlmostEqual(result["force_norm_integral_ns"], .01)
        self.assertEqual(result["peak_n"], 40)
        self.assertEqual(result["steps"], 2)

    def test_matching_and_thresholds(self):
        grid = [(dt,n,"face",1e-12) for dt in (.001,.0005) for n in (32,64)]
        rows = [dict(case="+x",dt_s=dt,segments=n,orientation=o,ccd_tolerance=t,
                     peak_n=1.1 if dt==.001 else 1., final_depth_m=n*1e-5,
                     first_s=1.,first_depth_m=.001,max_penetration_m=0,
                     axial_impulse_ns=.01,inward_impulse_ns=.001,lateral_abs_impulse_ns=.001,
                     stop="duration") for dt,n,o,t in grid]
        pairs = compare(rows, grid)
        self.assertEqual(len(pairs),4)
        for pair in pairs:
            self.assertEqual(pair["peak_flag"],pair["factor"]=="dt_s")
            self.assertEqual(pair["depth_flag"],pair["factor"]=="segments")

    def test_t12_alignment(self):
        for case in ("+x", "-x"):
            result = simulate((self.cfg,(.001,32,"face",1e-12),case))
            self.assertEqual(result["steps"],2200)
            self.assertAlmostEqual(result["first_s"],1.043)
            self.assertAlmostEqual(result["peak_n"],.15269,delta=.0001)
            self.assertAlmostEqual(result["axial_impulse_ns"],.029364,delta=1e-5)
            self.assertGreater(result["inward_impulse_ns"],0)
            self.assertEqual(result["outward_samples"],0)
            self.assertTrue(np.isfinite(result["max_penetration_m"]))
