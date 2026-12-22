import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from experiments.tilt import CONFIG, simulate, compare, model_for


class TiltTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CONFIG.read_bytes())

    def test_fixed_only(self):
        for angle in self.cfg["angles_deg"]:
            model,_ = model_for(self.cfg,angle,.00025,32,"face",.02)
            self.assertEqual((model.nq,model.nv,model.nu),(3,3,0))
        with self.assertRaises(ValueError):
            model_for(self.cfg,5,.00025,32,"face",.02)

    def test_fixed_pair_and_mirror(self):
        with tempfile.TemporaryDirectory() as directory:
            def one(i,angle,load):
                return simulate((self.cfg,Path(directory),i,angle,load,.00025,32,"face",.02))
            records = [one(i,angle,.04) for i,angle in enumerate((-2,0,2))]
            pair = compare(records,self.cfg)[0]
            self.assertTrue(pair["matched"])
            self.assertGreater(pair["delta_arm_m"],.009)
            self.assertAlmostEqual(pair["delta_center_arm_m"],pair["delta_arm_m"],places=12)
            mirror = one(3,2,-.04)
            self.assertAlmostEqual(mirror["my_nm"],-records[0]["my_nm"],delta=1e-8)
            self.assertTrue(all(r["replay"] for r in records))
            for broken in (records[:-1],records*2):
                with self.assertRaises(ValueError):
                    compare(broken,self.cfg)
            records[0]["fx_n"] += .01
            self.assertFalse(compare(records,self.cfg)[0]["matched"])

    def test_lever_identity(self):
        with tempfile.TemporaryDirectory() as directory:
            row = simulate((self.cfg,Path(directory),0,2,.02,.000125,64,"seam",.004))
            with np.load(Path(directory)/row["trace"]) as archive:
                t = archive["trace"]
            lever = .012*np.array([np.sin(np.radians(2)),0.,np.cos(np.radians(2))])
            np.testing.assert_allclose(t[:,7:10]+np.cross(lever,t[:,4:7]),t[:,10:13],atol=1e-14)
            self.assertLess(t[:,14].max(),55e-6)
