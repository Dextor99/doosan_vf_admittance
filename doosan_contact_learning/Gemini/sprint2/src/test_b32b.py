"""B3.2b offline regression tests; no hardware or private files."""
import csv
import json
import unittest
import numpy as np

import b32b_v2 as v
import b32b_diagnostics as d
from b32b_session import spec, LOCK


class B32bTests(unittest.TestCase):
    def test_lock(self):
        actual = spec()
        saved = json.loads(LOCK.read_text())
        if not d.reg.HAS_CV2:
            actual["inherited"]["opencv"] = saved["inherited"]["opencv"]
        self.assertEqual(actual, saved)

    def test_regions(self):
        masks = d.regions()
        self.assertEqual(sum(masks[f"edge{i}"].sum() for i in range(1,7)), masks["outer"].sum())
        self.assertTrue(np.all(masks["hole"] ^ masks["outer"]))
        self.assertEqual(masks["chamfer"].sum(), 96)
        self.assertTrue(np.all(np.sum(d.CAD.sample_normals[masks["hole"]] *
                                      d.CAD.sample_points_mm[masks["hole"]],axis=1)>0))

    def test_cluster(self):
        y,x = np.indices((40,85))
        labels = np.zeros_like(x)
        labels[:,:38] = 1
        labels[:,44:82] = 2
        z = np.full_like(x,300.)
        def choose(scale):
            return v.clustered_mask(labels, labels>0, x*scale, y, z,300,300,3000)[1]
        self.assertEqual(choose(1),2)
        self.assertEqual(choose(1.25),1)

    def test_rejection(self):
        r = {name:dict(r075=.85, median=.35) for name in ("all","outer","chamfer","hole")}
        self.assertFalse(v.gate(r,.3))
        for gap in (None, .01, float("nan")):
            self.assertIn("ambiguous_yaw",v.gate(r,gap))
        r["chamfer"]["r075"] = .74
        self.assertIn("chamfer_support",v.gate(r,.2))

    def test_no_depth_no_pose(self):
        result = v.register(np.zeros((60,80,3)),np.zeros((60,80)))
        self.assertFalse(result["confidence_ok"])
        self.assertIsNone(result["pose"])
        self.assertTrue(result["reasons"])

    def test_circular_mean(self):
        points = np.array([[i,0,a] for i in range(3) for a in [179,-179]])
        result = v.evaluate_relative_motion_errors(points, np.zeros_like(points), np.repeat(np.arange(3),2))
        self.assertTrue(result["relative_consistency_only"])
        self.assertEqual(result["multi_frame_mean"]["n"],3)
        self.assertAlmostEqual(result["multi_frame_mean"]["yaw_deg"]["max"],0)

    def test_historical(self):
        with (d.PUBLIC/"history_regions.csv").open() as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len(rows), 240)
        for row in rows:
            self.assertLessEqual(float(row["r050"]),float(row["r075"]))
            self.assertLessEqual(float(row["r075"]),float(row["r100"]))
        b = [float(r["r075"]) for r in rows if r["sample"]=="B01" and r["region"]=="all"]
        self.assertLess(b[0],.4)
        self.assertGreater(b[1],.8)

    if d.reg.HAS_CV2:
        def test_ray_plane(self):
            from scipy.spatial.transform import Rotation
            pose = np.eye(4)
            pose[:3,:3] = Rotation.from_euler("xyz",[170,5,-38],degrees=True).as_matrix()
            pose[:3,3] = [23,-57,302]
            xy = d.CAD.sample_points_mm
            uv = d.reg.project_points_pinhole(xy @ pose[:3,:2].T + pose[:3,3],d.K,d.D)
            np.testing.assert_allclose(d.plane_points(uv,pose),xy,atol=1e-8)


if __name__ == "__main__":
    unittest.main()
