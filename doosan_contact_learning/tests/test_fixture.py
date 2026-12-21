import hashlib
import json
import math
import unittest

import mujoco as mj

from contact_sim.fixture import StraightBore
from contact_sim.geometry import check_geometry, contacts
from experiments.fixture_scan import DEFAULT_CONFIG, variants, sweeps


class FixtureTests(unittest.TestCase):
    def test_original_xml_and_49_poses(self):
        original = StraightBore().xml()
        self.assertEqual(hashlib.sha256(original.encode()).hexdigest(),
                         "cbfc69ef00e0ff67571e7dff2645e23a33697c8f12e6eb04dd8b92fccdd5f9d9")
        rows = check_geometry(mj.MjModel.from_xml_string(original))
        self.assertEqual(len(rows), 49)
        self.assertTrue(all(r["passed"] for r in rows))

    def test_changed_dimensions(self):
        spec = StraightBore(peg_radius_m=.004, bore_radius_m=.0047, peg_length_m=.018,
                            plate_thickness_m=.008, wall_m=.003, segments=48)
        self.assertAlmostEqual(spec.clearance_m, .0007)
        self.assertAlmostEqual(spec.center_z(.003), .010)
        m = mj.MjModel.from_xml_string(spec.xml())
        self.assertEqual(m.ngeom, 49)
        self.assertAlmostEqual(m.geom("wall_0").size[2], .004)
        for scale in (.8, 1.2):
            offset = scale*spec.clearance_m/math.sqrt(2)
            self.assertEqual(contacts(m, offset, -offset, spec.center_z(.003)) > 0, scale > 1)

    def test_reject_invalid_inputs(self):
        for bad in (dict(segments=True), dict(segments=2), dict(segments=32.5),
                    dict(wall_m=0), dict(plate_thickness_m=-.1), dict(rotation_rad=math.inf),
                    dict(peg_radius_m=.0055), dict(bore_radius_m=.004),
                    dict(peg_length_m=math.nan), dict(peg_radius_m=True)):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                StraightBore(**bad)
        cfg = json.loads(DEFAULT_CONFIG.read_text())
        for bad in (dict(units=dict(cfg["units"], length="mm")), dict(segment_counts=[]),
                    dict(depth_step_m=0), dict(depth_step_m=1), dict(segment_counts=[32, 32])):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                variants(dict(cfg, **bad))

    def test_face_and_seam_sweeps(self):
        cfg = json.loads(DEFAULT_CONFIG.read_text())
        specs = variants(cfg)
        self.assertEqual(len(specs), 4)
        for name, spec in specs.items():
            with self.subTest(name=name):
                model = mj.MjModel.from_xml_string(spec.xml())
                rows = [r for r, _ in sweeps(model, spec, cfg["depth_step_m"])]
                self.assertEqual(len(rows), 1325)
                self.assertEqual(sum(r["passed"] is None for r in rows), 16)
                self.assertFalse(any(r["passed"] is False for r in rows))
                self.assertFalse(any(r["contacts"] for r in rows if r["offset_ratio"] < 1))
                first = [r for r in rows if r["first_hit"]]
                self.assertEqual(len(first), 16)
                self.assertEqual(len({r["direction_rad"] for r in first}), 8)
                for r in first:
                    self.assertAlmostEqual(math.hypot(r["x_m"], r["y_m"]),
                                           r["offset_ratio"]*spec.clearance_m)
                    self.assertTrue(0 <= r["depth_m"] <= cfg["depth_step_m"])
                    self.assertTrue(r["wall_ids"])
                for i in range(-20, 21):
                    self.assertEqual(contacts(model, 0, 0, i/1000), 0)


class ChamferTests(unittest.TestCase):
    def test_dimensions_and_common_sector_edges(self):
        from contact_sim.fixture import ChamferBore

        for kwargs in (dict(axial_m=0), dict(radial_m=-1), dict(axial_m=.01),
                       dict(radial_m=.002), dict(radial_m=math.nan)):
            with self.assertRaises(ValueError):
                ChamferBore(**kwargs)
        for n in (32, 64):
            spec = ChamferBore(segments=n)
            v = spec.vertices()
            self.assertAlmostEqual(v[2][0], .0055)
            self.assertAlmostEqual(v[2][2], .004)
            self.assertAlmostEqual(v[4][0], .0065)
            self.assertAlmostEqual(v[4][2], .005)
            a = 2*math.pi/n
            for (x,y,z), (u,vv,w) in zip(v[::2], v[1::2]):
                self.assertAlmostEqual(x*math.cos(a)-y*math.sin(a), u)
                self.assertAlmostEqual(x*math.sin(a)+y*math.cos(a), vv)
                self.assertEqual(z, w)

    def test_clear_entry_first_hit_and_throat(self):
        from experiments import chamfer_scan as scan

        cfg = json.loads(scan.DEFAULT_CONFIG.read_text())
        for name, spec in scan.fixtures(cfg).items():
            with self.subTest(name=name):
                model = mj.MjModel.from_xml_string(spec.xml())
                self.assertEqual(model.nmesh, 1)
                self.assertEqual(model.ngeom, spec.segments+1)
                rows = [r for r,_ in scan.probe_rows(spec, model, cfg["depth_step_m"])]
                self.assertFalse(any(r["passed"] is False for r in rows))
                self.assertFalse(any(r["contacts"] for r in rows if r["depth_m"] <= 0 or r["offset_ratio"] < 1))
                for ratio, expected in ((1.2, .00090), (2., .00050)):
                    first = [r for r in rows if r["first_hit"] and r["offset_ratio"] == ratio]
                    self.assertEqual(len(first), 8)
                    for r in first:
                        self.assertAlmostEqual(r["depth_m"], expected, delta=.0000101)
                        self.assertTrue(r["wall_ids"])
                    self.assertTrue(all(r["contacts"] for r in rows
                                        if r["offset_ratio"] == ratio and r["depth_m"] >= .001))

    def test_continuous_approach_detects_chamfer_before_throat(self):
        from experiments import chamfer_scan as scan

        cfg = json.loads(scan.DEFAULT_CONFIG.read_text())
        motion = cfg["motion"]
        for key in ("initial_center_world_m", "target_center_world_m"):
            motion[key][0] = .0006
        model = mj.MjModel.from_xml_string(scan.bore_model_xml(motion, scan.ChamferBore()))
        rows = scan.tracking_samples(model, motion, contact_details=True)
        first = next(r for r in rows if r["contacts"])
        self.assertTrue(.0009 <= first["depth_m"] < .00091)
        self.assertLess(first["constraint_x_n"], 0)
        self.assertGreater(first["constraint_z_n"], 0)
        self.assertGreater(first["penetration_m"], 0)
        self.assertTrue(first["geom_pairs"])
