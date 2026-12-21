import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

from contact_sim.fixture import StraightBore
from contact_sim.plant import bore_model_xml, tracking_samples
from experiments import approach, records
from viewer.replay import Replay


class CoaxialTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(approach.BORE_CONFIG.read_text())

    def test_geometry_matches_t07_and_servo_has_t06_mass(self):
        m = mj.MjModel.from_xml_string(bore_model_xml(self.cfg))
        ref = mj.MjModel.from_xml_string(StraightBore().xml())
        self.assertEqual((m.nq, m.nu, m.ngeom), (3, 3, 33))
        for attr in ("geom_pos", "geom_size", "geom_quat", "geom_contype", "geom_conaffinity"):
            np.testing.assert_array_equal(getattr(m, attr), getattr(ref, attr))
        self.assertAlmostEqual(m.body("peg").mass[0], self.cfg["mass_kg"])

    def test_off_axis_positive_control(self):
        for key in ("initial_center_world_m", "target_center_world_m"):
            self.cfg[key][0] = .0006
        with self.assertRaises(ValueError):
            approach.validate_config(self.cfg, bore=True)
        model = mj.MjModel.from_xml_string(bore_model_xml(self.cfg))
        first = next(r for r in tracking_samples(model, self.cfg) if r["contacts"])
        self.assertGreater(first["constraint_norm_n"], 0)
        self.assertGreaterEqual(first["depth_m"], 0)

    def test_paired_archive(self):
        with TemporaryDirectory(dir=records.ROOT) as tmp, patch.object(records, "OUTPUTS", Path(tmp)):
            out = approach.run_pair()
            summary = json.loads((out / "summary.json").read_text())
            self.assertEqual(summary["samples"], 2201)
            self.assertEqual(summary["contact_samples"], 0)
            self.assertEqual(summary["peak_constraint_n"], 0)
            self.assertEqual(summary["peak_depth_gap_m"], 0)
            self.assertAlmostEqual(summary["final_depth_m"], .005, delta=1e-6)
            replay = Replay.load(out)
            self.assertTrue(replay.bore)
            np.testing.assert_array_equal(replay.positions, Replay.load().positions)
            np.testing.assert_array_equal(replay.free_z, replay.positions[:, 2])
