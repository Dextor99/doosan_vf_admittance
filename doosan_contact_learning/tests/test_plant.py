import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import mujoco
import numpy as np

from contact_sim.plant import free_model_xml, tracking_samples
from experiments import approach, records


def simulate(cfg):
    model = mujoco.MjModel.from_xml_string(free_model_xml(cfg))
    return list(tracking_samples(model, cfg))


class PlantTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(approach.DEFAULT_CONFIG.read_text())

    def test_free_model_has_only_three_undamped_slides_and_servos(self):
        model = mujoco.MjModel.from_xml_string(free_model_xml(self.cfg))
        self.assertEqual((model.ngeom, model.nq, model.nu), (1, 3, 3))
        np.testing.assert_array_equal(model.opt.gravity, 0)
        np.testing.assert_array_equal(model.dof_damping, 0)
        self.assertAlmostEqual(model.body("peg").mass[0], 0.1)

    def test_reference_hold_and_physics_clock(self):
        rows = simulate(self.cfg)
        self.assertEqual(len(rows), 2201)
        self.assertEqual([r["step"] for r in rows if r["command_update"]],
                         list(range(0, 2200, 20)))
        for i, row in enumerate(rows):
            self.assertAlmostEqual(row["time_s"], i * 0.001)
            self.assertEqual(row["cmd_z_m"], rows[min(i // 20 * 20, 2180)]["cmd_z_m"])
            self.assertEqual(row["contacts"], 0)
            self.assertEqual(row["constraint_norm_n"], 0)
            self.assertEqual(row["x_m"], 0)
            self.assertEqual(row["y_m"], 0)
        self.assertAlmostEqual(rows[1000]["cmd_z_m"], 0.016)
        self.assertAlmostEqual(rows[1000]["ref_vz_m_s"], -0.006)
        self.assertEqual(rows[2000]["ref_vz_m_s"], 0)
        self.assertAlmostEqual(rows[2000]["cmd_z_m"], 0.012)
        self.assertGreater(rows[2000]["error_m"], rows[-1]["error_m"])
        self.assertLess(rows[-1]["error_m"], 1e-6)
        self.assertLess(abs(rows[-1]["vz_m_s"]), 1e-5)

    def test_first_nonzero_command_is_integrated_not_teleported(self):
        rows = simulate(self.cfg)
        before, after = rows[20:22]
        self.assertEqual(before["z_m"], 0.020)
        self.assertEqual(before["vz_m_s"], 0)
        force = 160 * (before["cmd_z_m"] - before["z_m"])
        self.assertLess(force, 0)
        self.assertAlmostEqual(before["servo_z_n"], force, delta=1e-13)
        self.assertAlmostEqual(after["vz_m_s"], force / 0.1 * 0.001, delta=1e-13)
        self.assertGreater(after["z_m"], before["cmd_z_m"])
        self.assertLess(after["z_m"], before["z_m"])
        for r in rows:
            expected = 160 * r["error_z_m"] - 8 * r["vz_m_s"]
            self.assertAlmostEqual(r["servo_z_n"], expected, delta=1e-13)

    def test_stationary_endpoint_does_not_drift(self):
        cfg = dict(self.cfg, target_center_world_m=self.cfg["initial_center_world_m"])
        rows = simulate(cfg)
        self.assertLess(max(r["error_m"] for r in rows), 1e-14)
        self.assertLess(max(abs(r["vz_m_s"]) for r in rows), 1e-14)

    def test_half_step_converges_to_critical_damping_solution(self):
        # Exact state transition for a constant position command over each 20 ms.
        errors = []
        for dt in (0.001, 0.0005):
            cfg = dict(self.cfg, physics_dt_s=dt, target_center_world_m=[0.002, -0.001, 0.012])
            rows = simulate(cfg)
            interval = round(0.020 / dt)
            x = np.array(cfg["initial_center_world_m"])
            v = np.zeros(3)
            decay = np.exp(-40 * 0.020)
            worst = 0
            for i in range(0, len(rows) - 1, interval):
                cmd = np.array([rows[i][f"cmd_{a}_m"] for a in "xyz"])
                b = v + 40 * (x - cmd)
                x = cmd + ((x - cmd) + b * 0.020) * decay
                v = (v - 40 * b * 0.020) * decay
                actual = [rows[i + interval][f"{a}_m"] for a in "xyz"]
                worst = max(worst, np.linalg.norm(actual - x))
            errors.append(worst)
        self.assertLess(errors[0], 1e-5)
        self.assertLess(errors[1], 0.6 * errors[0])

    def test_reject_invalid_settings(self):
        for key, value in [("mass_kg", 0), ("kd_ns_m", -1), ("kp_n_m", float("nan")),
                           ("physics_dt_s", 0.003), ("target_center_world_m", [1, 2]),
                           ("fixture_id", "straight_bore_v1")]:
            with self.subTest(key=key), self.assertRaises(ValueError):
                approach.validate_config({**self.cfg, key: value})

    def test_recorded_run(self):
        with TemporaryDirectory(dir=records.ROOT) as tmp, patch.object(records, "OUTPUTS", Path(tmp)):
            out = approach.run()
            summary = json.loads((out / "summary.json").read_text())
            manifest = json.loads((out / "manifest.json").read_text())
            self.assertEqual(manifest["status"], "completed")
            self.assertIn("figures/tracking.png", manifest["artifact_sha256"])
            with (out / "samples.csv").open() as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 2201)
            self.assertEqual(summary["steps"], 2200)
            self.assertEqual(summary["command_updates"], 110)
            self.assertGreater(summary["peak_error_m"], 0)
            self.assertEqual(summary["peak_error_m"], max(float(r["error_m"]) for r in rows))
            self.assertEqual(summary["peak_constraint_n"], 0)
