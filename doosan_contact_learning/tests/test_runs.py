import csv
from contextlib import redirect_stderr
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from experiments import peg_debug, records


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


class RunTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory(dir=records.ROOT)
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.config = self.root / "test.json"
        self.config.write_bytes(peg_debug.DEFAULT_CONFIG.read_bytes())
        output = patch.object(records, "OUTPUTS", self.root / "outputs")
        output.start()
        self.addCleanup(output.stop)

    def test_replay_from_snapshot_is_independent(self):
        first = peg_debug.run(self.config)
        before = {p.name: p.read_bytes() for p in first.iterdir() if p.is_file()}
        self.config.write_text("{}", encoding="utf-8")
        second = peg_debug.run(first / "config.json")
        self.assertNotEqual(first, second)
        self.assertEqual(before, {p.name: p.read_bytes() for p in first.iterdir() if p.is_file()})
        for name in ("config.json", "model.xml", "samples.csv", "summary.json"):
            self.assertEqual(before[name], (second / name).read_bytes())
        for out in (first, second):
            meta = read_json(out / "manifest.json")
            self.assertEqual(meta["status"], "completed")
            self.assertEqual(meta["parameters"]["seed"], 37)
            self.assertIn("contact_sim/geometry.py", meta["source_sha256"])
            self.assertIn("mujoco", meta["dependencies"])
            self.assertTrue((out / "figures").is_dir())
            self.assertTrue((out / "notes.md").exists())
            with (out / "samples.csv").open() as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 9)
            self.assertAlmostEqual(float(rows[0]["depth_m"]), -0.003)
            self.assertAlmostEqual(float(rows[-1]["depth_m"]), 0.005)
            self.assertTrue(all(int(r["contacts"]) == 0 for r in rows))

    def test_invalid_units_recorded_before_model_creation(self):
        cfg = read_json(self.config)
        cfg["units"]["length"] = "mm"
        self.config.write_text(json.dumps(cfg))
        stderr = StringIO()
        with redirect_stderr(stderr), self.assertRaisesRegex(ValueError, "length"):
            peg_debug.run(self.config)
        out, = records.OUTPUTS.glob("peg_debug/*")
        self.assertIn(str(out), stderr.getvalue())
        self.assertEqual(read_json(out / "config.json"), cfg)
        meta = read_json(out / "manifest.json")
        self.assertEqual(meta["status"], "failed")
        self.assertIn("length", meta["stop_reason"])
        self.assertFalse((out / "model.xml").exists())
        self.assertIn("failed", (out / "events.csv").read_text())

    def test_failure_during_scan_keeps_partial_samples(self):
        with patch.object(peg_debug, "contacts", side_effect=[0, RuntimeError("scan fault")]):
            with redirect_stderr(StringIO()), self.assertRaisesRegex(RuntimeError, "scan fault"):
                peg_debug.run(self.config)
        out, = records.OUTPUTS.glob("peg_debug/*")
        self.assertEqual(read_json(out / "manifest.json")["status"], "failed")
        self.assertEqual(len((out / "samples.csv").read_text().splitlines()), 2)
        self.assertIn("scan fault", (out / "error.txt").read_text())

    def test_malformed_config_is_preserved(self):
        self.config.write_bytes(b'{"units":')
        with redirect_stderr(StringIO()), self.assertRaises(ValueError):
            peg_debug.run(self.config)
        out, = records.OUTPUTS.glob("peg_debug/*")
        self.assertEqual(read_json(out / "manifest.json")["status"], "failed")
        self.assertEqual((out / "config.json").read_bytes(), self.config.read_bytes())

    def test_config_drives_scan_and_model(self):
        cfg = read_json(self.config)
        cfg.update(physics_dt_s=0.0005, target_center_world_m=[0, 0, 0.013], scan_points=5)
        self.config.write_text(json.dumps(cfg))
        out = peg_debug.run(self.config)
        summary = read_json(out / "summary.json")
        self.assertEqual(summary["samples"], 5)
        self.assertAlmostEqual(summary["target_depth_m"], 0.004)
        self.assertEqual(summary["physics_steps_per_control"], 40)

    def test_off_axis_approach_reports_unexpected_contact(self):
        cfg = read_json(self.config)
        cfg["initial_center_world_m"] = [0.002, 0, 0.020]
        self.config.write_text(json.dumps(cfg))
        with redirect_stderr(StringIO()), self.assertRaisesRegex(ValueError, "found contact"):
            peg_debug.run(self.config)
        out, = records.OUTPUTS.glob("peg_debug/*")
        self.assertEqual(read_json(out / "manifest.json")["status"], "failed")
        self.assertTrue((out / "model.xml").exists())
        self.assertIn("static_scan", (out / "events.csv").read_text())

    def test_bad_parameters(self):
        for key, value in [
            ("seed", True), ("scan_points", 1), ("control_dt_s", 0.0205),
            ("physics_dt_s", 0), ("move_duration_s", float("inf")),
            ("hold_duration_s", -1), ("initial_center_world_m", [0, 0]),
            ("target_center_world_m", [0, 0, 12]), ("fixture_id", "unknown"),
            ("target_center_world_m", [0.1, 0, 0.012]),
            ("typo", 1),
        ]:
            with self.subTest(key=key), self.assertRaises(ValueError):
                peg_debug.validate_config({**read_json(self.config), key: value})
