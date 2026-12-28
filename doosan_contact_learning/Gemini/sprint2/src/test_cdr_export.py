"""Synthetic files only. Every destination, including publication, is temporary."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
import warnings

import numpy as np

import b12_cdr_export as ex
from b1_analysis import design, rho
from b12_run import PARK


class CdrExport(unittest.TestCase):
    def setUp(self):
        # Matplotlib's pyparsing compatibility warnings include local install paths.
        scope = warnings.catch_warnings()
        scope.__enter__()
        self.addCleanup(scope.__exit__, None, None, None)
        warnings.filterwarnings("ignore", message=".*deprecated - use .*",
                                category=DeprecationWarning, module=r"matplotlib\.")
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        self.out = root/"sandbox"
        local = root/"local"
        context = patch.multiple(ex, OUT=self.out, LOCAL=local)
        context.start()
        self.addCleanup(context.stop)
        self.d = local/"b12_synthetic"
        self.d.mkdir(parents=True)
        self.park = PARK.copy()
        self.park[3:6] = [13, 90, 90]
        self.write_session()

    def write_session(self):
        self.checks = []
        np.save(self.d/"park.npy", self.park)
        for i, offset in enumerate(ex.OFFSETS):
            j = ex.posture(self.park, offset)
            self.checks.append([i, 0, *j])
            self.block(f"pose{i}", j, 2)
        self.checks.append([-1, 0, *self.park])
        self.block("noise", self.park, 60)
        self.checks.extend([10, t, *self.park] for t in range(61))
        np.save(self.d/"checks.npy", self.checks)
        np.save(self.d/"height_mm.npy", 350.)
        np.save(self.d/"hover_joints.npy", self.park)
        for name in ("poses_complete", "hover_complete"):
            (self.d/name).touch()

    def write_home_session(self):
        self.park = np.array([90., 0., 90., 0., 90., 90.])
        self.write_session()
        for name in ("cdr_live", "cycle_complete", "health_complete"):
            (self.d/name).touch()
        t = np.arange(1, 501)/50.
        quat = ex.fk(self.park)[1].as_quat()
        b = np.column_stack([t, np.zeros((len(t), 6)), np.tile(quat, (len(t), 1))])
        b[:, 2] = .01*np.sin(t)
        np.save(self.d/"static.npy", b)
        joints = np.column_stack([t[4::5], np.tile(self.park, (len(t[4::5]), 1))])
        np.save(self.d/"static_joints.npy", joints)
        return b

    def block(self, name, j, seconds):
        q = ex.fk(j)[1].as_quat()
        theta = [.54, .005, .003, .03, 0., 0., -5.3, -.03, .05, 0.]
        w = design(q[None, :], [0, 0, 0, 1])[0] @ theta
        t = np.arange(1, seconds*50+1)/50.
        x = np.column_stack([t, np.tile(np.r_[w, q], (len(t), 1))])
        x[:, 1] += .002*np.sin(t*9)
        np.save(self.d/(name+".npy"), x)

    def test_review_and_geometry(self):
        review = ex.export(self.d)
        self.assertEqual(review, self.d/"review")
        self.assertFalse(self.out.exists())
        self.assertTrue((review/ex.FIGURE).read_bytes().startswith(b"\x89PNG"))
        model = json.loads((review/ex.ARTIFACTS[0]).read_bytes())
        self.assertEqual((model["train"]["n"], model["held_out"]["n"]), (7, 3))
        self.assertEqual(len(model["parameters"]), 10)
        self.assertGreater(model["mx_prediction_correlation"], .8)
        self.assertTrue(model["mx_response_passed"])
        self.assertAlmostEqual(model["equivalent_mass_kg"], .54, places=4)
        report = (review/"REPORT.md").read_text(encoding="utf8")
        for title in ("等效质量", "质心", "一阶自相关", "末 5 s", "P99.5", "线性漂移率", "G4"):
            self.assertIn(title, report)
        stats = json.loads((review/ex.ARTIFACTS[2]).read_bytes())
        self.assertIn("G4", stats["geometry_status"])
        self.assertEqual(set(stats["windows"]), {"1", "10", "25", "50"})
        for row in stats["windows"].values():
            for key in ("force_N", "moment_Nm"):
                self.assertEqual(set(row[key]), {"p50", "p95", "p995", "max"})
            self.assertEqual(row["eps_f_N"], row["force_N"]["p995"])
            self.assertEqual(row["eps_tau_Nm"], row["moment_Nm"]["p995"])
        geometry = [-95, 37, 1, .15]
        ex.geometry_bounds(stats, geometry)
        for row in stats["windows"].values():
            for v in ex.LOADS:
                self.assertEqual(row["rho_mm"][str(v)],
                                 rho(v, row["eps_f_N"], row["eps_tau_Nm"], *geometry))
        with self.assertRaisesRegex(ValueError, "field marker"):
            ex.export(self.d, publish=True)

    def test_reject_incomplete_and_bad_return(self):
        self.checks[10][2] += .2
        np.save(self.d/"checks.npy", self.checks)
        with self.assertRaisesRegex(ValueError, "tolerance"):
            ex.export(self.d)
        (self.d/"hover_complete").unlink()
        with self.assertRaisesRegex(ValueError, "incomplete"):
            ex.export(self.d)

    def test_reject_hover_gap(self):
        np.save(self.d/"checks.npy", self.checks[:20]+self.checks[22:])
        with self.assertRaisesRegex(ValueError, "hover checks"):
            ex.export(self.d)

    def test_legacy_session_cannot_publish_without_cycle_evidence(self):
        (self.d/"cdr_live").touch()
        with self.assertRaisesRegex(ValueError, "cycle"):
            ex.export(self.d, publish=True)
        self.assertFalse(self.out.exists())

    def test_require_home_baseline_and_all_markers(self):
        self.write_home_session()
        for name in ("cycle_complete", "health_complete", "static.npy", "static_joints.npy", "poses_complete",
                     "hover_complete", "cdr_live"):
            p = self.d/name
            data = p.read_bytes()
            p.unlink()
            with self.assertRaises(ValueError):
                ex.export(self.d, publish=True)
            p.write_bytes(data)
        self.assertFalse(self.out.exists())

    def test_reject_bad_single_frame_after_tare(self):
        b = self.write_home_session()
        for i in range(1, 7):
            samples = b.copy()
            samples[45, i] = -.50001 if i <= 3 else .050001
            np.save(self.d/"static.npy", samples)
            with self.assertRaisesRegex(ValueError, "post-tare"):
                ex.export(self.d, publish=True)
        np.save(self.d/"static.npy", b[:-1])
        with self.assertRaisesRegex(ValueError, "incomplete"):
            ex.export(self.d, publish=True)
        self.assertFalse(self.out.exists())

    def test_reject_unstable_post_tare_series(self):
        b = self.write_home_session()
        # All readings are within the peak limit; sample sd is larger.
        b[:, 5] = np.tile([-.05, .05], len(b)//2)
        np.save(self.d/"static.npy", b)
        with self.assertRaisesRegex(ValueError, "post-tare"):
            ex.export(self.d, publish=True)
        self.assertFalse(self.out.exists())

    def test_reject_bad_home_joint_samples(self):
        self.write_home_session()
        path = self.d/"static_joints.npy"
        good = np.load(path)
        movement = good.copy()
        movement[5, 2] += .051
        away = good.copy()
        away[:, 6] += .11
        for bad in (good[5:], good[:-1], np.delete(good, np.arange(30, 36), 0), movement, away):
            np.save(path, bad)
            with self.assertRaisesRegex(ValueError, "home joint checks"):
                ex.export(self.d, publish=True)
        self.assertFalse(self.out.exists())

    def test_reject_incorrect_home_or_orientation(self):
        b = self.write_home_session()
        b[:, 7:] = ex.fk(PARK)[1].as_quat()
        np.save(self.d/"static.npy", b)
        with self.assertRaisesRegex(ValueError, "orientation"):
            ex.export(self.d, publish=True)
        self.park[3] = .101
        self.write_session()
        with self.assertRaisesRegex(ValueError, "approved home"):
            ex.export(self.d, publish=True)
        self.assertFalse(self.out.exists())

    def test_archive_previous_figure_and_report_in_sandbox(self):
        (self.out/ex.FIGURE.parent).mkdir(parents=True)
        (self.out/ex.FIGURE).write_bytes(b"original")
        (self.out/"REPORT.md").write_text("Old ![]("+ex.FIGURE.as_posix()+")", encoding="utf8")
        b = self.write_home_session()
        dest = ex.export(self.d, publish=True)
        model = json.loads((dest/ex.ARTIFACTS[0]).read_bytes())
        home = model["checks"]["home_static"]
        self.assertEqual(home["seconds"], 10.)
        self.assertEqual(home["n"], len(b))
        self.assertEqual(home["joint_checks"], 100)
        self.assertAlmostEqual(home["sd"][1], b[:, 2].std(ddof=1))
        self.assertIn("同周期清零后静态检查", (dest/"REPORT.md").read_text(encoding="utf8"))
        previous = "figures/b1_ft_calibration_pre_b12.png"
        self.assertEqual((dest/previous).read_bytes(), b"original")
        self.assertIn("Old ![]("+previous+")", (dest/"REPORT.md").read_text(encoding="utf8"))
        self.assertEqual(len((dest/ex.ARTIFACTS[1]).read_text().splitlines()), 11)
        self.assertFalse(list(dest.rglob("*.npy")))
        with self.assertRaises(FileExistsError):
            ex.export(self.d, publish=True)
