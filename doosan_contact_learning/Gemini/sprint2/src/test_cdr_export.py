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
        self.checks = []
        self.park = PARK.copy()
        self.park[3:6] = [13, 90, 90]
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
        stats = json.loads((review/ex.ARTIFACTS[2]).read_bytes())
        self.assertIn("G4", stats["geometry_status"])
        self.assertEqual(set(stats["windows"]), {"1", "10", "25", "50"})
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

    def test_archive_previous_figure_and_report_in_sandbox(self):
        (self.out/ex.FIGURE.parent).mkdir(parents=True)
        (self.out/ex.FIGURE).write_bytes(b"original")
        (self.out/"REPORT.md").write_text("Old ![]("+ex.FIGURE.as_posix()+")", encoding="utf8")
        (self.d/"cdr_live").touch()
        dest = ex.export(self.d, publish=True)
        previous = "figures/b1_ft_calibration_pre_b12.png"
        self.assertEqual((dest/previous).read_bytes(), b"original")
        self.assertIn("Old ![]("+previous+")", (dest/"REPORT.md").read_text(encoding="utf8"))
        self.assertEqual(len((dest/ex.ARTIFACTS[1]).read_text().splitlines()), 11)
        self.assertFalse(list(dest.rglob("*.npy")))
        with self.assertRaises(FileExistsError):
            ex.export(self.d, publish=True)
