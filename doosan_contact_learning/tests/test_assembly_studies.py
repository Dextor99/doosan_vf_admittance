import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

from assembly_lab.clearance import solve, outline
from assembly_lab.design import Design, Part, ROOT, demo
from assembly_lab.geometry import rotation
from assembly_lab.physics import Simulation
from assembly_lab.protocols import settings
from assembly_lab.studies import execute, load_report, prepare, read
from assembly_lab.sweep import variant


class Studies(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory(dir=ROOT/".tmp")
        self.addCleanup(tmp.cleanup)
        self.store = Path(tmp.name)

    def study(self, key, params=None, scene="press"):
        design = demo(scene)
        path = prepare(key, design, len(design.parts)-1, params, store=self.store)
        execute(path)
        report = load_report(path)
        self.assertEqual(report["study"]["key"], key)
        return path, report["rows"]

    def test_sequence_release_gravity_children_and_reset(self):
        rows = ((.1, 1, 0, 0, 0, 0, 10), (.2, 0, 0, 1, 0, 5, 0), (.1, 0, 2, 0, 0, 0, 0))
        p = Part("a", "box", (40, 40, 40), mode="drive", trajectory=rows, release_s=.6)
        d = Design([p, Part("b", "box", (10, 10, 10), (0, 0, 25), mode="child", parent=0)])
        d.save(self.store/"d.json")
        s = Simulation(Design.load(self.store/"d.json"), 0)
        goal, rot, vel, omega = s.drives[0].target(2.)
        np.testing.assert_allclose(goal, [.001, .002, .001])
        np.testing.assert_allclose(rot.as_matrix(), (rotation((0, 5, 0))*rotation((0, 0, 10))).as_matrix())
        s.advance(1200)
        self.assertEqual(s.released, {0})
        np.testing.assert_allclose(s.model.body_gravcomp, 0.)
        np.testing.assert_allclose(s.data.qfrc_applied, 0.)
        self.assertAlmostEqual(s.data.qacc[2], -9.81, places=6)
        s.advance(200)
        self.assertLess(s.origin[2], -.045)
        s.reset()
        np.testing.assert_allclose(s.model.body_gravcomp, [0, 1, 1])
        self.assertFalse(s.released)
        p.trajectory = ((0,)*7,)
        with self.assertRaises(ValueError):
            d.validate()

    def test_continuous_yaw_and_bore(self):
        c = settings("geometry")
        p = outline(c, None)
        result = solve(p, c)
        best = result["angles"][0]
        self.assertAlmostEqual(best["margin_mm"], .85711919, places=7)
        self.assertAlmostEqual(best["dx_mm"], -1.0517505, places=7)
        self.assertTrue(any(abs(abs(a["yaw_deg"])-5) < 1e-8 for a in best["active"]))
        c.update(yaw_span=0., states="0,0,-6\n0,0,6")
        self.assertGreater(solve(p, c)["grid_lower_mm"], result["grid_lower_mm"])
        c = settings("geometry", read(ROOT/"configs/assembly_v2_section.json"))
        result = solve(outline(c, None), c)
        self.assertAlmostEqual(result["grid_lower_mm"], -.109157712, places=7)
        c.update(states="-4,0,0\n4,0,0", gap_mm=10.)
        best = solve(outline(c, None), c)["angles"][0]
        self.assertAlmostEqual(best["bore_mm"], -1., places=6)
        self.assertTrue(all(a["edge"] == -1 for a in best["active"]))

    def test_variant_rigid_and_independent(self):
        d = demo()
        f = variant(d, 1, "绕 Z 增量 °", 90.)
        np.testing.assert_allclose(f.parts[2].pos, [-55, 11, 23])
        self.assertEqual(d.parts[2].pos, (-44, 0, 23))
        with self.assertRaises(ValueError):
            variant(d, 0, "线刚度 N/mm", 2.)

    def test_measurement_clock_offsets_seed_and_limits(self):
        params = dict(variable="质量 kg", values="0.4,0.6", seed=4, delay=3., sampling=2.,
                      offset="10,0,0", gap="100,110", duration=.2, noise=0., moment_noise=0.)
        path, rows = self.study("scene", params, "drop")
        self.assertEqual(len(rows), 2)
        with np.load(path/"trial_001.npz") as a:
            self.assertTrue(np.isnan(a["obs_Fz_N"][:6]).all())
            self.assertAlmostEqual(a["obs_Fz_N"][6], a["Fz_N"][0])
            self.assertTrue(np.isnan(a["obs_Fz_N"][208:226]).all())
            self.assertAlmostEqual(a["Fz_N"][-1], .4*9.81, places=4)
            self.assertAlmostEqual(a["My_Nm"][-1], a["Fz_N"][-1]*.01, places=6)
        path2, rows = self.study("scene", dict(params, force_limit=1., repeats=2, noise=.1), "drop")
        self.assertTrue(all(r["metrics"]["reason"] == "合力超限" for r in rows))
        with np.load(path2/"trial_001.npz") as a, np.load(path2/"trial_003.npz") as b:
            np.testing.assert_array_equal(a["obs_Fx_N"], b["obs_Fx_N"])
        (path/"scene.json").write_text("{}")
        with self.assertRaises(ValueError):
            load_report(path)

    def test_sensor_axes_at_sample_instead_of_arrival(self):
        d = Design([Part("旋转球", "sphere", (30,), mode="free", spin=(0., 0., 90.))],
                   gravity=(0., 0., 0.))
        cfg = dict(duration=.04, offset="10,0,0", bias="1,0,0", delay=10., noise=0., moment_noise=0.)
        path = prepare("scene", d, 0, cfg, store=self.store)
        execute(path)
        with np.load(path/"trial_001.npz") as a:
            self.assertAlmostEqual(a["vy_mm_s"][0], np.pi*5)
            self.assertAlmostEqual(a["wz_deg_s"][5], 90)
            self.assertAlmostEqual(a["obs_local_Fy_N"][20], 0)
            self.assertAlmostEqual(a["obs_local_Fy_N"][40], -np.sin(np.radians(.9)))
            np.testing.assert_allclose(a["power_W"], 0.)

    def test_closed_loop_trim(self):
        c = read(ROOT/"configs/assembly_press_feedback.json")
        c["values"] = "4"
        path, rows = self.study("scene", c)
        with np.load(path/"trial_001.npz") as a:
            self.assertAlmostEqual(a["Fz_N"][-1], 8., delta=.1)
            np.testing.assert_allclose(a["trim_mm"][:2001], 0.)
            self.assertGreater(a["trim_mm"][-1], 1.)
            self.assertTrue(np.isnan(a["obs_Fz_N"][2400]))
            self.assertEqual(a["trim_mm"][2400], a["trim_mm"][2450])

    def test_native_paired_prefix_and_surface(self):
        path, rows = self.study("paired", dict(task="P", method="history"))
        with np.load(path/"trial_001.npz") as tr:
            np.testing.assert_allclose(tr["qpos"], tr["raw"][:, :3]*.001)
            self.assertTrue(np.isnan(tr["obs_Fz_N"][0]))
        path, rows = self.study("surface", dict(method="filtered"))
        self.assertIn("coverage", rows[0]["metrics"])
        self.assertIsNone(rows[0]["model"])

    def test_research_recovery_does_not_write_original(self):
        from experiments import v70_d05_recovery as recovery
        original = recovery.OUT
        path, rows = self.study("recovery", dict(scenario="long_outage"))
        self.assertEqual(recovery.OUT, original)
        self.assertEqual(rows[0]["metrics"]["reason"], "vision_timeout")
        with np.load(path/"trial_001.npz") as tr, np.load(original/"long_outage_trace.npz") as ref:
            np.testing.assert_allclose(tr["raw"], ref["trace"], atol=1e-10)

    def test_p0_native_sensitivity(self):
        path, rows = self.study("p0", dict(experiment="敏感性"))
        self.assertEqual([r["title"] for r in rows], ["A", "V7"])
        self.assertTrue(all(r["metrics"]["tolerance_1um"] for r in rows))
        self.assertEqual(rows[1]["metrics"]["first_delta_ms"], 1463)
        with np.load(path/"trial_001.npz") as tr:
            np.testing.assert_allclose(tr["qpos"][1:], tr["raw"][:-1, :4]/[1000, 1000, 1000, 1])
            self.assertTrue(np.isnan(tr["obs_Fz_N"][9]))
            self.assertTrue(np.isfinite(tr["obs_Fz_N"][10]))


@unittest.skipUnless(os.getenv("VIEWER_GUI_TEST") == "1", "Qt and EGL required")
class StudyUI(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from PyQt5.QtWidgets import QApplication
        cls.app = QApplication.instance() or QApplication([])
        cls.app.setStyle("Fusion")

    def setUp(self):
        from assembly_lab.window import Workbench
        self.w = Workbench(demo("press"), "偏载压合")
        self.w.resize(1366, 768)
        self.w.show()
        self.app.processEvents()

    def tearDown(self):
        self.w.modified = False
        self.w.inspector.mark(False)
        self.w.close()

    def test_click_arrows_and_text(self):
        from PyQt5.QtCore import Qt
        from PyQt5.QtTest import QTest
        from assembly_lab.inspector import Number
        from assembly_lab.trajectory import Trajectory
        from assembly_lab.numeric_list import NumericList
        ins = self.w.inspector
        for key, area in ins.pages.items():
            ins.tabs.setCurrentWidget(area)
            self.app.processEvents()
            self.assertLessEqual(area.widget().width(), area.viewport().width(), key)
            for field in area.widget().findChildren(Number):
                self.assertGreater(field.arrow_rect(True).width(), 10)
                self.assertGreater(field.arrow_rect(False).height(), 8)
        ins.tabs.setCurrentIndex(0)
        field = ins.pages["part"].widget().findChild(Number, "pos2")
        QTest.mouseClick(field, Qt.LeftButton, pos=field.arrow_rect(True).center())
        self.assertAlmostEqual(ins.p.pos[2], 52.1)
        QTest.mouseClick(field, Qt.LeftButton, pos=field.arrow_rect(False).center())
        self.assertAlmostEqual(ins.p.pos[2], 52.)
        field.selectAll()
        QTest.keyClicks(field, "47.2")
        self.assertAlmostEqual(ins.p.pos[2], 47.2)
        rot = ins.pages["part"].widget().findChild(Number, "angles1")
        QTest.mouseClick(rot, Qt.LeftButton, pos=rot.arrow_rect(False).center())
        self.assertEqual(ins.p.angles[1], -5.)
        editor = Trajectory(self.w, ins.p)
        editor.show()
        editor.insert()
        self.app.processEvents()
        dz = editor.table.cellWidget(2, 3)
        QTest.mouseClick(dz, Qt.LeftButton, pos=dz.arrow_rect(True).center())
        self.assertEqual(editor.values()[2][3], .1)
        editor.close()
        vals = NumericList("1, 2, 3")
        vals.input.setCursorPosition(3)
        vals.adjust(-1)
        self.assertEqual(vals.text(), "1, 1.9, 3")

    def test_background_worker_review_and_help(self):
        from PyQt5.QtCore import QProcess
        from PyQt5.QtTest import QTest
        from assembly_lab.center import prepare as real_prepare
        with TemporaryDirectory(dir=ROOT/".tmp") as folder:
            c = self.w.study()
            c.resize(1366, 720)
            c.preset("scene", "press_feedback", "press")
            self.assertEqual(c.params()["axis"], "Z")
            c.reset()
            c.fields["duration"].setValue(.15)
            with patch("assembly_lab.center.prepare", side_effect=lambda *a: real_prepare(*a, store=Path(folder))):
                c.launch.click()
            for _ in range(500):
                QTest.qWait(20)
                if c.worker.state() == QProcess.NotRunning:
                    break
            self.assertIsNotNone(c.report, c.status.text())
            self.assertIsNotNone(c.trace, c.status.text())
            self.assertEqual(len(c.trace["time_s"]), 301)
            c.seek_time(.1)
            self.assertEqual(c.slider.value(), 200)
            self.assertAlmostEqual(c.view.sim.data.time, .1)
            c.chart.zoom = 4.
            start, span = c.chart.interval()
            self.assertAlmostEqual(start+span/2, .1)
            c.channel.setCurrentIndex(c.channel.findData("local_Fz_N"))
            self.assertIn("局部", c.reading.text())
            self.app.processEvents()
            c.help()
            self.assertEqual(c.handbook.command, "./run_assembly.sh --center")
            c.handbook.close()
            c.close()
