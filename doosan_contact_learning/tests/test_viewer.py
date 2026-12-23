import os
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
import unittest

import mujoco
import numpy as np

from contact_sim.geometry import model_xml
from viewer.replay import Replay
from viewer.scene import display_model, forces_on_peg


class ViewerTests(unittest.TestCase):
    def test_replay_seek_does_not_integrate(self):
        run = Replay.load()
        model = display_model(run.xml)
        data = mujoco.MjData(model)
        for t in (2.2, .001, 1.04, 0., 1.04):
            i = run.index_at(t)
            run.apply(model, data, i)
            np.testing.assert_array_equal(data.qpos, run.positions[i])
            np.testing.assert_array_equal(data.qvel, run.velocities[i])
            self.assertAlmostEqual(np.linalg.norm(data.ctrl - data.qpos), run.errors[i])
            self.assertAlmostEqual(data.time, t)
            self.assertEqual(data.ncon, 0)

    def test_archive_and_integrity_check(self):
        from experiments import approach, records

        with TemporaryDirectory(dir=records.ROOT) as tmp, patch.object(records, "OUTPUTS", Path(tmp)):
            folder = approach.run()
            run = Replay.load(folder)
            np.testing.assert_array_equal(run.positions, Replay.load().positions)
            with (folder / "samples.csv").open("a") as f:
                f.write("0,0")
            with self.assertRaisesRegex(ValueError, "samples.csv"):
                Replay.load(folder)

    def test_peg_arrows_include_correct_sign_and_frame(self):
        model = display_model(model_xml())
        data = mujoco.MjData(model)
        for x, y in ((.0006, 0), (-.0006, 0), (.00045, -.00045)):
            data.qpos[:] = x, y, .012
            mujoco.mj_forward(model, data)
            forces = [f for _, f in forces_on_peg(model, data)]
            self.assertGreater(len(forces), 0)
            total = np.sum(forces, axis=0)
            np.testing.assert_allclose(total, data.qfrc_constraint, atol=1e-12)
            self.assertLess(total[:2] @ [x, y], 0)


@unittest.skipUnless(os.getenv("VIEWER_GUI_TEST") == "1", "requires Qt and OpenGL")
class GuiTests(unittest.TestCase):
    def test_playback_and_contact(self):
        from PyQt5.QtCore import Qt
        from PyQt5.QtTest import QTest
        from PyQt5.QtWidgets import QApplication, QPushButton, QShortcut
        from PyQt5.QtGui import QShortcutEvent
        from viewer.window import Workbench

        app = QApplication.instance() or QApplication([])
        w = Workbench(Replay.load())
        w.setAttribute(Qt.WA_DontShowOnScreen)
        w.show()
        try:
            app.processEvents()
            self.assertIsNotNone(w.scene.renderer)
            help_button = next(b for b in w.findChildren(QPushButton) if "F1" in b.text())
            QTest.mouseClick(help_button, Qt.LeftButton)
            self.assertTrue(w.handbook.isVisible())
            self.assertIn("T06", w.handbook.sections.currentText())
            w.handbook.close()
            shortcut = next(k for k in w.findChildren(QShortcut) if k.key().toString() == "F1")
            app.sendEvent(shortcut, QShortcutEvent(shortcut.key(), shortcut.id()))
            self.assertTrue(w.handbook.isVisible())
            with patch("viewer.manual.QApplication.clipboard") as clipboard:
                w.handbook.copy.click()
                command = clipboard.return_value.setText.call_args.args[0]
                self.assertTrue(command.startswith("cd "))
                self.assertIn("./run_viewer.sh --time 1.04", command)
            sections = w.handbook.sections
            timing = sections.findText("T19", Qt.MatchContains)
            self.assertGreaterEqual(timing, 0)
            sections.setCurrentIndex(timing)
            self.assertIn(".venv/bin/python -m experiments.timing", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T20", Qt.MatchContains))
            self.assertIn("experiments.replay_suite", w.handbook.text.toPlainText())
            w.handbook.sections.setCurrentIndex(w.handbook.sections.findText("T21　", Qt.MatchContains))
            self.assertIn("experiments.validate_data", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T21a　", Qt.MatchContains))
            self.assertIn("experiments.task_interfaces", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T21b　", Qt.MatchContains))
            self.assertIn("experiments.local_actions", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T22　", Qt.MatchContains))
            self.assertIn("experiments.peg_pilot", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T23　", Qt.MatchContains))
            self.assertIn("experiments.identify", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T23a　", Qt.MatchContains))
            self.assertIn("experiments.scale_audit", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T22a　", Qt.MatchContains))
            self.assertIn("experiments.peg_dual", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T23b　", Qt.MatchContains))
            self.assertIn("experiments.identify_dual", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T24　", Qt.MatchContains))
            self.assertIn("experiments.calibrate", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T25　", Qt.MatchContains))
            self.assertIn("experiments.envelope", w.handbook.text.toPlainText())
            self.assertIn("action_release", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T25a　", Qt.MatchContains))
            self.assertIn("experiments.envelope_check", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T25c　", Qt.MatchContains))
            self.assertIn("experiments.action_domain", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T24a　", Qt.MatchContains))
            self.assertIn("experiments.peak_audit", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T24b　", Qt.MatchContains))
            self.assertIn("experiments.error_budget", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T25b　", Qt.MatchContains))
            self.assertIn("experiments.pair_resolution", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T26　", Qt.MatchContains))
            self.assertIn("experiments.candidates", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T27　", Qt.MatchContains))
            self.assertIn("experiments.baselines", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T28　", Qt.MatchContains))
            self.assertIn("experiments.lookahead", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T29　", Qt.MatchContains))
            self.assertIn("experiments.branch", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T30　", Qt.MatchContains))
            self.assertIn("experiments.labels", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T30a　", Qt.MatchContains))
            self.assertIn("experiments.endpoints", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T31　", Qt.MatchContains))
            self.assertIn("experiments.matching", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T32　", Qt.MatchContains))
            self.assertIn("experiments.gate_review", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T32a　", Qt.MatchContains))
            self.assertIn("experiments.recheck_review", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T32c　", Qt.MatchContains))
            self.assertIn("experiments.surface_review", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("R4　", Qt.MatchContains))
            self.assertIn("experiments.surface_gate_review", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T32e　", Qt.MatchContains))
            self.assertIn("experiments.measurability", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T32b　", Qt.MatchContains))
            self.assertIn("experiments.tilt_review", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T32d　", Qt.MatchContains))
            self.assertIn("experiments.placement_audit", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T43　", Qt.MatchContains))
            self.assertIn("experiments.hardware_log_audit", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T44　", Qt.MatchContains))
            self.assertIn("docs/fixture_plan.py", w.handbook.text.toPlainText())
            self.assertIn("已实测 0 项", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("V5.2　", Qt.MatchContains))
            self.assertIn("experiments.review_v52", w.handbook.text.toPlainText())
            sections.setCurrentIndex(sections.findText("T39　", Qt.MatchContains))
            self.assertIn("experiments.episode", w.handbook.text.toPlainText())
            w.handbook.close()
            QTest.mouseClick(w.play, Qt.LeftButton)
            QTest.qWait(140)
            QTest.mouseClick(w.play, Qt.LeftButton)
            self.assertFalse(w.timer.isActive())
            self.assertGreater(w.index, 0)
            w.step(-1)
            w.slider.setValue(1040)
            self.assertEqual(w.index, 1040)
            self.assertEqual(w.charts.index, w.index)
            w.layers["task"].click()
            self.assertTrue(w.scene.overlays["task"])
            w.scene.reset_camera("top")
            self.assertAlmostEqual(w.scene.cam.elevation, -89.99)
            w.seek(w.slider.maximum())
            w.play_pause()
            self.assertEqual(w.index, 0)
            w.mode.setCurrentIndex(1)
            app.processEvents()
            self.assertFalse(w.timer.isActive())
            self.assertGreater(w.scene.data.ncon, 0)
            w.scene.reset_camera("top")
            for i in (1, 2, 3):
                w.fixture.setCurrentIndex(i)
                self.assertAlmostEqual(w.scene.cam.elevation, -89.99)
                self.assertGreater(w.scene.data.ncon, 0)
                self.assertEqual(w.scene.model.ngeom, w.fixture.currentData().segments + 1)
            QTest.mouseClick(w.pad, Qt.LeftButton)
            self.assertEqual(w.scene.data.ncon, 0)
            w.set_probe(0, 0, 500)
            self.assertEqual(w.scene.data.ncon, 0)
            w.set_probe(60, 0, -300)
            self.assertEqual(w.scene.data.ncon, 0)
            w.mode.setCurrentIndex(3)
            app.processEvents()
            self.assertTrue(w.scene.probe)
            self.assertEqual(w.scene.model.nmesh, 1)
            self.assertGreater(w.scene.data.ncon, 0)
            w.set_probe(60, 0, 80)
            self.assertEqual(w.scene.data.ncon, 0)
            w.fixture.setCurrentIndex(0)
            w.set_probe(60, 0, 95)
            self.assertGreater(w.scene.data.ncon, 0)
            w.mode.setCurrentIndex(2)
            w.seek(1600)
            app.processEvents()
            self.assertTrue(w.scene.bore)
            self.assertEqual(w.scene.model.ngeom, 33)
            self.assertEqual(w.phase.text(), "孔内")
            self.assertEqual(w.scene.data.ncon, 0)
            self.assertEqual(w.timeline.free_z[1600], w.scene.data.qpos[2])
            w.mode.setCurrentIndex(0)
            self.assertEqual(w.scene.model.ngeom, 1)
            w.resize(1120, 740)
            app.processEvents()
            self.assertFalse(w.grab().isNull())
        finally:
            w.close()
        self.assertIsNone(w.scene.renderer)
