import csv
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

from assembly_lab.design import Design, Part, ROOT, SHAPES, demo
from assembly_lab.geometry import rotation
from assembly_lab.meshes import imported, inspect_mesh, sketch_pieces
from assembly_lab.physics import Simulation
from contact_sim.wrench import resultant


class Mechanics(unittest.TestCase):
    def test_drop_weight_impact_and_synchronous_record(self):
        s = Simulation(demo("drop"))
        self.assertEqual(s.norm, 0.)
        self.assertTrue(s.advance(1000, 5.))
        self.assertAlmostEqual(s.data.time, np.sqrt(2*.045/9.81), delta=s.dt)
        self.assertEqual(s.history[-1][0], s.data.time)
        np.testing.assert_allclose(s.origin, s.data.qpos[:3], atol=1e-14)
        self.assertLess(s.history[-2][13], 5.)
        s.advance(400)
        self.assertGreater(s.peak, 50)
        np.testing.assert_allclose(s.load.force, [0, 0, .5*9.81], atol=1e-6)
        self.assertAlmostEqual(s.model.body_mass[s.ids[-1]], .5)
        np.testing.assert_allclose(s.model.body_inertia[s.ids[-1]], .4*.5*.015**2)
        s.reset()
        self.assertEqual((s.data.time, len(s.history), s.peak), (0., 1, 0.))

    def test_force_and_moment_agree_with_solver_and_opposite_body(self):
        s = Simulation(demo("press"))
        s.advance(2000)
        self.assertGreater(s.norm, 10)
        self.assertGreater(np.linalg.norm(s.load.moment), .2)
        arm = s.data.xmat[s.ids[2]].reshape(3, 3)
        np.testing.assert_allclose(s.data.qfrc_constraint,
                                   np.r_[s.load.force, arm.T@s.load.moment], atol=1e-9)
        support = resultant(((p.pos, p.load) for p in s.points_on(1)), s.origin)
        np.testing.assert_allclose(s.load.force, -support.force, atol=1e-10)
        np.testing.assert_allclose(s.load.moment, -support.moment, atol=1e-10)
        s.select(1)
        self.assertEqual(len(s.history), 1)
        self.assertLess(s.load.force[2], -10)

    def test_driven_grip_has_opposing_forces_and_lifts_only_with_friction(self):
        d = demo("grip")
        s = Simulation(d)
        s.advance(3600)
        self.assertGreater(s.origin[2], .05)
        other = s.history[-1][-1]
        self.assertEqual(set(other), {2, 4})
        self.assertGreater(other[2][0], 5.)
        self.assertLess(other[4][0], -5.)
        self.assertAlmostEqual(s.load.force[0], 0, delta=.01)
        self.assertGreater(s.load.force[2], 2.5)
        with TemporaryDirectory() as folder:
            path = Path(folder)/"history.csv"
            s.export(path)
            with path.open(encoding="utf-8-sig") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 3601)
            self.assertAlmostEqual(float(rows[-1]["norm_N"]), s.norm)
            self.assertGreater(float(rows[-1]["3_左防滑垫_normal_sum_N"]), 5.)
        s.advance(1400)
        held = s.origin[2]
        s.advance(2000)
        self.assertAlmostEqual(s.origin[2], held, delta=.00001)
        self.assertAlmostEqual(s.norm, s.model.body_mass[s.ids[5]]*9.81, delta=.01)
        for p in d.parts:
            p.friction = p.torsion = 0.
        s = Simulation(d)
        s.advance(3600)
        self.assertAlmostEqual(s.origin[2], .02, delta=.0002)

    def test_two_stage_drive_six_dof_and_free_initial_velocity(self):
        p = Part("动件", "box", (40, 42, 44), angles=(20, 10, 5), mode="drive",
                 travel=(1, 2, 3), turn=(25, 0, 0), travel2=(5, -2, 4),
                 turn2=(0, 10, 30), duration=.2, duration2=.25)
        s = Simulation(Design([p]))
        s.advance(1500)
        expected = rotation(p.turn2)*rotation(p.turn)*rotation(p.angles)
        np.testing.assert_allclose(s.origin, [.006, 0, .007], atol=1e-7)
        np.testing.assert_allclose(s.data.xmat[1].reshape(3, 3), expected.as_matrix(), atol=1e-5)
        p.mode, p.spin, p.velocity = "free", (12, -3, 5), (20, 10, 5)
        s = Simulation(Design([p]))
        np.testing.assert_allclose(rotation(p.angles).apply(s.data.qvel[3:]), np.radians(p.spin))
        np.testing.assert_allclose(s.data.qvel[:3], np.array(p.velocity)*.001)

    def test_motion_matches_mujoco_euler(self):
        s = Simulation(demo("drop"))
        d = mj.MjData(s.model)
        for _ in range(300):
            mj.mj_step(s.model, d)
        s.advance(300)
        np.testing.assert_allclose(s.data.qpos, d.qpos, atol=1e-12)
        np.testing.assert_allclose(s.data.qvel, d.qvel, atol=1e-12)

    def test_hinge_and_slider_restrict_motion(self):
        s = Simulation(demo("lever"))
        s.advance(350)
        self.assertGreater(abs(s.data.qpos[0]), .01)
        np.testing.assert_allclose(s.data.xpos[2], [0, 0, .038])
        p = Part("滑块", "box", (25, 25, 25), mode="slide", axis=(1, 0, 0),
                 effort=2, limits=(-4, 4))
        s = Simulation(Design([p]))
        s.advance(800)
        self.assertAlmostEqual(s.origin[0], .004, delta=.0005)
        np.testing.assert_allclose(s.origin[1:], 0)

    def test_sketch_concave_clearance_and_mass(self):
        p = Part("L", "profile", (16,))
        bead = Part("球", "sphere", (8,), (4, 10, 0), mode="free")
        for pts in (p.outline, p.outline[::-1]):
            p.outline = pts
            s = Simulation(Design([p, bead]))
            self.assertAlmostEqual(s.model.body_mass[1], (60*15+18*35)*16*7850e-9, places=6)
            self.assertEqual(s.data.ncon, 0)
        bead.pos = (-9, 10, 0)
        self.assertGreater(Simulation(Design([p, bead])).load.force[0], 0)
        for bad in ([(0, 0), (1, 1), (1, 0), (0, 1)], [(0, 0), (0, 0), (1, 2)], []):
            with self.assertRaises(ValueError):
                sketch_pieces(bad, 12)

    def test_d_part_embedded_mesh_inertia_and_hole(self):
        d = demo("d")
        p = d.parts[-1]
        p.pos = (0, 0, 35)
        with TemporaryDirectory() as folder:
            path = Path(folder)/"场景.json"
            d.save(path)
            d = Design.load(path)
            self.assertTrue(d.parts[-1].mesh)
        s = Simulation(d)
        self.assertAlmostEqual(s.model.body_mass[s.ids[-1]], 121803.95*2700e-9, places=6)
        self.assertEqual(s.data.ncon, 0)
        d.parts[-1].collision = "hull"
        self.assertGreater(Simulation(d).data.ncon, 0)

    def test_obj_ascii_and_binary_stl_import(self):
        with TemporaryDirectory() as folder:
            obj = Path(folder)/"tetra.obj"
            obj.write_text("v 0 0 0\nv 30 0 0\nv 0 30 0\nv 0 0 30\nf 1 3 2\nf 1 2 4\nf 3 4 2\nf -4 -1 -2\n")
            p = imported(obj)
            _, tri, span, closed = inspect_mesh(p.mesh)
            self.assertTrue(closed)
            np.testing.assert_allclose(span, [30]*3)
            stl = obj.with_suffix(".stl")
            stl.write_text("solid test\n"+"".join("vertex %s %s %s\n" % tuple(x) for x in tri.reshape(-1, 3))+"endsolid")
            for part in (p, imported(stl)):
                s = Simulation(Design([part]))
                self.assertAlmostEqual(s.model.body_mass[1], .03**3*2700/6, places=7)
        self.assertTrue(inspect_mesh(imported(ROOT/"model/model1.stl").mesh)[3])

    @unittest.skipUnless((ROOT/"outputs/fixture_env/bin/python").exists(), "optional CadQuery")
    def test_step_import(self):
        p = imported(ROOT/"docs/V60/work/fixture_v2/cad/part_reference.step")
        np.testing.assert_allclose(inspect_mesh(p.mesh)[2], [62, 86, 40], atol=.05)
        self.assertAlmostEqual(Simulation(Design([p])).model.body_mass[1], .328, delta=.002)

    def test_geometry_and_invalid_designs(self):
        for key, (_, _, size) in SHAPES.items():
            if key != "mesh":
                self.assertGreater(Simulation(Design([Part("件", key, size)])).model.body_mass[1], 0.)
        for d in [Design([Part("坏件", "ring", (30, 40, 2, 0))]),
                  Design([Part("坏件", "box", (20, 1, 2), mass=-1)]),
                  Design([Part("坏件", "sphere", (3,), mode="child", parent=0)]),
                  Design(gravity=(0, 0, np.nan)), Design(step_ms=.9, contact_ms=1)]:
            with self.assertRaises(ValueError):
                Simulation(d)


@unittest.skipUnless(os.getenv("VIEWER_GUI_TEST") == "1", "requires Qt and OpenGL")
class Editor(unittest.TestCase):
    def wait_for_view(self, w):
        from PyQt5.QtTest import QTest
        # X11 can deliver its first expose after processEvents() returns.
        for _ in range(100):
            if w.view.renderer is not None and hasattr(w.view, "eye"):
                return
            QTest.qWait(20)
        self.fail("first viewport frame was not rendered")

    def test_editor(self):
        from PyQt5.QtWidgets import QApplication, QMessageBox
        from PyQt5.QtTest import QTest
        from PyQt5.QtCore import Qt
        from assembly_lab.window import Workbench
        from assembly_lab.inspector import Choose, Number
        from assembly_lab.sketch import Sketch
        from assembly_lab.readouts import ContactTable
        app = QApplication.instance() or QApplication([])
        w = Workbench()
        w.resize(1366, 768)
        w.show()
        try:
            self.wait_for_view(w)
            self.assertIsNotNone(w.view.renderer)
            w.help()
            self.assertTrue(w.handbook.isVisible())
            self.assertEqual(w.handbook.command, "./run_assembly.sh")
            w.handbook.close()
            w.select(1)
            w.inspector.pages["part"].widget().findChild(Number, "pos0").setValue(-60)
            w.inspector.apply.click()
            self.assertAlmostEqual(w.sim.design.parts[2].pos[0], -49)
            w.backward()
            self.assertEqual(w.sim.design.parts[2].pos[0], -44)
            w.forward()
            w.select(5)
            main = w.inspector.pages["part"].widget()
            material = main.findChild(Choose, "material")
            material.setCurrentIndex(material.findData("尼龙"))
            self.assertEqual(main.findChild(Number, "density").value(), 1150)
            w.inspector.apply.click()
            app.processEvents()
            field = w.inspector.pages["part"].widget().findChild(Number, "mass")
            field.setFocus()
            field.selectAll()
            QTest.keyClicks(field, "2.385")
            self.assertTrue(w.inspector.apply.isEnabled())
            QTest.mouseClick(w.inspector.apply, Qt.LeftButton)
            self.assertAlmostEqual(w.sim.model.body_mass[w.sim.ids[5]], 2.385)
            w.duplicate()
            w.remove()
            self.assertEqual(len(w.sim.ids), 6)
            w.add("profile")
            sketch = Sketch(w, w.inspector.p.outline)
            sketch.show()
            app.processEvents()
            sketch.confirm()
            self.assertTrue(sketch.result())
            w.new_document(demo("empty"), "空白")
            w.add("ring")
            w.inspector.pages["part"].widget().findChild(Number, "size0").setValue(20)
            with patch.object(QMessageBox, "warning"):
                self.assertFalse(w.apply())
            self.assertEqual(w.sim.design.parts[0].size[0], 48)
            w.new_document(demo("drop"), "落体")
            w.single()
            w.play_pause()
            self.assertTrue(w.timer.isActive())
            w.tick()
            w.pause()
            w.sim.advance(500)
            w.refresh()
            table = ContactTable(w, w.sim)
            table.show()
            app.processEvents()
            self.assertTrue(w.sim.points)
            table.close()
            w.reset()
            w.mode("move")
            app.processEvents()
            self.assertTrue(w.view.handles)
            w.mode("rotate")
            app.processEvents()
            self.assertEqual(len(w.view.handles), 3)
        finally:
            w.modified = False
            w.inspector.mark(False)
            w.close()

    def drag_window(self, key):
        from PyQt5.QtWidgets import QApplication
        from assembly_lab.window import Workbench
        app = QApplication.instance() or QApplication([])
        self.app = app
        w = Workbench(demo(key))
        w.resize(1380, 830)
        w.show()
        app.processEvents()

        def close():
            w.modified = False
            w.inspector.mark(False)
            w.close()
        self.addCleanup(close)
        self.wait_for_view(w)
        return w

    def gesture(self, w, button, modifiers, delta, start=None, cancel=False):
        from PyQt5.QtCore import Qt, QPoint, QEvent
        from PyQt5.QtGui import QMouseEvent
        from PyQt5.QtTest import QTest
        self.app.processEvents()
        v = w.view
        if start is None:
            start = v.project(w.sim.origin).toPoint()
        before = w.sim.data.geom_xpos.copy()
        history_size = len(w.undo)
        QTest.mousePress(v, button, modifiers, pos=start)
        self.assertIsNotNone(v.drag)
        for step in (1, 2, 3):
            end = start+QPoint(*delta)*step/3
            self.app.sendEvent(v, QMouseEvent(QEvent.MouseMove, end, Qt.NoButton, button, modifiers))
            self.app.processEvents()
        self.assertFalse(w.inspector.dirty)
        self.assertEqual(len(w.undo), history_size)
        np.testing.assert_array_equal(w.sim.data.geom_xpos, before)
        rendered = v.drawing.geom_xpos.copy(), v.drawing.geom_xmat.copy()
        if cancel:
            QTest.keyClick(v, Qt.Key_Escape)
        QTest.mouseRelease(v, button, modifiers, pos=end)
        self.app.processEvents()
        self.assertIsNone(v.drag)
        self.assertEqual(len(w.undo), history_size + int(not cancel))
        if not cancel:
            np.testing.assert_allclose(w.sim.data.geom_xpos, rendered[0], atol=1e-9)
            np.testing.assert_allclose(w.sim.data.geom_xmat, rendered[1], atol=1e-9)
        else:
            np.testing.assert_array_equal(w.sim.data.geom_xpos, before)

    def test_direct_move_rotate_cancel_undo_redo_and_child(self):
        from PyQt5.QtTest import QTest
        from PyQt5.QtCore import Qt
        w = self.drag_window("grip")
        self.assertEqual(w.view.mode, "free")
        QTest.mouseClick(w.view, Qt.LeftButton, pos=w.view.project(w.sim.origin).toPoint())
        self.assertFalse(w.undo_button.isEnabled())
        self.gesture(w, Qt.LeftButton, Qt.ShiftModifier, (0, -54))
        elevated = w.sim.origin.copy()
        np.testing.assert_allclose(elevated[:2], 0)
        self.assertGreater(elevated[2], .04)
        self.gesture(w, Qt.LeftButton, Qt.ControlModifier, (20, 13))
        self.assertAlmostEqual(w.sim.origin[2], elevated[2])
        self.assertGreater(np.linalg.norm(w.sim.origin[:2]), .001)
        self.gesture(w, Qt.RightButton, Qt.NoModifier, (28, 16))
        rotated = w.sim.data.xquat[w.sim.ids[5]].copy()
        self.assertGreater(np.linalg.norm(rotated[1:]), .05)
        self.gesture(w, Qt.LeftButton, Qt.NoModifier, (32, 12), cancel=True)
        QTest.keyClick(w.view, Qt.Key_Z, Qt.ControlModifier)
        self.app.processEvents()
        np.testing.assert_allclose(w.sim.data.xquat[w.sim.ids[5]], [1, 0, 0, 0])
        self.assertTrue(w.redo_button.isEnabled())
        w.redo_button.click()
        np.testing.assert_allclose(w.sim.data.xquat[w.sim.ids[5]], rotated)
        w.undo_button.click()
        w.undo_button.click()
        np.testing.assert_allclose(w.sim.origin, elevated)
        w.undo_button.click()
        self.app.processEvents()
        # Pick the driven jaw directly. Its rigid pad must move in both preview and solve.
        start = w.view.project(w.sim.data.xpos[w.sim.ids[1]]).toPoint()
        self.gesture(w, Qt.RightButton, Qt.ShiftModifier, (17, 0), start=start)
        self.assertEqual(w.sim.selected, 1)
        self.assertNotEqual(w.sim.design.parts[2].pos, (-44, 0, 23))
        self.assertFalse(w.redo_button.isEnabled())
        w.backward()
        np.testing.assert_allclose(w.sim.design.parts[2].pos, (-44, 0, 23))

    def test_start_from_placement_force_pause_and_reset(self):
        from PyQt5.QtCore import Qt
        w = self.drag_window("drop")
        self.gesture(w, Qt.LeftButton, Qt.ShiftModifier, (0, -22))
        start = w.sim.origin.copy()
        w.stop.setChecked(True)
        w.play.click()
        self.assertTrue(w.timer.isActive())
        self.assertEqual(w.view.mode, "camera")
        np.testing.assert_allclose(w.sim.origin, start)
        for _ in range(20):
            w.previous -= .08
            w.tick()
            if not w.timer.isActive():
                break
        self.assertFalse(w.timer.isActive())
        self.assertGreater(w.sim.data.time, .096)
        self.assertGreater(w.sim.load.force[2], 5.)
        self.assertEqual(w.touching, {0, 1})
        self.assertIn("●", w.tree.item(0).text())
        self.assertIn("继续仿真", w.play.text())
        w.stop.setChecked(False)
        w.sim.advance(600)
        w.refresh()
        self.assertIn("4.905", w.loads.norm.text())
        w.select(0)
        self.assertAlmostEqual(w.sim.load.force[2], -4.905, delta=1e-5)
        w.reset()
        self.assertEqual(w.view.mode, "free")
        self.assertFalse(w.touching)
        self.assertEqual(w.sim.peak, 0)
        np.testing.assert_allclose(w.sim.data.xpos[w.sim.ids[1]], start)
        w.backward()
        self.assertAlmostEqual(w.sim.origin[2], .06)

    def test_drag_fixed_base_and_axis_handles(self):
        from PyQt5.QtCore import Qt
        w = self.drag_window("drop")
        v = w.view
        start = v.project(np.array([.035, -.02, 0.])).toPoint()
        self.gesture(w, Qt.LeftButton, Qt.NoModifier, (14, 10), start=start)
        self.assertEqual(w.sim.selected, 0)
        self.assertEqual(w.sim.design.parts[0].mode, "fixed")
        self.assertGreater(np.linalg.norm(w.sim.origin[:2]), .001)
        w.mode("move")
        self.app.processEvents()
        before = w.sim.origin.copy()
        a, b, *_ = v.segments[0]
        self.gesture(w, Qt.LeftButton, Qt.NoModifier, (12, 0), start=((a+b)/2).toPoint())
        self.assertGreater(w.sim.origin[0], before[0])
        np.testing.assert_allclose(w.sim.origin[1:], before[1:])
        w.mode("rotate")
        self.app.processEvents()
        tip, axis, direction, _ = v.handles[2]
        self.gesture(w, Qt.LeftButton, Qt.NoModifier,
                     (round(direction.x()*20), round(direction.y()*20)), start=tip.toPoint())
        self.assertGreater(abs(w.sim.design.parts[0].angles[2]), .1)
