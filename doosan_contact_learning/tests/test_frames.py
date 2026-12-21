import math
import unittest
from xml.etree import ElementTree as ET

import mujoco
import numpy as np

from contact_sim.frames import (
    SI_UNITS, TaskFrame, insertion_frame, measure_insertion, validate_units,
)
from contact_sim.geometry import model_xml


class TaskFrameTests(unittest.TestCase):
    def test_entry_origin_and_right_handed_axes(self):
        frame = insertion_frame()
        np.testing.assert_allclose(frame.point_to_task((0, 0, 0.005)), (0, 0, 0))
        np.testing.assert_allclose(frame.point_to_world((0, 0, 0)), (0, 0, 0.005))
        x, y, z = [frame.vector_to_world(axis) for axis in np.eye(3)]
        np.testing.assert_allclose(x, (1, 0, 0))
        np.testing.assert_allclose(y, (0, -1, 0))
        np.testing.assert_allclose(z, (0, 0, -1))
        np.testing.assert_allclose(np.cross(x, y), z)

    def test_task_z_agrees_with_tip_depth(self):
        for entry in (0.005, 0.003):
            frame = insertion_frame(entry_z_m=entry)
            for z_mm in (20, 17, 12, 0, -5):
                pose = measure_insertion((0.0002, -0.0001, z_mm / 1000), entry_z_m=entry)
                np.testing.assert_allclose(frame.point_to_task(pose.tip_world_m),
                                           (0.0002, 0.0001, pose.depth_m), atol=1e-15)
        tip = measure_insertion((0, 0, 0.017)).tip_world_m
        self.assertEqual(insertion_frame().point_to_task(tip)[2], 0.0)

    def test_tilted_frame_known_answer_and_round_trip(self):
        # A sloped path advances along (0, 3, 4). The X hint includes a Z component.
        frame = TaskFrame((0.1, -0.2, 0.3), advance_world=(0, 3, 4),
                          x_hint_world=(2, 3, 4))
        np.testing.assert_allclose(frame.vector_to_world((1, 2, 3)), (1, 3.4, 1.2))
        np.testing.assert_allclose(frame.point_to_world((1, 2, 3)), (1.1, 3.2, 1.5))
        np.testing.assert_allclose(frame.point_to_task((1.1, 3.2, 1.5)), (1, 2, 3))
        for v in np.random.default_rng(42).normal(size=(100, 3)):
            np.testing.assert_allclose(frame.point_to_world(frame.point_to_task(v)), v,
                                       rtol=0, atol=1e-12)
            np.testing.assert_allclose(frame.vector_to_task(frame.vector_to_world(v)), v,
                                       rtol=0, atol=1e-12)

    def test_against_mujoco_quaternion_rotation(self):
        rng = np.random.default_rng(20261221)
        for _ in range(100):
            quat = rng.normal(size=4)
            quat /= np.linalg.norm(quat)
            origin, point = rng.normal(size=(2, 3))
            x, z, rotated = np.empty((3, 3))
            mujoco.mju_rotVecQuat(x, np.array([1., 0., 0.]), quat)
            mujoco.mju_rotVecQuat(z, np.array([0., 0., 1.]), quat)
            mujoco.mju_rotVecQuat(rotated, point, quat)
            frame = TaskFrame(origin, advance_world=z, x_hint_world=x)
            np.testing.assert_allclose(frame.vector_to_world(point), rotated, rtol=0, atol=1e-12)
            np.testing.assert_allclose(frame.point_to_task(origin + rotated), point,
                                       rtol=0, atol=1e-12)

    def test_force_sign_and_side_load(self):
        frame = insertion_frame()
        np.testing.assert_allclose(frame.vector_to_task((-3, 4, 12)), (-3, -4, -12))
        self.assertEqual(frame.force_components((-3, 4, 12)), (12, 5))
        self.assertEqual(frame.force_components((0, 0, -2)), (-2, 0))
        tilted = TaskFrame((1, 2, 3), advance_world=(0, 3, 4), x_hint_world=(1, 0, 0))
        np.testing.assert_allclose(tilted.force_components((2, -3, -4)), (5, 2))

    def test_reject_degenerate_axes(self):
        for advance, hint in [((0, 0, 0), (1, 0, 0)), ((0, 0, 1), (0, 0, 0)),
                              ((0, 0, 1), (0, 0, -1)), ((0, 0, 1), (1e-13, 0, 1)),
                              ((0, math.nan, 1), (1, 0, 0))]:
            with self.subTest(advance=advance, hint=hint), self.assertRaises(ValueError):
                TaskFrame((0, 0, 0), advance_world=advance, x_hint_world=hint)

    def test_reject_bad_coordinates(self):
        frame = insertion_frame()
        for invalid in [(0, 1), (0, 0, 0, 0), [[0], [1], [2]], "123",
                        (0, math.inf, 1), (math.nan, 0, 1), (0, 0, -math.inf)]:
            for fn in (frame.point_to_task, frame.point_to_world, frame.vector_to_task,
                       frame.vector_to_world, frame.force_components, measure_insertion):
                with self.subTest(fn=fn, invalid=invalid), self.assertRaises(ValueError):
                    fn(invalid)
        with self.assertRaises(ValueError):
            insertion_frame(entry_z_m=math.inf)

    def test_require_complete_si_units(self):
        validate_units(dict(length="m", time="s", angle="rad", force="N", torque="N·m"))
        for name, unit in dict(length="mm", time="ms", angle="deg", force="kN",
                               torque="N·mm").items():
            with self.subTest(name=name), self.assertRaisesRegex(ValueError, name):
                validate_units({**SI_UNITS, name: unit})
        with self.assertRaises(ValueError):
            validate_units({"length": "m"})
        with self.assertRaises(ValueError):
            validate_units({**SI_UNITS, "position": "mm"})


class InsertionTests(unittest.TestCase):
    def test_reference_heights(self):
        for center_mm, tip_mm, depth_mm in [(20, 8, -3), (17, 5, 0), (12, 0, 5)]:
            with self.subTest(center_mm=center_mm):
                pose = measure_insertion((0, 0, center_mm / 1000))
                self.assertAlmostEqual(pose.tip_world_m[2], tip_mm / 1000)
                self.assertAlmostEqual(pose.depth_m, depth_mm / 1000)
                if depth_mm == 0:
                    self.assertEqual(pose.depth_m, 0.0)

    def test_negative_world_z_advances_without_clipping(self):
        depths = [measure_insertion((0, 0, z)).depth_m
                  for z in (0.017001, 0.017, 0.016999)]
        self.assertAlmostEqual(depths[0], -1e-6)
        self.assertAlmostEqual(depths[2], 1e-6)
        self.assertLess(depths[0], depths[1])
        self.assertLess(depths[1], depths[2])

    def test_offset_does_not_change_axial_depth(self):
        pose = measure_insertion((0.0006, -0.0001, 0.012))
        self.assertEqual(pose.tip_world_m[:2], (0.0006, -0.0001))
        self.assertAlmostEqual(pose.depth_m, 0.005)

    def test_other_fixture_dimensions(self):
        pose = measure_insertion((0, 0, 0.030), half_length_m=0.025, entry_z_m=0.003)
        self.assertAlmostEqual(pose.tip_world_m[2], 0.005)
        self.assertAlmostEqual(pose.depth_m, -0.002)

    def test_invalid_geometry(self):
        for value in (math.nan, math.inf, -math.inf):
            with self.assertRaises(ValueError):
                measure_insertion((0, value, 0))
            with self.assertRaises(ValueError):
                measure_insertion((0, 0, 0), entry_z_m=value)
        for length in (0, -0.012, math.inf, math.nan):
            with self.assertRaises(ValueError):
                measure_insertion((0, 0, 0), half_length_m=length)

    def test_against_mujoco_tip_site(self):
        # Attach a marker to a test-only copy of the cylinder's lower face.
        root = ET.fromstring(model_xml())
        peg = root.find("./worldbody/body[@name='peg']")
        half_length = float(peg.find("geom").get("size").split()[1])
        ET.SubElement(peg, "site", name="tip", pos=f"0 0 {-half_length}")
        model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        data = mujoco.MjData(model)
        for mm in range(-20, 21):
            with self.subTest(center_mm=mm):
                data.qpos[:] = (0.0002, -0.0001, mm / 1000)
                mujoco.mj_forward(model, data)
                pose = measure_insertion(data.geom("peg").xpos)
                tip = data.site("tip").xpos
                entry_z = data.geom("wall_0").xpos[2] + model.geom("wall_0").size[2]
                for actual, expected in zip(pose.tip_world_m, tip):
                    self.assertAlmostEqual(actual, expected, delta=1e-12)
                self.assertAlmostEqual(pose.depth_m, entry_z - tip[2], delta=1e-12)
