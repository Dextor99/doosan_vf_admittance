from dataclasses import replace
from math import pi
import unittest

import numpy as np
from numpy.testing import assert_allclose

from contact_sim.frames import insertion_frame
from contact_sim.wrench import Wrench
from experiments.local_actions import frames, probes
from tasks import local
from tasks.interfaces import Observation, propose, rank, execute, screen
from tasks.task import describe


class LocalTests(unittest.TestCase):
    def test_single_axes_and_nonzero_origin(self):
        mapping = frames()
        assert_allclose(local.axes(mapping["peg"]), np.diag([1, -1, -1]))
        assert_allclose(local.axes(mapping["placement"]), [[0, 1, 0], [1, 0, 0], [0, 0, -1]])
        for frame in mapping.values():
            r = local.axes(frame)
            assert_allclose(r.T @ r, np.eye(3), atol=1e-14)
            self.assertAlmostEqual(np.linalg.det(r), 1)
            for axis in np.eye(6):
                world = local.to_world(frame, axis)
                assert_allclose(local.to_local(frame, world), axis, atol=1e-14)
                point = frame.point_to_world(axis[:3])
                assert_allclose(frame.point_to_task(point), axis[:3], atol=1e-14)
                assert_allclose(point-frame.point_to_world([0]*3), world[:3], atol=1e-14)

    def test_left_rotation_fixed_center_and_inverse(self):
        frame = insertion_frame()
        initial = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        center = [.1, .2, .3]
        delta = [0, 0, 0, pi/2, 0, 0]
        p, r = local.apply_probe(frame, center, initial, delta)
        assert_allclose(p, center)
        # World X rotation takes initial tool X (+Y) to +Z. Right multiplication leaves +Y.
        assert_allclose(r[:, 0], [0, 0, 1], atol=1e-14)
        _, back = local.apply_probe(frame, p, r, -np.array(delta))
        assert_allclose(back, initial, atol=1e-14)
        _, rz = local.apply_probe(frame, p, np.eye(3), (0, 0, 0, 0, 0, pi/2))
        assert_allclose(rz[:, 0], [0, -1, 0], atol=1e-14)
        with self.assertRaises(ValueError):
            local.apply_probe(frame, p, -np.eye(3), delta)

    def test_surface_projection_and_discontinuity(self):
        def make(t, n=(0, 0, -1), previous=None):
            return local.surface_frame((0, 0, 0), t, n, nominal_inward=(0, 0, -1),
                                       previous=previous)
        first = make((2, 0, 1))
        assert_allclose(local.axes(first), np.diag([1, -1, -1]))
        make((1, .05, 0), previous=first)
        for tangent in [(0, 0, 0), (0, 0, 1), (1e-12, 0, -1)]:
            with self.assertRaises(ValueError):
                make(tangent)
        with self.assertRaisesRegex(ValueError, "normal flip"):
            make((1, 0, 0), (0, 0, 1))
        for tangent in [(0, 1, 0), (-1, 0, 0)]:
            with self.assertRaisesRegex(ValueError, "jump"):
                make(tangent, previous=first)

    def test_symmetry_is_explicit(self):
        self.assertAlmostEqual(abs(local.yaw_error_rad(pi, 0)), pi)
        self.assertAlmostEqual(local.yaw_error_rad(pi, 0, 2), 0)
        self.assertAlmostEqual(local.yaw_error_rad(pi+.01, 0, 2), .01)
        self.assertAlmostEqual(local.yaw_error_rad(-pi+.01, pi-.01), .02)
        for order in (True, 0, -1, 1.5):
            with self.assertRaises(ValueError):
                local.yaw_error_rad(0, 0, order)

    def test_v1_scale_mask_and_six_components(self):
        for key in frames():
            task = describe(key)
            a = (1., -.5, .25, 0., 0., 0.)
            delta = local.restore(task, a)
            assert_allclose(delta, np.array(a)*task.scale_m)
            assert_allclose(local.normalize(task, delta), a)
            for bad in [a[:3], (*a[:5], .01), (float("nan"), *a[1:])]:
                for operation in [local.restore, local.normalize]:
                    with self.assertRaises(ValueError):
                        operation(task, bad)
            for change in [dict(scale_m=0), dict(scale_rad=1), dict(dof_mask=(1,)*6)]:
                with self.assertRaises(ValueError):
                    local.restore(replace(task, **change), a)

    def test_mask_at_proposal_and_execution(self):
        task = describe("peg")
        obs = Observation(task.frame, task.reference_point, (0,)*3, (0,)*3, ((0,)*6,),
                          (0,), (0,)*3, (0,)*3, (0,)*3, 0)
        bad = replace(task, dof_mask=(1,)*6)
        with self.assertRaises(ValueError):
            propose(bad, obs)
        checked = screen(task, obs, propose(task, obs), "fixture_step_v1", "fixture_cal_v1")
        with self.assertRaises(ValueError):
            execute(replace(checked, task=bad), rank(checked))

    def test_signed_arm_and_couple(self):
        self.assertEqual(len(probes()["expected_rejections"]), 4)
        for frame in frames().values():
            for sign in (1, -1):
                old, new = (.01, 0, 0), (0, 0, 0)
                for load in [Wrench((0, sign*2, 0), (0, 0, 0)),
                             Wrench((0, 0, 0), (.04, .02, -.01))]:
                    shifted = local.local_wrench(frame, load, old, new)
                    back = local.world_wrench(frame, shifted, new, old)
                    assert_allclose(back.force, load.force, atol=1e-14)
                    assert_allclose(back.moment, load.moment, atol=1e-14)
                    if not load.force.any():
                        assert_allclose(shifted.moment, frame.vector_to_task(load.moment))

    def test_mirror_force_is_polar_moment_is_axial(self):
        frame = insertion_frame()
        mirror = np.diag([-1, 1, 1])
        arm = np.array([.01, .02, .03])
        f, m = np.array([1., 2., -4.]), np.array([.01, .02, .03])
        a = local.local_wrench(frame, Wrench(f, m), arm, [0]*3)
        b = local.local_wrench(frame, Wrench(mirror@f, -mirror@m), mirror@arm, [0]*3)
        assert_allclose(b.force, mirror@a.force)
        assert_allclose(b.moment, -mirror@a.moment)
