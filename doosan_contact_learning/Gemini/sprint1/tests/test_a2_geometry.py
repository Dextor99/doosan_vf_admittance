from types import SimpleNamespace
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from assembly_lab.physics import Simulation
from Gemini.sprint1.src.a2_geometry import (CUT, FIXTURES, design, endpoints, geometry,
                                            score, solids, tolerance, walls)
from Gemini.sprint1.src.analyze_a2 import angles


class Fixtures(unittest.TestCase):
    def test_native_six_dof_with_only_requested_constraints(self):
        self.assertEqual(len({f.key for f in FIXTURES}), 10)
        for f in FIXTURES:
            d = design(f, (0.,)*5, 1.)
            sim = Simulation(d)
            self.assertEqual(sim.model.nv, 6)
            self.assertEqual(sim.dt, .0005)
            self.assertEqual(d.contact_ms, 1.)
            self.assertEqual((d.parts[-1].stiffness, d.parts[-1].angular_k), (4., 12.))
            shapes = [p.shape for p in d.parts[1:-1]]
            self.assertEqual(shapes.count("cylinder"), int(f.inner is not None))
            self.assertEqual(shapes.count("rim"), int(f.outer is not None and not f.cut))
            self.assertEqual(shapes.count("profile"), 5 if f.cut else 0)

    def test_faceted_hole_and_absent_margins(self):
        for f in FIXTURES:
            outer, post, depth = geometry(f, np.array([[0, 0, 20]]), np.eye(3)[None])
            self.assertEqual(depth, 0.)
            if f.inner is None:
                self.assertIsNone(post)
            else:
                _, bore, pillar = solids(f)
                self.assertEqual((len(bore), len(pillar)), (48, 3*64))
                self.assertAlmostEqual(post, 25*np.cos(np.pi/48)-(25-f.inner), delta=1e-5)
            if f.outer is None:
                self.assertIsNone(outer)
            else:
                self.assertAlmostEqual(outer, f.outer, places=4)

    def test_cut_face_is_active_and_worst_pose_wins(self):
        f = FIXTURES[-1]
        self.assertEqual(set(CUT), {(-30, -18), (30, -18), (30, 8), (20, 18), (-30, 18)})
        n, b = walls(f)
        np.testing.assert_allclose(n[2], np.ones(2)/np.sqrt(2))
        self.assertAlmostEqual(b[2], 38/np.sqrt(2)+.6)
        xyz = np.array([[0., 0., 20.], [*.56*n[2], 20.], [0., 0., 20.]])
        outer, _, _ = geometry(f, xyz, np.repeat(np.eye(3)[None], 3, axis=0))
        self.assertAlmostEqual(outer, .04)
        self.assertLess(outer, tolerance(f.outer))

    def test_tilt_affects_bottom_depth_and_clearance(self):
        rot = Rotation.from_euler("x", [4], degrees=True).as_matrix()
        outer, _, depth = geometry(FIXTURES[-1], np.array([[0, 0, 20]]), rot)
        self.assertGreater(depth, 1.)
        self.assertLess(outer, 0.)

    def test_yaw_bounds_respect_actual_symmetry(self):
        np.testing.assert_allclose(angles(FIXTURES[3]), [-5.201, 5.201], atol=.001)
        lo, hi = angles(FIXTURES[8])
        self.assertLess(lo, -2.)
        self.assertGreater(hi, -lo+.4)


class Endpoints(unittest.TestCase):
    def setUp(self):
        self.row = dict(stop="", release_step=300, steps=600, peak_force_N=12.,
                        peak_moment_Nm=.5, min_floor_N=.10001, slip_mm=1., depth_error_mm=1.,
                        side_peak_N=0., c_in_mm=3., c_out_mm=.8,
                        min_outer_margin_mm=.05, min_post_margin_mm=.1)

    def test_physical_failure_blocks_both_other_endpoints(self):
        self.assertTrue(all(endpoints(self.row).values()))
        for key, value in (("stop", "timeout"), ("stop", "load"), ("release_step", 0),
                           ("steps", 599), ("peak_force_N", 12.01), ("peak_moment_Nm", .501),
                           ("slip_mm", 1.01), ("depth_error_mm", 1.01), ("min_floor_N", .1)):
            self.assertFalse(any(endpoints(dict(self.row, **{key: value})).values()), key)

    def test_no_load_and_fixture_reserve_are_separate(self):
        self.assertEqual([tolerance(c) for c in (None, .6, .99, 1., 1.2)], [None, .05, .05, .1, .1])
        for key, value in (("min_post_margin_mm", .099), ("min_outer_margin_mm", .0499)):
            result = endpoints(dict(self.row, **{key: value}))
            self.assertTrue(result["no_side_load_seated"])
            self.assertFalse(result["fixture_strict_ok"])
        result = endpoints(dict(self.row, side_peak_N=1e-12))
        self.assertFalse(result["no_side_load_seated"])
        self.assertTrue(result["fixture_strict_ok"])

    def test_pre_load_window_and_post_geometry_include_boundary_samples(self):
        def row(x=0., side=0.):
            return [0., "", x, 0., 20., 1., 0., 0., 0., 0., 0., 0., 1., 1., 0., 0., 0.,
                    {0: (0., 0., 1., 1.), 1: (0., 0., 0., side)}]
        history = [row(side=2.)]+[row()]*600
        sim = SimpleNamespace(history=history, peak=1., dt=.0005,
                              design=SimpleNamespace(parts=[SimpleNamespace(release_s=.15)]))
        f = FIXTURES[-1]
        history[-1] = row(.56, 3.)
        result = score(sim, f, "")
        self.assertTrue(result["no_side_load_seated"])
        self.assertFalse(result["fixture_strict_ok"])
        self.assertAlmostEqual(result["slip_mm"], .56)
        history[1] = row(side=.02)
        self.assertFalse(score(sim, f, "")["no_side_load_seated"])
