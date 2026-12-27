from inspect import signature
import unittest

import numpy as np

from Gemini.sprint1.src.a2_geometry import FIXTURES
from Gemini.sprint1.src.a3_theorem import (Band, EPS_F, EPS_TAU, TILT, annulus_distance,
                                           bands, bearing, boundary_distance, clipped,
                                           estimate, invert, polygon_distance, separate, wrap)


def wrench(r, force):
    return np.r_[force, np.cross(r, force)*.001]


class Bounds(unittest.TestCase):
    def test_units_sign_and_height_force_coupling(self):
        r = np.array([12., -16., -19.7])
        f = np.array([-.4, .3, 3.])
        w = wrench(r, f)
        np.testing.assert_allclose(invert(w, r[2]), r[:2])
        np.testing.assert_allclose(invert(w)-r[:2], (-20-r[2])*f[:2]/3)
        bound = estimate(w, Band(19., 25.))
        self.assertAlmostEqual(bound.rho, (10+45*.15+25*np.sin(TILT)*(.5+.15))/3)
        self.assertAlmostEqual(bound.alpha, np.rad2deg(np.arcsin(bound.rho/19)))
        self.assertAlmostEqual(estimate(w, Band(19., 25.), False).rho, (10+45*.15)/3)

    def test_low_fz_and_angular_domain(self):
        for z in (-1., 0., EPS_F):
            with self.assertRaises(ValueError):
                estimate(np.array([0., 0., z, 0., 0., 0.]), Band(24., 26.))
        w = wrench([25., 0., -20.], [0., 0., 1.])
        rho = estimate(w, Band(10, 25), False).rho
        self.assertIsNone(estimate(w, Band(rho, 25), False).alpha)
        self.assertIsNotNone(estimate(w, Band(rho+.001, 25), False).alpha)
        with self.assertRaises(ValueError):
            bearing([0., 0.])

    def test_wrap_across_cut_and_outer_sign(self):
        self.assertEqual(wrap(179-(-179)), -2)
        self.assertEqual(wrap(-179-179), 2)
        self.assertEqual(wrap(180), -180)
        self.assertEqual(wrap(bearing([1., 0.])+180-bearing([-1., 0.])), 0.)

    def test_seeded_single_contact_inequality_under_bounded_vector_noise(self):
        rng = np.random.default_rng(1234)
        b = Band(24., 28.)
        for _ in range(400):
            angle = rng.uniform(-np.pi, np.pi)
            xy = rng.uniform(b.lo, b.hi)*np.array([np.cos(angle), np.sin(angle)])
            r = np.r_[xy, b.z+rng.uniform(-1, 1)*b.hi*np.sin(TILT)]
            f = np.r_[rng.uniform(-.3, .3, 2), rng.uniform(.45, 8.)]
            noise = rng.normal(size=(2, 3))
            noise /= np.linalg.norm(noise, axis=1)[:, None]
            sample = wrench(r, f)+np.r_[noise[0]*EPS_F, noise[1]*EPS_TAU]
            result = estimate(sample, b)
            self.assertLessEqual(np.linalg.norm(xy-result.xy), result.rho)
            if result.alpha is not None:
                self.assertLessEqual(abs(wrap(bearing(xy)-bearing(result.xy))), result.alpha)


class ModesAndGeometry(unittest.TestCase):
    def test_annulus_distance_including_nonzero_height_shift(self):
        a, b = Band(2., 3.), Band(7., 9.)
        for d, gap in ((0, 4), (2, 2), (4, 0), (5, 0), (12, 0), (14, 2)):
            self.assertAlmostEqual(annulus_distance(a, b, [d, 0.]), gap)
        p, q = Band(2., 3., -10.), Band(7., 9., -20.)
        w = wrench([2.5, 0., -10.], [2., 0., 10.])
        self.assertAlmostEqual(separate(w, p, q)["mode_distance_mm"], 2.)
        np.testing.assert_allclose(invert(w, p.z)-invert(w, q.z), [2., 0.])

    def test_strict_test_both_labels_empty_and_nonseparation(self):
        self.assertEqual(list(signature(separate).parameters), ["w", "post", "rim"])
        post, rim = Band(24., 26.), Band(35., 40.)
        for radius, expected in ((25., "post"), (38., "rim"), (8., "empty")):
            w = wrench([radius, 0., -20.], [0., 0., 10.])
            self.assertEqual(separate(w, post, rim)["mode_result"], expected)
        w = wrench([38., 0., -20.], [0., 0., 1.])
        self.assertEqual(separate(w, post, rim)["mode_result"], "overlap")

    def test_separation_equality_is_not_strict(self):
        band = Band(10, 20)
        w = wrench([10., 0., -20.], [0., 0., 8.])
        # Fix the upper radius, then put the lower edge at the sum of radii.
        rho_sum = estimate(w, band).rho+estimate(w, Band(30, 40)).rho
        other = Band(20+rho_sum, 40)
        result = separate(w, band, other)
        self.assertAlmostEqual(result["separation_margin_mm"], 0., places=12)
        self.assertEqual(result["mode_result"], "overlap")

    def test_clip_empty_edges_and_outside_distance(self):
        square = np.array([[0., 0.], [1., 0.], [1., 1.], [0., 1.]])
        self.assertEqual(polygon_distance(square, [.5, .5]), 0.)
        self.assertAlmostEqual(polygon_distance(square, [2., 2.]), np.sqrt(2))
        self.assertEqual(polygon_distance(clipped(square, [1., 0.], 2.), [.5, 0.]), np.inf)
        self.assertAlmostEqual(polygon_distance(clipped(square, [1., 0.], 1.), [.5, .5]), .5)

    def test_state_backprojection_depends_on_translation_yaw_and_cut(self):
        cut = FIXTURES[-1]
        self.assertTrue(np.isinf(boundary_distance(cut, [30, 0], np.zeros(2), 0.)))
        self.assertEqual(boundary_distance(cut, [30, 0], np.array([2., 0.]), 0.), 0.)
        self.assertGreater(boundary_distance(cut, [30, 18], np.array([2., 0.]), 0.), 5.)
        self.assertGreater(boundary_distance(cut, [30, 0], np.array([2., 0.]), 90.), 10.)
        with self.assertRaises(ValueError):
            boundary_distance(FIXTURES[0], [1, 0], np.zeros(2), 0.)
        self.assertEqual(set(bands(FIXTURES[6])), {"post", "rim"})
