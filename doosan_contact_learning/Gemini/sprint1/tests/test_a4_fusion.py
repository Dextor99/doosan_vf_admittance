from dataclasses import replace
from inspect import signature
import unittest

import numpy as np

from Gemini.sprint1.src.a2_geometry import FIXTURES
from Gemini.sprint1.src.a3_theorem import boundary_distance, polygon_distance
from Gemini.sprint1.src.a4_baselines import baseline, inversion, modes
from Gemini.sprint1.src.a4_protocol import (CONSERVATIVE, D13, METHODS, PURE, SensorInput)
from Gemini.sprint1.src.continuous_fusion import (Piece, common_lp, cut, decide, domain, envelope,
                                                 optimize, phase, post_patch, project, rotation,
                                                 vertices, yaw_support)


def observed(f=FIXTURES[4], **kw):
    # 4 N at local (31,0,-20) mm on the right rim.
    return replace(SensorInput(f, None, (3., 0., 0.), 4., 3., 40., (0., 0., 4., 0., -.124, 0.),
                               CONSERVATIVE), **kw)


class GeometryTests(unittest.TestCase):
    def test_input_boundary_has_no_truth_or_extra_frame(self):
        self.assertEqual(tuple(SensorInput.__dataclass_fields__),
                         ("fixture", "post_height", "camera", "radius", "yaw_error", "z", "wrench", "budget"))
        self.assertEqual(list(signature(decide).parameters), ["obs", "cap", "source"])
        self.assertEqual(list(signature(project).parameters), ["obs", "source"])

    def test_height_filters_before_mode_intersection(self):
        obs = observed(D13, post_height=30.)
        self.assertEqual(modes(obs), ("post", "rim"))
        self.assertEqual(modes(replace(obs, z=41.5)), ("post", "rim"))
        self.assertEqual(modes(replace(obs, z=42.)), ("post",))
        self.assertEqual(modes(replace(obs, z=53.)), ())
        self.assertEqual(modes(observed()), ("rim",))

    def test_no_division_for_low_fz_and_no_false_precision(self):
        obs = observed(wrench=(.5, .5, .15, .02, .03, .04))
        self.assertEqual(inversion(obs, "rim"), (None, None))
        np.testing.assert_array_equal(project(obs)[0].polygon, domain(obs, True)[0])

    def test_baseline_permissions_weights_and_clip(self):
        obs = observed(camera=(12., -5., 14.))
        self.assertAlmostEqual(np.linalg.norm(baseline(METHODS[0], obs)["action"][:2]), 8.)
        x = baseline(METHODS[1], obs)["action"]
        np.testing.assert_allclose(x, [-3.75, 0., -10.])
        self.assertEqual(baseline(PURE, obs)["action"], baseline(PURE, observed())["action"])
        self.assertEqual(baseline(PURE, obs)["action"][2], 0.)
        a = np.array(baseline(METHODS[0], obs)["action"])
        b = np.array(x)
        np.testing.assert_allclose(baseline(METHODS[2], obs)["action"], (a+b)/2)
        rho = inversion(obs, "rim")[1]
        np.testing.assert_allclose(baseline(METHODS[3], obs)["action"], (rho*a+obs.radius*b)/(rho+obs.radius))

    def test_vision_mask_and_force_mask_are_independent(self):
        a = observed()
        b = replace(a, camera=(-2., 1., -4.))
        c = replace(a, wrench=(0., 0., 4., 0., .12, 0.))
        for source, altered in (("force", b), ("vision", c)):
            one, two = project(a, source), project(altered, source)
            self.assertEqual(len(one), len(two))
            for p, q in zip(one, two):
                self.assertEqual((p.lo, p.hi), (q.lo, q.hi))
                np.testing.assert_array_equal(p.polygon, q.polygon)

    def test_rim_projection_contains_a3_boundary_witnesses(self):
        for f in (FIXTURES[4], FIXTURES[9]):
            obs = observed(f)
            xy, rho = inversion(obs, "rim")
            pieces = project(obs)
            checked = 0
            for theta in (-3., -.33, 1., 2.75, 3.):
                for t in (np.array([3., .2]), np.array([4., -1.]), np.array([1., 2.])):
                    if boundary_distance(f, xy, t, theta) <= rho:
                        checked += 1
                        self.assertTrue(any(p.lo <= theta <= p.hi and
                                            polygon_distance(p.polygon, t) < 1e-7 for p in pieces))
            self.assertGreater(checked, 0)

    def test_post_projection_does_not_exclude_constructive_contacts(self):
        from Gemini.sprint1.src.a3_theorem import bands
        obs = observed(D13, post_height=30.)
        base = domain(obs, False)[0]
        for a in np.arange(0., 360., 15.):
            q = np.array([25., 0.])@rotation(a)
            t = -.16*q
            poly = post_patch(base, q+[.4, -.3], .5, bands(D13)["post"], 22.)
            self.assertAlmostEqual(polygon_distance(poly, t), 0., places=7)

    def test_yaw_support_finds_interior_extremum(self):
        v, n = np.array([[20., 0.]]), np.array([[1., 0.]])
        val = yaw_support(v, n, np.array([-1., 1.]), np.array([1., 3.]))
        np.testing.assert_allclose(val[:, 0], [20., 20*np.cos(np.deg2rad(1))])

    def test_tangent_and_empty_half_planes(self):
        square = np.array([[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]])
        self.assertEqual(len(cut(square, [1., 0.], -2.)), 0)
        self.assertTrue(np.allclose(cut(square, [1., 0.], -1.)[:, 0], -1.))


class ConvexTests(unittest.TestCase):
    def test_joint_support_is_union_not_best_mode(self):
        n = np.vstack([np.eye(2), -np.eye(2)])
        p = Piece("post", 0., 0., np.array([[3., 0.]]))
        q = Piece("rim", 0., 0., np.array([[-3., 0.]]))
        for part in (p, q):
            ans, _, _ = common_lp(n, np.ones(4), part.polygon)
            self.assertGreater(ans[2], 0)
        ans, _, _ = common_lp(n, np.ones(4), envelope([p, q])[0])
        self.assertAlmostEqual(ans[2], -2.)
        self.assertAlmostEqual(ans[0], 0.)
        result = optimize(FIXTURES[4], [p, q], .5, np.zeros(3))
        self.assertEqual(result["reason"], "uncertainty")

    def test_stroke_is_enforced_and_secondary_objective_projects(self):
        n = np.vstack([np.eye(2), -np.eye(2)])
        points = np.array([[10., 0.]])
        u, _, _ = common_lp(n, np.ones(4), points)
        self.assertAlmostEqual(u[0], -8.)
        self.assertLessEqual(np.linalg.norm(u[:2]), 8.000001)
        self.assertLess(u[2], 0)
        result = optimize(FIXTURES[4], [Piece("rim", 0., 0., points)], 0, np.zeros(3))
        self.assertEqual(result["reason"], "stroke")
        self.assertGreater(common_lp(n, np.ones(4), points, False)[0][2], 0)

    def test_compliance_never_repairs_impossible_yaw(self):
        obs = observed(FIXTURES[-1], radius=.05, yaw_error=3.)
        result = decide(obs, 100., "vision")
        self.assertFalse(result["yaw_ok"])
        self.assertEqual(result["reason"], "yaw_envelope")
        self.assertEqual(result["decision"], "abstain_phase_V")

    def test_compliance_can_rescue_translation_and_exact_vision_can_pass(self):
        f = FIXTURES[-1]
        obs = observed(f, radius=.75, yaw_error=0.)
        self.assertEqual(decide(obs, 0., "vision")["decision"], "abstain_phase_V")
        self.assertEqual(decide(obs, .5, "vision")["decision"], "execute")
        good = decide(replace(obs, radius=.02), 0., "joint")
        self.assertEqual(good["decision"], "execute")
        self.assertGreater(good["margin_mm"], 0.)

    def test_empty_joint_set_abstains_even_when_visual_is_feasible(self):
        obs = observed(radius=.05, yaw_error=0., wrench=(0., 0., 5., 0., -.75, 0.))
        self.assertEqual(decide(obs, 0., "vision")["decision"], "execute")
        joint = decide(obs, 0.)
        self.assertEqual((joint["decision"], joint["reason"]), ("abstain_phase_V", "empty_joint"))

    def test_conflicting_inner_witness_forbids_public_action(self):
        from Gemini.sprint1.src.a4_witness import conflict
        obs = observed()
        self.assertGreater(conflict(obs), 1.)
        self.assertEqual(decide(obs, .5)["decision"], "abstain_phase_V")
        self.assertLess(conflict(replace(obs, radius=.02, yaw_error=0.)), 0.)
        self.assertIsNone(conflict(observed(D13, post_height=20.)))

    def test_all_five_regions(self):
        ok = dict(decision="execute")
        no = dict(decision="abstain_phase_V")
        self.assertEqual([phase(v, f, joint) for v, f, joint in (
            (ok, ok, ok), (ok, no, ok), (no, ok, ok), (no, no, ok), (no, no, no))],
            ["I", "II", "III", "IV", "V"])

    def test_constructed_phase_iv_has_a_real_common_action(self):
        # Synthetic post window, independent of the archived evaluation.
        obs = observed(D13, post_height=30., z=50., camera=(3., 4., 0.),
                       radius=3.5, yaw_error=.25, wrench=(0., 0., 4., 0., .100, 0.))
        v, f, joint = [decide(obs, 0., source) for source in ("vision", "force", "joint")]
        self.assertEqual(phase(v, f, joint), "IV")
        self.assertGreater(joint["margin_mm"], .05)
        # Widening the yaw interval removes this guarantee.
        self.assertEqual(decide(replace(obs, yaw_error=3.), 0.)["decision"], "abstain_phase_V")

    def test_infeasible_rigid_polygon_is_empty(self):
        n = np.vstack([np.eye(2), -np.eye(2)])
        self.assertEqual(len(vertices(n, np.array([1., 1., -2., 1.]))), 0)
