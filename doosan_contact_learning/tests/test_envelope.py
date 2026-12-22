from dataclasses import replace
import json
from math import pi, sqrt
import unittest

import numpy as np

from contact_sim.frames import insertion_frame
from experiments import envelope as replay
from policy.envelope import Bounds, Envelope, Prediction, Uncertainty, assess, peg_predictions
from policy.load_model import TIMES, VERSION


FIXED = Uncertainty((0, 0, 1), (0, 0, 0), 0, 0)
LIMITS = Bounds(-10, 10, 10, -.01, .01, .01)
MODES = ("mouth",)


def grid(load=(0,)*6, *, matrix=None, radii=(0, 0), modes=MODES):
    matrix = np.zeros((6, 3)) if matrix is None else matrix
    return [Prediction(mode, t, np.array(load, float), matrix, *radii)
            for mode in modes for t in TIMES]


def bounds(rows, uncertainty=FIXED, scale=1):
    return Envelope(rows, MODES, uncertainty, LIMITS).check(scale).rows[0].bounds


def evaluate(rows, uncertainty=FIXED, limits=LIMITS, modes=MODES, cap=4, precision=1e-6):
    return assess(rows, modes, uncertainty, limits, cap=cap, precision=precision)


class ProjectionTests(unittest.TestCase):
    def test_frame_sign_zero_error_and_orthogonal(self):
        frame = insertion_frame()
        world = (-3, 4, 12)
        force = frame.vector_to_task(world)
        resistance, side = frame.force_components(world)
        self.assertEqual(bounds(grid((*force, .003, .004, -.002))),
                         Bounds(resistance, resistance, side, -.002, -.002, .005))
        for z in (5, -5):
            self.assertEqual(bounds(grid((0, 0, z, 0, 0, 0))), Bounds(-z, -z, 0, 0, 0, 0))
        self.assertEqual(bounds(grid((0, 4, 0, 0, 0, 0))), Bounds(0, 0, 4, 0, 0, 0))
        self.assertEqual(bounds(grid((3, 4, 0, 0, 0, 0)), replace(FIXED, axis=(0, 2, 0))),
                         Bounds(-4, -4, 3, 0, 0, 0))

    def test_zero_and_separate_ball_radii(self):
        for angle in (0, .1, pi/2, pi):
            self.assertEqual(bounds(grid(radii=(.25, .003)), replace(FIXED, fixed_rad=angle)),
                             Bounds(-.25, .25, .25, -.003, .003, .003))

    def test_poles_and_resistance_endpoint_swap(self):
        cone = replace(FIXED, scalable_rad=pi/6)
        for sign in (1, -1):
            result = bounds(grid((0, 0, sign*2, 0, 0, sign*.004), radii=(.1, .001)), cone)
            lo, hi = sorted((-sign*2, -sign*sqrt(3)))
            np.testing.assert_allclose(result, (lo-.1, hi+.1, 1.1,
                                                -.002*hi-.001, -.002*lo+.001, .003))
        # At a right angle the extremal signed resistance is exactly zero.
        self.assertEqual(bounds(grid((0, 0, -2, 0, 0, 0)), replace(FIXED, fixed_rad=pi/2)),
                         Bounds(0, 2, 2, 0, 0, 0))

    def test_cross_right_angle_and_saturation(self):
        rows = grid((sqrt(3), 0, 1, 0, 0, 0))
        cone = replace(FIXED, fixed_rad=pi/12, scalable_rad=pi/6)
        # alpha = 60 degrees, [15,105] contains the interior lateral maximum.
        np.testing.assert_allclose(bounds(rows, cone),
                                   (-2*np.cos(pi/12), -2*np.cos(7*pi/12), 2, 0, 0, 0))
        result = Envelope(rows, MODES, cone, LIMITS).check(12)
        self.assertEqual(result.half_angle_rad, pi)
        np.testing.assert_allclose(result.rows[0].bounds, (-2, 2, 2, 0, 0, 0))

    def test_joint_vertices_and_non_diagonal_sensitivity(self):
        c = np.array([[1, 1, 0], [1, -1, 0], [1, -2, 3],
                      [0, 0, .001], [0, 0, 0], [0, .002, 0]])
        rows = grid((0, 0, -8, 0, 0, .001), matrix=c)
        # x+y and x-y cannot both reach 2 at the same vertex.
        box = replace(FIXED, half_width_m=(1, 1, 1))
        np.testing.assert_allclose(bounds(rows, box), (2, 14, 2, -.001, .003, .001))
        np.testing.assert_allclose(bounds(rows, box, 0), (8, 8, 0, .001, .001, 0))


class CandidateTests(unittest.TestCase):
    def test_only_moment_or_middle_time_or_second_mode_fails(self):
        modes = ("mouth", "inside")
        for channel, value, reason in ((3, .011, "bending_max_nm"), (5, -.011, "torsion_min_nm"),
                                       (5, .011, "torsion_max_nm"), (2, 11, "resistance_min_n"),
                                       (2, -11, "resistance_max_n"), (1, -11, "lateral_max_n")):
            rows = grid(modes=modes)
            rows[7].nominal[channel] = value
            result = evaluate(reversed(rows), modes=modes)
            self.assertEqual(result.status, "nominal_failure")
            self.assertIsNone(result.lower)
            self.assertFalse(result.at_one.passed)
            self.assertEqual(len(result.at_one.rows), 10)
            failure = result.at_one.first_failure
            self.assertEqual((failure.mode, failure.ms, failure.violations), ("inside", 60, (reason,)))
            self.assertLess(failure.margins[reason], 0)
            self.assertEqual(sum(bool(r.violations) for r in result.at_one.rows), 1)

    def test_first_failure_by_time_then_mode(self):
        modes = ("mouth", "inside")
        rows = grid(modes=modes)
        for i in (1, 6, 7):
            rows[i].nominal[0] = 11
        a = evaluate(rows, modes=modes)
        b = evaluate(reversed(rows), modes=modes[::-1])
        self.assertEqual(a, b)
        self.assertEqual((a.at_one.first_failure.ms, a.at_one.first_failure.mode), (40, "inside"))

    def test_finite_bracket_and_direct_one_despite_coarse_search(self):
        c = np.zeros((6, 3))
        c[2, 0] = -4
        rows = grid((0, 0, -5, 0, 0, 0), matrix=c, radii=(1, 0))
        box = replace(FIXED, half_width_m=(1, 0, 0))
        result = evaluate(rows, box, cap=3, precision=.5)
        self.assertEqual(result.status, "finite")
        self.assertLess(result.lower, 1)
        self.assertGreater(result.upper, 1)
        self.assertTrue(result.at_one.passed)  # exact equality at lambda=1
        self.assertEqual(result.at_one.rows[0].margins["resistance_max_n"], 0)
        self.assertFalse(result.action_release)
        tighter = LIMITS._replace(resistance_max_n=9)
        exact = evaluate(rows, box, tighter)
        self.assertLessEqual(exact.lower, .75)
        self.assertGreater(exact.upper, .75)
        self.assertLessEqual(exact.upper-exact.lower, 1e-6)
        self.assertFalse(exact.at_one.passed)
        capped = evaluate(rows, box, tighter, cap=.5)
        self.assertEqual((capped.status, capped.lower, capped.upper), ("capped", .5, None))
        self.assertFalse(capped.at_one.passed)

    def test_fixed_angle_and_residual_remain_at_zero(self):
        rows = grid((0, 0, -2, 0, 0, 0), radii=(.2, 0))
        cone = replace(FIXED, fixed_rad=pi/6)
        self.assertEqual(evaluate(rows, cone, LIMITS._replace(lateral_max_n=1.1)).status,
                         "nominal_failure")
        self.assertEqual(evaluate(rows).status, "capped")

    def test_nested_bounds_all_constraints_with_frozen_inputs(self):
        rng = np.random.default_rng(25)
        modes = ("inside", "mouth")
        rows = grid((1, -3, -4, .001, .002, .003), modes=modes, radii=(.2, .0001))
        for row in rows:
            row.sensitivity[:] = rng.normal(size=(6, 3))
            row.sensitivity[3:] *= .001
        u = Uncertainty((1, -1, 2), (1, .4, .6), .05, .8)
        env = Envelope(rows, modes, u, LIMITS)
        initial = env.check(0)
        rows[0].nominal[:] = np.nan
        rows[0].sensitivity[:] = np.nan
        self.assertEqual(env.check(0), initial)
        checks = [env.check(scale) for scale in np.linspace(0, 5, 101)]
        passed = [c.passed for c in checks]
        self.assertTrue(passed[0] and not passed[-1])
        self.assertEqual(passed, sorted(passed, reverse=True))
        margins = [[list(r.margins.values()) for r in c.rows] for c in checks]
        self.assertLessEqual(np.diff(margins, axis=0).max(), 1e-13)

    def test_invalid_grid_numbers_and_search(self):
        rows = grid()
        invalid = [evaluate(x) for x in ([], rows[:-1], rows+[rows[0]], rows[:-1]+rows[:1])]
        invalid.extend((evaluate(rows, modes=()), evaluate(rows, modes=MODES*2),
                        evaluate(rows, modes=("inside", "mouth")), evaluate(rows, precision=0),
                        evaluate(rows, cap=-1), evaluate(rows, cap=np.inf),
                        evaluate(rows, limits=LIMITS._replace(resistance_min_n=11)),
                        evaluate(rows, limits=LIMITS._replace(lateral_max_n=-1)),
                        evaluate(rows, limits=LIMITS._replace(bending_max_nm=np.nan))))
        for fields in (dict(axis=(0,)*3), dict(axis=(1, np.nan, 0)), dict(fixed_rad=-1),
                       dict(scalable_rad=np.inf), dict(half_width_m=(1, -1, 1))):
            invalid.append(evaluate(rows, replace(FIXED, **fields)))
        for fields in (dict(force_radius_n=-1), dict(moment_radius_nm=np.inf),
                       dict(sensitivity=np.eye(3)), dict(nominal=[np.nan]*6)):
            invalid.append(evaluate([*rows[:-1], replace(rows[-1], **fields)]))
        for result in invalid:
            self.assertEqual(result.status, "invalid")
            self.assertTrue(result.error)
            self.assertIsNone(result.at_one)
            self.assertIsNone(result.lower)
            self.assertFalse(result.action_release)

    def test_model_adapter_uses_both_blocks_and_no_latent_state(self):
        view = dict(vision=dict(age_s=0, values=[dict(tip_m=[0]*3)]),
                    wrist=dict(age_s=0, relative_s=-.002*np.arange(7, -1, -1),
                               values=[dict(wrench=[0]*6)]*8), pose=dict(age_s=0))
        def block(k):
            return dict(horizons={str(t):dict(b=[0]*3, H=np.zeros((3, 6)),
                        B=np.eye(3)*k, C=np.eye(3)*2*k) for t in TIMES})
        model = dict(version=VERSION, modes=dict(mouth=dict(force=block(1), moment=block(.001))))
        radii = dict(mouth=dict(force=dict(radius=.2), moment=dict(radius=.0003)))
        def check():
            rows = peg_predictions(model, radii, MODES, view, [0, 0, -1])
            return evaluate(rows, replace(FIXED, half_width_m=(0, 0, .25)))
        result = check()
        np.testing.assert_allclose(result.at_one.rows[0].bounds,
                                   (.3, 1.7, .2, -.0018, -.0002, .0003))
        view.update(true_error_m=[1, 2, 3], future=99)
        self.assertEqual(check(), result)
        view["vision"]["age_s"] = .5
        self.assertEqual(check().status, "invalid")
        view["vision"]["age_s"] = 0
        del radii["mouth"]["moment"]
        self.assertEqual(check().status, "invalid")


class ArchiveTests(unittest.TestCase):
    def test_t24_digest_and_visible_inputs_only(self):
        cfg = json.loads(replay.CONFIG.read_bytes())
        with self.assertRaisesRegex(ValueError, "digest mismatch"):
            replay.frozen_inputs(dict(cfg, calibration_manifest_sha256="0"*64))
        _, scope, model, radii, source, groups, read = replay.frozen_inputs(cfg)
        group = next(g for g in groups if g["episode_id"] == "peg_diagnostic_v1_071")

        def decision_data(name):
            self.assertIn(name.split("/")[-1], ("sensors.json", "visible.json"))
            return read(name)

        _, view, modes = next(replay.observations(source, [group], decision_data, "base_250"))
        checks = list(replay.diagnose(view, modes, model, radii, scope, cfg))
        self.assertEqual([c["action"] for c, _ in checks], scope["actions"])
        self.assertFalse(any(c["action_release"] for c, _ in checks))
        self.assertTrue(checks[0][0]["passed_at_one"])
        failed, rows = next(pair for pair in checks if pair[0]["action"] == "-x")
        self.assertEqual((failed["first_ms"], failed["first_violation"]), (60, "bending_max_nm"))
        self.assertTrue(failed["passed_at_zero"])
        self.assertFalse(failed["passed_at_one"])
        self.assertAlmostEqual(rows[2]["bending_max_nm"], .00204433045, places=10)
        self.assertLessEqual(failed["upper"] - failed["lower"], cfg["precision"])

    def test_reject_wrong_bracket_and_overflow(self):
        c = np.zeros((6, 3))
        c[0, 0] = 10
        box = replace(FIXED, half_width_m=(1, 0, 0))
        env = Envelope(grid(matrix=c), MODES, box, LIMITS)
        result = env.tolerance(cap=4, precision=1e-6)
        with self.assertRaisesRegex(ValueError, "bracket"):
            replay.verify(env, replace(result, lower=.2, upper=.2000001), 4, 1e-6)
        c[0, 0] = 1e308
        self.assertEqual(evaluate(grid(matrix=c), replace(box, half_width_m=(2, 0, 0))).status,
                         "invalid")
