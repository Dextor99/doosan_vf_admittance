"""T14 controller checks with prescribed forces and analytic references."""

from dataclasses import replace
import json
import math
import unittest

import numpy as np

from contact_sim.admittance import AdmittanceState, LateralAdmittance
from experiments.admittance import CONFIG, load_settings, pulse


class AdmittanceTests(unittest.TestCase):
    def setUp(self):
        self.params = json.loads(CONFIG.read_text(encoding="utf-8"))
        self.cfg, self.loaded, self.released = load_settings(self.params)

    def test_step_sign_reference_and_integration_order(self):
        control = LateralAdmittance(self.cfg)
        state = control.step((.03, -.02, 30), (.01, .005, -30))
        # Initial acceleration is ([.02, -.025] / .5) m/s².
        np.testing.assert_allclose(state.velocity_task_m_s, (.0008, -.001, 0))
        np.testing.assert_allclose(state.offset_task_m, (.000016, -.00002, 0))
        self.assertFalse(any(state.speed_limited_xy + state.offset_limited_xy))
        control.reset()
        self.assertEqual(control.state, AdmittanceState())
        self.assertEqual(control.step((0, 0, 20), (0, 0, 0)), AdmittanceState())

    def test_linear_step_and_release_match_critical_response(self):
        cfg = self.cfg
        force = self.params["linear_force_n"]
        rows = list(pulse("linear", cfg, (force, 0, 0), self.loaded, self.released))
        equilibrium = force / cfg.stiffness_n_m[0]
        omega = math.sqrt(cfg.stiffness_n_m[0] / cfg.mass_kg[0])
        self.assertAlmostEqual(cfg.damping_ns_m[0], 2 * cfg.mass_kg[0] * omega)

        def step(t):
            return equilibrium * (1-(1+omega*t)*math.exp(-omega*t)) if t > 0 else 0.0

        release = self.loaded * cfg.period_s
        errors = [abs(r["offset_x_m"] - (step(r["time_s"]) - step(r["time_s"]-release))) for r in rows]
        self.assertLess(max(errors), .00006)
        self.assertLess(abs(rows[self.loaded]["offset_x_m"]-equilibrium), 1e-6)
        self.assertLess(abs(rows[-1]["offset_x_m"]), 1e-6)
        self.assertTrue(all(not r["x_speed_limited"] and not r["x_offset_limited"] for r in rows))

    def test_signed_symmetry_and_limits(self):
        cfg = self.cfg
        for axis in range(2):
            for amplitude in (self.params["linear_force_n"], self.params["saturating_force_n"]):
                with self.subTest(axis=axis, force=amplitude):
                    plus, minus = (LateralAdmittance(cfg) for _ in range(2))
                    flags = [False, False]
                    for i in range(self.loaded + self.released):
                        force = np.zeros(3)
                        if i < self.loaded:
                            force[axis] = amplitude
                        a, b = plus.step(force), minus.step(-force)
                        np.testing.assert_array_equal(a.offset_task_m, -np.array(b.offset_task_m))
                        np.testing.assert_array_equal(a.velocity_task_m_s, -np.array(b.velocity_task_m_s))
                        self.assertEqual(a.speed_limited_xy, b.speed_limited_xy)
                        self.assertEqual(a.offset_limited_xy, b.offset_limited_xy)
                        self.assertLessEqual(abs(a.offset_task_m[axis]), cfg.max_offset_m[axis])
                        self.assertLessEqual(abs(a.velocity_task_m_s[axis]), cfg.max_speed_m_s[axis])
                        self.assertEqual(a.offset_task_m[1-axis], 0)
                        flags[0] |= a.speed_limited_xy[axis]
                        flags[1] |= a.offset_limited_xy[axis]
                        if a.offset_limited_xy[axis]:
                            self.assertEqual(a.velocity_task_m_s[axis], 0)
                        if i == self.loaded and amplitude == self.params["saturating_force_n"]:
                            self.assertFalse(a.offset_limited_xy[axis])
                            self.assertLess(a.velocity_task_m_s[axis], 0)
                            self.assertLess(a.offset_task_m[axis], cfg.max_offset_m[axis])
                    if amplitude == self.params["saturating_force_n"]:
                        self.assertEqual(flags, [True, True])
                    self.assertLess(abs(a.offset_task_m[axis]), 1e-6)

    def test_reversal_releases_position_limit_even_without_spring(self):
        cfg = replace(self.cfg, stiffness_n_m=(0, 0))
        control = LateralAdmittance(cfg)
        for _ in range(self.loaded):
            state = control.step((.25, 0, 0))
        self.assertEqual(state.offset_task_m[0], cfg.max_offset_m[0])
        self.assertTrue(state.offset_limited_xy[0])
        state = control.step((0, 0, 0))
        self.assertEqual(state.offset_task_m[0], cfg.max_offset_m[0])
        self.assertEqual(state.velocity_task_m_s[0], 0)
        state = control.step((-.03, 0, 0))
        self.assertLess(state.offset_task_m[0], cfg.max_offset_m[0])
        self.assertLess(state.velocity_task_m_s[0], 0)

    def test_zero_stiffness_release_has_geometric_velocity_decay(self):
        cfg = replace(self.cfg, stiffness_n_m=(0, 0))
        control = LateralAdmittance(cfg)
        state = control.step((.00375, 0, 0))
        ratio = 1 - cfg.period_s * cfg.damping_ns_m[0] / cfg.mass_kg[0]
        for _ in range(30):
            v, x = state.velocity_task_m_s[0], state.offset_task_m[0]
            state = control.step((0, 0, 0))
            self.assertAlmostEqual(state.velocity_task_m_s[0], ratio * v, delta=1e-15)
            self.assertAlmostEqual(state.offset_task_m[0], x + cfg.period_s * ratio * v, delta=1e-15)
        self.assertGreater(state.offset_task_m[0], 0)

    def test_axis_gains_and_limits_are_independent(self):
        cfg = replace(self.cfg, mass_kg=(.5, 1.), max_speed_m_s=(.001, .004),
                      max_offset_m=(.0002, .0004))
        control = LateralAdmittance(cfg)
        state = control.step((.03, .03, 0))
        self.assertEqual(state.speed_limited_xy, (True, False))
        np.testing.assert_allclose(state.velocity_task_m_s, (.001, .0006, 0))
        for _ in range(100):
            state = control.step((.25, -.25, 0))
        self.assertEqual(state.offset_task_m, (.0002, -.0004, 0))
        self.assertEqual(state.offset_limited_xy, (True, True))

    def test_validation_keeps_state_on_failed_force(self):
        for kwargs in ({"mass_kg": (0, 1)}, {"damping_ns_m": (0, 10)},
                       {"stiffness_n_m": (50, -1)}, {"period_s": .15},
                       {"max_offset_m": (1, float("nan"))}, {"max_speed_m_s": (-1, 1)}):
            with self.subTest(config=kwargs), self.assertRaises(ValueError):
                replace(self.cfg, **kwargs)
        control = LateralAdmittance(self.cfg)
        old = control.step((.03, 0, 0))
        for force in ((0, 0), (0, float("inf"), 0), (0, 1e308, 0)):
            with self.subTest(force=force), self.assertRaises(ValueError):
                control.step(force)
            self.assertIs(control.state, old)
        for patch in ({"load_duration_s": 1.201}, {"linear_force_n": 0}):
            with self.subTest(patch=patch), self.assertRaises(ValueError):
                load_settings(dict(self.params, **patch))
