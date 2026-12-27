import unittest
from types import SimpleNamespace

import numpy as np

from assembly_lab.physics import Simulation
from assembly_lab.v7_contact import CYCLE, step
from Gemini.sprint1.src.a2_control import (DeadbandXY, Observation, arrived, decisions,
                                           release_ready, vision_action, wrench_translation)
from Gemini.sprint1.src.a2_geometry import FIXTURES, design


class AdmittanceTests(unittest.TestCase):
    def test_no_contact_zero_drift_including_norm_boundary(self):
        servo = DeadbandXY()
        rng = np.random.default_rng(72)
        # 100 seconds of bounded no-contact noise, with a constant bias.
        for sample in [(0, 0), (.25, 0), (.15, -.2), *rng.uniform(-.1, .1, (10000, 2))+[.1, 0]]:
            self.assertEqual(np.linalg.norm(servo.update(sample))*1000, 0.)
        np.testing.assert_array_equal(servo.velocity, [0., 0.])

    def test_no_contact_native_hover_with_delayed_sensor_bias(self):
        d = design(FIXTURES[8], (0.,)*5)
        d.parts[-1].trajectory = ((2., 0., 0., 0., 0., 0., 0.),)
        sim, reference = Simulation(d), Simulation(d)
        noise = np.zeros((135*CYCLE+1, 6))
        noise[:, :2] = [.15, -.2]
        control = DeadbandXY()
        servo = sim.drives[sim.selected]
        for _ in range(135):
            self.assertFalse(step(sim, CYCLE))
            self.assertEqual(sim.data.ncon, 0)
            servo.trim[:2] = control.update(arrived(sim, noise)[-1].wrench[:2])
            sim.solve()
        self.assertEqual(np.linalg.norm(servo.trim)*1000, 0.)
        self.assertFalse(step(reference, 135*CYCLE))
        np.testing.assert_array_equal(sim.origin[:2], reference.origin[:2])
        self.assertLess(np.linalg.norm(sim.origin[:2])*1000, 1e-12)

    def test_norm_not_per_axis_and_no_subtraction_above_threshold(self):
        servo = DeadbandXY()
        np.testing.assert_allclose(servo.update([.2, .2]), np.full(2, .2e-4/1.8))
        v = servo.velocity.copy()
        servo.update([.1, 0])
        np.testing.assert_allclose(servo.velocity, v/1.8)
        for sample in ([.1], [np.nan, 0.]):
            with self.assertRaises(ValueError):
                servo.update(sample)


class ObservationTests(unittest.TestCase):
    def test_only_delayed_wrench_and_height_are_read(self):
        class Row:
            def __getitem__(self, key):
                if key == 4:
                    return 51.
                if key in (slice(10, 13), slice(14, 17)):
                    return (1., 2., 3.)
                raise AssertionError("forbidden pose, contact ID or support")

        sim = SimpleNamespace(history=[Row() for _ in range(19)]+[None, None])
        noise = np.zeros((19, 6))
        noise[18] = .5
        block = arrived(sim, noise)
        self.assertEqual([o.sample for o in block], list(range(0, 19, 2)))
        self.assertEqual(block[-1], Observation(18, 51., (1.5, 2.5, 3.5)*2))
        with self.assertRaises(ValueError):
            arrived(SimpleNamespace(history=[]), noise)

    def test_opposite_post_and_rim_with_lateral_load_and_height(self):
        # r = (3, 4, -19) mm, F = (1, -1, 2) N, M = r x F
        for i, h, sign, expected in ((0, 49, 1, "post"), (4, 39, -1, "rim"),
                                     (6, 49, 1, "post"), (6, 39, -1, "rim"),
                                     (9, 39, -1, "rim")):
            obs = Observation(18, h, (1., -1., 2., -.011, -.025, -.007))
            delta, mode = wrench_translation(FIXTURES[i], obs)
            np.testing.assert_allclose(delta, sign*np.array([2.25, 3.]))
            self.assertEqual(mode, expected)

    def test_missing_or_weak_signal_never_substitutes_vision_xy(self):
        for signal in (None, Observation(18, 42., (0., 0., .35, .1, .1, 0.)),
                       Observation(18, 42., (0., 0., 1., 0., 0., 0.))):
            (a, b, c), _ = decisions(FIXTURES[5], signal, (3., 4., 2.))
            np.testing.assert_array_equal(a, [-3., -4., -2.])
            np.testing.assert_array_equal(b, [0., 0., 0.])
            np.testing.assert_array_equal(c, [0., 0., -2.])

    def test_modality_firewall_and_action_budget(self):
        obs = Observation(18, 40., (0., 0., 2., .01, -.04, 0.))
        (a, b, c), _ = decisions(FIXTURES[8], obs, (9., -12., 15.))
        (x, y, z), _ = decisions(FIXTURES[8], obs, (0., 0., -1.))
        np.testing.assert_allclose(a, [-4.8, 6.4, -10.])
        np.testing.assert_array_equal(x, vision_action((0., 0., -1.)))
        np.testing.assert_array_equal(b, y)
        self.assertEqual(b[2], 0.)
        for hybrid, vision in ((c, a), (z, x)):
            np.testing.assert_array_equal(hybrid[:2], b[:2])
            self.assertEqual(hybrid[2], vision[2])

    def test_release_cannot_use_geometry_or_floor_channel(self):
        def obs(z, f):
            return Observation(18, z, (0., 0., f, 0., 0., 0.))
        ready = obs(20., 1.)
        self.assertTrue(release_ready([ready], 18))
        self.assertFalse(release_ready([ready], 19))
        self.assertFalse(release_ready([obs(20., .1), ready], 18))
        self.assertFalse(release_ready([obs(22., 10.)], 18))
