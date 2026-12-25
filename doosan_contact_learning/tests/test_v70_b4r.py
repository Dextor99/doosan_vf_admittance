import unittest
from unittest.mock import patch

import numpy as np

from contact_sim.observation_queue import Frame
from policy.v70_b4r import axial_target, choose, choose_observed
from policy.v70_recovery import VisionRecovery, seating_transition


class PeriodicBaseline(unittest.TestCase):
    def setUp(self):
        self.model = np.zeros((6, 19))
        self.frames = [Frame('vision', 1, 0, 20, (2., 0., 0.), stage='C'),
                       Frame('wrench', 1, 0, 1, (0.,)*6, stage='C')]
        self.options = dict(deadline_ms=100, max_age_ms=dict(vision=50,wrench=50,tracking=50),
                            model=self.model, pose=np.zeros(4), target_z=0.,
                            force_target=np.zeros(6), lower=[-1.]*4, upper=[1.]*4,
                            vision_weight=1.)

    def test_hand_solution_and_saturation(self):
        a = choose(self.frames, now_ms=25, **self.options)
        self.assertEqual(a.status, 'ok')
        np.testing.assert_allclose(a.increment, [1, 0, 0, 0], atol=1e-5)
        self.assertTrue(a.saturated)
        self.assertEqual(a.vision_sample_ms, 0)

    def test_vision_changes_solution_and_future_is_ignored(self):
        late = Frame('vision', 2, 15, 40, (-2.,0.,0.), stage='C')
        old = choose(self.frames, now_ms=25, **self.options)
        same = choose(self.frames + [late], now_ms=25, **self.options)
        self.assertEqual(old, same)
        updated = choose(self.frames + [late], now_ms=40, **self.options)
        self.assertLess(updated.increment[0], 0)

    def test_closed_failure_and_deadline(self):
        self.assertEqual(choose(self.frames, now_ms=10, **self.options).status, 'vision_unavailable')
        self.assertEqual(choose(self.frames, now_ms=25, blind=True, **self.options).status, 'vision_masked')
        recent = Frame('wrench', 2, 59, 60, (0.,)*6, stage='C')
        self.assertEqual(choose(self.frames + [recent], now_ms=60, **self.options).status, 'vision_unavailable')
        self.assertEqual(choose(self.frames, now_ms=100, **self.options).status, 'deadline')
        missing = [self.frames[0]]
        self.assertEqual(choose(missing, now_ms=25, **self.options).status, 'wrench_unavailable')
        self.assertEqual(choose([], now_ms=25, **self.options).status, 'wrench_unavailable')

    def test_force_objective_is_in_the_solve(self):
        # Predicted first wrench = control x; target zero, visual target x=2.
        # min u^2 + (u-2)^2 has solution 1, with generous bounds.
        self.model[0, 12] = 1
        self.options['lower'] = [-3.]*4
        self.options['upper'] = [3.]*4
        result = choose(self.frames, now_ms=25, **self.options)
        self.assertAlmostEqual(result.increment[0], 1., places=7)
        self.assertAlmostEqual(result.objective, 2., places=7)

    def test_dynamic_axial_target_sign_and_selected_frame(self):
        w = np.array([0., 0., -.3, 0., 0., 0.])
        self.assertAlmostEqual(axial_target(w, increment=.2, limit=.6, reaction_sign=-1)[2], -.5)
        self.assertAlmostEqual(axial_target(w, increment=.5, limit=.6, reaction_sign=-1)[2], -.6)
        self.assertAlmostEqual(axial_target(-w, increment=.2, limit=.6, reaction_sign=1)[2], .5)
        self.options['axial_settings'] = dict(increment=.2, limit=.6, reaction_sign=-1)
        newer = Frame('wrench', 2, 15, 40, (0., 0., -.3, 0., 0., 0.), stage='C')
        old = choose(self.frames + [newer], now_ms=25, **self.options)
        new = choose(self.frames + [newer], now_ms=40, **self.options)
        self.assertAlmostEqual(old.axial_target, -.2)
        self.assertAlmostEqual(new.axial_target, -.5)

    def test_recovery_fresh_frame_wait_timeout_and_budget(self):
        r = VisionRecovery(wait_ms=100)
        self.assertEqual(r.step(now_ms=0, deadline_ms=500, status='ok').state, 'run')
        self.assertEqual(r.step(now_ms=10, deadline_ms=500, status='vision_unavailable').state, 'hold')
        self.assertEqual(r.step(now_ms=20, deadline_ms=500, status='ok', vision_sample_ms=9).state, 'hold')
        self.assertEqual(r.step(now_ms=30, deadline_ms=500, status='ok', vision_sample_ms=12).reason, 'vision_restored')
        self.assertEqual(r.step(now_ms=40, deadline_ms=500, status='vision_unavailable').reason, 'recovery_limit')
        r = VisionRecovery(wait_ms=100)
        r.step(now_ms=10, deadline_ms=500, status='vision_unavailable')
        self.assertEqual(r.step(now_ms=110, deadline_ms=500, status='ok', vision_sample_ms=110).reason, 'vision_timeout')
        r = VisionRecovery(wait_ms=100)
        r.step(now_ms=10, deadline_ms=50, status='vision_unavailable')
        self.assertEqual(r.step(now_ms=50, deadline_ms=50, status='ok', vision_sample_ms=40).reason, 'deadline')

    def test_recovery_cannot_mask_other_failures(self):
        for failure in ('wrench_unavailable', 'vision_masked', 'solver_failure', 'load'):
            r = VisionRecovery(wait_ms=100)
            result = r.step(now_ms=0, deadline_ms=500, status=failure)
            self.assertEqual((result.state, result.reason), ('exit', failure))

    def test_tracking_arrival_and_staleness(self):
        options = {k:v for k,v in self.options.items() if k != 'pose'}
        tracking = Frame('tracking', 1, 10, 30, (0.,0.,0.,0.), stage='C')
        result = choose_observed(self.frames + [tracking], now_ms=25, **options)
        self.assertEqual(result.action.status, 'tracking_unavailable')
        result = choose_observed(self.frames + [tracking], now_ms=30, **options)
        self.assertEqual(result.pose_sample_ms, 10)
        self.assertEqual(result.action.status, 'ok')
        result = choose_observed(self.frames + [tracking], now_ms=65, **options)
        self.assertEqual(result.action.status, 'tracking_unavailable')

    def test_seating_uses_observation_and_resets_on_loss_or_rebound(self):
        def gate(now, state, depth, since, deadline=1000):
            return seating_transition(now_ms=now, deadline_ms=deadline, state=state,
                                      observed_depth_mm=depth, seating_since_ms=since)
        self.assertEqual(gate(100, 'run', -9.7, None), (None, False, None))
        self.assertEqual(gate(110, 'run', -9.9, None), (110, False, None))
        self.assertEqual(gate(200, 'hold', -9.9, 110), (None, False, None))
        self.assertEqual(gate(200, 'run', -9.7, 110), (None, False, None))
        self.assertEqual(gate(260, 'run', -9.9, 110), (110, True, None))
        self.assertEqual(gate(260, 'run', -9.9, 110, deadline=410)[2], 'insufficient_release_time')
        with self.assertRaises(ValueError):
            gate(260, 'run', float('nan'), 110)

    def test_solver_exception_returns_failure(self):
        with patch('policy.v70_b4r.lsq_linear', side_effect=np.linalg.LinAlgError('bad matrix')):
            self.assertEqual(choose(self.frames, now_ms=25, **self.options).status, 'solver_failure')


if __name__ == '__main__':
    unittest.main()
