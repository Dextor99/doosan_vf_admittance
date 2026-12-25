import unittest

import numpy as np

from policy.v70_lml import OnlineLML


class TestV70LML(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(701)
        self.g0 = self.rng.normal(size=(6, 19))
        a = self.rng.normal(size=(19, 19))
        self.p0 = a @ a.T / 19 + np.eye(19) * 0.3
        self.q = np.zeros((19, 19))
        self.model = OnlineLML(self.g0, self.p0, self.q)

    def run_sample(self, f, y, t):
        before = self.model.predict(f).copy()
        record = self.model.record_prediction(f, decision_time=t, available_at=t)
        np.testing.assert_allclose(record.value, before)
        returned = self.model.update(y, executed_feature=f, measured_at=t + 0.2, arrived_at=t + 0.3)
        self.assertEqual(record, returned)

    def test_batch_equivalence_and_covariance(self):
        f = self.rng.normal(size=(19, 96))
        f[-1] = 1
        y = self.rng.normal(size=(6, 19)) @ f + self.rng.normal(scale=0.03, size=(6, 96))
        for i in range(96):
            self.run_sample(f[:, i], y[:, i], float(i))
        precision = np.linalg.solve(self.p0, np.eye(19))
        expected_cov = np.linalg.solve(precision + f @ f.T, np.eye(19))
        expected_mean = np.linalg.solve(precision + f @ f.T,
                                        (y @ f.T + self.g0 @ precision).T).T
        np.testing.assert_allclose(self.model.mean, expected_mean, atol=1e-11, rtol=1e-11)
        np.testing.assert_allclose(self.model.covariance, expected_cov, atol=1e-11, rtol=1e-11)
        np.testing.assert_allclose(self.model.covariance, self.model.covariance.T, atol=1e-14)
        self.assertGreater(np.linalg.eigvalsh(self.model.covariance).min(), 0)

    def test_nonzero_process_noise_one_step(self):
        q = np.diag(np.linspace(0, 0.018, 19))
        model = OnlineLML(self.g0, self.p0, q)
        f = self.rng.normal(size=19)
        y = self.rng.normal(size=6)
        model.record_prediction(f, decision_time=1, available_at=0.9)
        model.update(y, executed_feature=f, measured_at=1.1, arrived_at=1.2)
        prior = self.p0 + q
        denom = 1 + f @ prior @ f
        expected_p = prior - np.outer(prior @ f, prior @ f) / denom
        expected_g = self.g0 + np.outer(y - self.g0 @ f, prior @ f / denom)
        np.testing.assert_allclose(model.mean, expected_g, atol=1e-12)
        np.testing.assert_allclose(model.covariance, expected_p, atol=1e-12)

    def test_temporal_and_executed_feature_rejections_are_atomic(self):
        f = self.rng.normal(size=19)
        y = self.rng.normal(size=6)
        with self.assertRaises(ValueError):
            self.model.update(y, executed_feature=f, measured_at=1, arrived_at=1)
        with self.assertRaises(ValueError):
            self.model.record_prediction(f, decision_time=1, available_at=1.1)
        record = self.model.record_prediction(f, decision_time=1, available_at=0.9)
        for args in [dict(executed_feature=f, measured_at=1, arrived_at=2),
                     dict(executed_feature=f, measured_at=1.1, arrived_at=1.05),
                     dict(executed_feature=f + 1, measured_at=1.1, arrived_at=1.2)]:
            with self.assertRaises(ValueError):
                self.model.update(y, **args)
            np.testing.assert_array_equal(self.model.mean, self.g0)
            np.testing.assert_array_equal(self.model.covariance, self.p0)
            self.assertEqual(self.model.pending, record)
        self.model.update(y, executed_feature=f, measured_at=1.1, arrived_at=1.2)
        with self.assertRaises(ValueError):
            self.model.record_prediction(f, decision_time=1.19, available_at=1.19)
        with self.assertRaises(ValueError):
            self.model.update(y, executed_feature=f, measured_at=2, arrived_at=2)

    def test_reset_discard_and_copy_isolation(self):
        f = self.rng.normal(size=19)
        y = self.rng.normal(size=6)
        self.run_sample(f, y, 1)
        self.model.mean[:] = 0
        self.assertFalse(np.all(self.model.mean == 0))
        self.model.record_prediction(f, decision_time=2, available_at=2)
        self.model.discard_pending()
        with self.assertRaises(ValueError):
            self.model.record_prediction(f, decision_time=2, available_at=2)
        self.model.reset()
        np.testing.assert_array_equal(self.model.mean, self.g0)
        np.testing.assert_array_equal(self.model.covariance, self.p0)
        self.assertIsNone(self.model.pending)
        self.assertEqual(self.model.record_prediction(f, decision_time=0, available_at=0).sequence, 1)

    def test_invalid_priors_and_inputs(self):
        for p, q in [(np.zeros((19, 19)), self.q), (self.p0, -np.eye(19)),
                     (self.p0 + np.triu(np.ones((19, 19)), 1), self.q)]:
            with self.assertRaises(ValueError):
                OnlineLML(self.g0, p, q)
        for f in [np.zeros(18), np.full(19, np.nan)]:
            with self.assertRaises(ValueError):
                self.model.predict(f)
        f = np.zeros(19)
        self.model.record_prediction(f, decision_time=1, available_at=1)
        with self.assertRaises(ValueError):
            self.model.update(np.full(6, np.inf), executed_feature=f, measured_at=2, arrived_at=2)
        np.testing.assert_array_equal(self.model.mean, self.g0)


if __name__ == '__main__':
    unittest.main()
