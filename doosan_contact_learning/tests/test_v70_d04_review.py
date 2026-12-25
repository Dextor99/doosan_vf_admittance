import unittest

import numpy as np

from experiments.v70_d04_review import SCALE, samples


class TestD04Replay(unittest.TestCase):
    def test_prediction_features_do_not_use_target_or_contact_label(self):
        trace = np.zeros((12, 19))
        trace[0, 8:14] = np.arange(1, 7)
        trace[1, 8:14] = np.arange(10, 16)
        trace[1, 14] = 0.001
        first = list(samples(trace))[0]
        changed = trace.copy()
        changed[1, 8:14] += 100
        changed[1, 14] = 0
        second = list(samples(changed))[0]
        np.testing.assert_array_equal(first[1], second[1])
        np.testing.assert_array_equal(first[1][6:12], trace[0, 8:14] / SCALE)
        self.assertFalse(np.array_equal(first[2], second[2]))
        self.assertEqual(first[3], 'transition')
        self.assertEqual(second[3], 'no_contact')

    def test_free_sample_and_invalid_trace_rejected(self):
        trace = np.zeros((12, 19))
        trace[1, 15] = 1
        self.assertEqual([s[0] for s in samples(trace)], [11])
        trace[0, 0] = np.nan
        with self.assertRaises(ValueError):
            list(samples(trace))


if __name__ == '__main__':
    unittest.main()
