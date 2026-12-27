"""No hardware required. All serial I/O mocked."""
import unittest
from unittest.mock import patch, Mock, call

import numpy as np

import b1_tare as t
from b1_rebase import rebase
from b1_analysis import design


class StationaryTest(unittest.TestCase):
    def setUp(self):
        self.pre = np.tile([0, 0, 0, 0, 1, *t.BEFORE], (7, 1))
        self.ref = self.block(0, 30)
        self.valid = self.block(30, 100)
        self.p = np.array([.55, .004, .003, .03, 1, 2, 3, .02, 0, 0])

    def block(self, start, n):
        rows = np.zeros((n, 11))
        rows[:, 0] = np.arange(start, start+n)*.1
        rows[:, 1:5] = [.94, .342, 0, 0]
        return rows

    def test_capture_crc(self):
        self.assertEqual([t.packet(x).hex() for pair in (t.ID, t.UNLOCK, t.CLEAR) for x in pair],
                         ["01035001000284cb","01030440400000ee27","01100002000204448ae0000eac",
                          "011000020002e008","0110460400020443610000ac65","0110460400021541"])

    def test_cancel(self):
        with patch.object(t, "exchange") as ex, self.assertRaises(RuntimeError):
            t.transaction(0, Mock(), "zero", Mock())
        ex.assert_not_called()

    def test_changed_wrench(self):
        self.pre[-1, 7] += .4
        with patch.object(t, "exchange") as ex, patch.object(t, "sample", return_value=self.pre):
            with self.assertRaises(RuntimeError):
                t.transaction(0, Mock(), "ZERO", Mock())
            ex.assert_called_once_with(0, t.ID)

    def test_no_retry(self):
        for n in (1, 2, 3):
            with patch.object(t, "exchange", side_effect=[None]*(n-1)+[IOError()]) as ex, \
                    patch.object(t, "sample", return_value=self.pre):
                with self.assertRaises(IOError):
                    t.transaction(0, Mock(), "ZERO", Mock())
                self.assertEqual(ex.call_args_list, [call(0, p) for p in (t.ID, t.UNLOCK, t.CLEAR)][:n])

    def test_motion_between_writes(self):
        with patch.object(t, "exchange") as ex, patch.object(t, "sample", return_value=self.pre):
            with self.assertRaises(RuntimeError):
                t.transaction(0, Mock(side_effect=[None, None, RuntimeError()]), "ZERO", Mock())
            self.assertEqual(ex.call_args_list, [call(0, t.ID), call(0, t.UNLOCK)])

    def test_only_bias_changes(self):
        self.valid[:, 5] = .1
        new, err = rebase(self.p, self.ref, self.valid)
        np.testing.assert_array_equal(new[:4], self.p[:4])
        np.testing.assert_allclose(design(self.ref[:, 1:5], [0,0,0,1])@new, 0, atol=1e-12)
        np.testing.assert_allclose(err[:, 0], .1)

    def test_overlap_rotation_and_failed_tare(self):
        for key, value in ((0, 2.9), (2, .35), (7, 5.1), (10, .251)):
            data = self.valid.copy()
            data[0, key] = value
            with self.assertRaises((ValueError, RuntimeError)):
                rebase(self.p, self.ref, data)

    def test_public_stationary_result(self):
        import csv
        import json
        from b1_analysis import PARAMS
        from b1_history import audit
        from b1_xjc import OUT
        hist = audit(OUT/"historical_20_poses.csv")[0]
        model = json.loads((OUT/"stationary_rebase.json").read_text())
        p = np.array([hist["parameters"][k] for k in PARAMS])
        with (OUT/"stationary_trace.csv").open() as f:
            rows = list(csv.reader(f))[1:]
        before, ref, valid, late = [np.array([r[1:] for r in rows if r[0]==tag], float)
                                    for tag in ("before", "reference", "verify", "delayed")]
        self.assertLess(before[-1, 0], 0)
        self.assertGreater(ref[0, 0], 0)
        t.check(before, True)
        updated, residual = rebase(p, ref, valid)
        np.testing.assert_allclose(updated, [model["parameters"][k] for k in PARAMS], atol=1e-13)
        np.testing.assert_allclose(np.sqrt((residual**2).mean(0)), model["repeat_rmse"], atol=1e-13)
        drift = late[:, 5:]-design(late[:, 1:5], [0,0,0,1])@updated
        np.testing.assert_allclose(drift.mean(0), model["delayed"]["mean_residual"], atol=1e-13)
