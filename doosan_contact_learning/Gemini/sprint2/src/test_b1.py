"""Offline B1 verification. No robot driver, port, or network calls."""
import json
import struct
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from b1_xjc import REQUEST, OUT, FS, crc, decode
from b1_static import evaluate, gate, G
from b1_history import audit
from b1_analysis import calibration, design, fit, means, noise, rho, PARAMS


def frames(duration, w):
    t = np.arange(1, int(duration*50)+1)/50.
    return np.column_stack((t, np.tile(w, (len(t), 1))))


class Static(unittest.TestCase):
    def test_legacy_fc04(self):
        self.assertEqual(REQUEST.hex(), "01040000000cf00f")
        values = (1., -2., -167.125, .5, -.125, 2.5)
        data = b"\x01\x04\x18"+struct.pack(">6f", *values)
        np.testing.assert_array_equal(decode(data+crc(data)), values)

    def test_bad_frames(self):
        for header in (b"\x00\x04\x18",b"\x01\x03\x18",b"\x01\x04\x17"):
            data = header+bytes(24)
            with self.assertRaises(ValueError):
                decode(data+crc(data))
        data = b"\x01\x04\x18"+struct.pack(">f", float("inf"))+bytes(20)
        for frame in (data+crc(data), data[:-1], data+b"00"):
            with self.assertRaises(ValueError):
                decode(frame)

    def check(self, axial=1., coupling=0., remainder=0.):
        base = np.array([3., 34., -167., -.86, -.16, .29])
        weight = .5*G
        return evaluate([frames(10, base), frames(5, base+[coupling*weight,0,axial*weight,0,0,0]),
                         frames(5, base+[0,0,remainder,0,0,0])], .5)["passed"]

    def test_gate_accepts_both_sensor_signs(self):
        self.assertTrue(self.check(-1., .04, .29))
        self.assertTrue(self.check(1.049))

    def test_three_independent_rejections(self):
        self.assertFalse(self.check(.949))
        self.assertFalse(self.check(coupling=.101))
        self.assertFalse(self.check(remainder=.301))
        self.assertFalse(self.check(0.))

    def test_public_static_evidence(self):
        import csv
        x = np.loadtxt(OUT/"b1_static_trace.csv", delimiter=",", skiprows=1)
        with (OUT/"b1_linearity.csv").open() as f:
            records = [row for row in csv.DictReader(f) if row["phase"] == "empty"]
        self.assertEqual(len(records), 6)
        self.assertGreaterEqual(x[-1, 0], 10.)
        for i, r in enumerate(records):
            self.assertEqual(int(r["n"]), len(x))
            self.assertAlmostEqual(float(r["raw_mean"]), x[:, i+1].mean())
            self.assertAlmostEqual(float(r["sample_sd"]), x[:, i+1].std(ddof=1))
            self.assertLess(float(r["peak_fraction_fs"]), 1.)
            self.assertAlmostEqual(float(r["Hz"]), (len(x)-1)/(x[-1, 0]-x[0, 0]))

    def test_missing_measurements_never_pass(self):
        with TemporaryDirectory() as name, patch("b1_static.LOCAL", Path(name)):
            with self.assertRaises(RuntimeError):
                gate()

    def test_saturation_duration_and_mass(self):
        for mass in (0, np.nan, -1., 30.):
            with self.assertRaises(ValueError):
                evaluate([frames(10, np.zeros(6))]*3, mass)
        for bad in (frames(5, FS),frames(4, np.zeros(6))):
            with self.assertRaises(ValueError):
                evaluate([frames(10, np.zeros(6)),bad,frames(5, np.zeros(6))], .5)


class Gravity(unittest.TestCase):
    def setUp(self):
        self.theta = np.array([.6,.002,-.003,.04,3.,34.,-167.,.1,.2,.3])
        self.mount = Rotation.from_euler("z", 30, degrees=True)
        self.q = Rotation.random(10, random_state=8)
        self.blocks = []
        for r in self.q:
            g = (r*self.mount).inv().apply([0., 0., -G])
            w = np.r_[self.theta[0]*g, np.cross(self.theta[1:4], g)]+self.theta[4:]
            self.blocks.append(frames(2., np.r_[w,r.as_quat()]))

    def test_mount_and_first_moment(self):
        model, _, _, err = calibration(self.blocks, self.mount.as_quat())
        np.testing.assert_allclose(list(model["parameters"].values()), self.theta, atol=1e-10)
        np.testing.assert_allclose(err, 0., atol=1e-10)

    def test_strict_split(self):
        self.blocks[-1][:, 3] += 1.
        model, _, _, _ = calibration(self.blocks, self.mount.as_quat())
        self.assertAlmostEqual(model["train"]["rmse"][2], 0.)
        self.assertAlmostEqual(model["held_out"]["rmse"][2], 1/np.sqrt(3))

    def test_fails_on_repeated_orientation_and_bad_mount(self):
        with self.assertRaises(ValueError):
            calibration(self.blocks[:1]*10, self.mount.as_quat())
        with self.assertRaises(ValueError):
            design(self.q.as_quat(), [0.,0.,0.,0.])
        with self.assertRaises(ValueError):
            fit(np.zeros((10,6,10)),np.ones((10,6)),np.arange(10)<7)

    def test_historical_15_5(self):
        m, _, _, _, train = audit(OUT/"historical_20_poses.csv")
        self.assertEqual(train.sum(), 15)
        self.assertEqual(m["rank"], 10)
        self.assertAlmostEqual(m["parameters"]["signed_mass"], .54652164628347755)
        self.assertAlmostEqual(m["held_out"]["rmse"][2], .147341, places=6)
        self.assertEqual(tuple(m["parameters"]), tuple(PARAMS))
        ref = json.loads((OUT/"historical_20_model.json").read_text())
        np.testing.assert_allclose(ref["held_out"]["max_abs"],m["held_out"]["max_abs"])

    def test_twenty_pose_split(self):
        _, qs, y, _, train = audit(OUT/"historical_20_poses.csv")
        blocks = [frames(2., np.r_[w,q]) for q,w in zip(qs,y)]
        model, _, _, err = calibration(blocks, [0.,0.,0.,1.])
        self.assertEqual(model["train"]["n"], 15)
        self.assertEqual(model["held_out"]["n"], 5)
        self.assertAlmostEqual(float(np.sqrt(np.mean(err[~train, 2]**2))), .147341, places=6)

    def test_unknown_mass_cannot_identify_common_force_gain(self):
        # Scaling all force channels scales inferred mass without altering relative fit.
        q = self.q.as_quat()
        a = design(q, self.mount.as_quat())
        y = a@self.theta
        y[:, :3] *= 1.1
        model, residual = fit(a, y, np.arange(10)<7)
        self.assertAlmostEqual(model["parameters"]["signed_mass"], self.theta[0]*1.1)
        np.testing.assert_allclose(residual, 0., atol=1e-10)

    def test_window_alignment_and_order(self):
        v = np.arange(300).reshape(100,3)
        np.testing.assert_array_equal(means(v, 50), [v[i:i+50].mean(0) for i in range(51)])
        self.assertAlmostEqual(np.linalg.norm(means(np.array([[1.,0.,0.],[-1.,0.,0.]]), 2)), 0.)

    def test_noise_retains_model_residual_and_slow_drift(self):
        model, _, _, _ = calibration(self.blocks, self.mount.as_quat())
        block = frames(60., self.blocks[0][0, 1:])
        block[:, 1] += .02+.001*block[:, 0]
        s = noise(block, model, z_mm=-20., radius_mm=35., dz_mm=.5, mu=.18)
        self.assertAlmostEqual(s["Hz"], 50.)
        self.assertAlmostEqual(s["acf1"][0], 1.)
        self.assertAlmostEqual(s["drift_last5_minus_first5"][0], .055, places=4)
        self.assertEqual(s["windows"]["50"]["n"], len(block)-49)
        self.assertAlmostEqual(s["windows"]["1"]["force_N"]["max"], .08)
        self.assertEqual(set(s["windows"]), {"1","10","25","50"})

    def test_moment_units_and_undefined_bound(self):
        self.assertIsNone(rho(.5,.5,.01,20,30,.5,.18))
        self.assertAlmostEqual(rho(2,.1,.01,-20,30,.5,.18), (10+5+.5*.18*2.1)/2)
