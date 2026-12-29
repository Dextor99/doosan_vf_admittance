"""Archive invariants and offline geometry, runnable without OpenCV."""
import csv
import hashlib
import json
from pathlib import Path
import re
import unittest

import numpy as np
from scipy.spatial.transform import Rotation
import self_calibration as sc

ROOT = Path(__file__).resolve().parent
REPORT = json.loads((ROOT / "handeye_verify.json").read_text())
CFG = json.loads((ROOT / "calibration.json").read_text())


class TestArchive(unittest.TestCase):
    def test_byte_preservation(self):
        # Remove only the three newly inserted suffixes and their separating commas.
        data = (ROOT / "calibration.json").read_bytes().replace(b'\r\n', b'\n')
        for start, end in [(b'    "3_self_train23"', b'\n  },\n  "T_cam2end"'),
                           (b'    "train23_self_tsai"', b'\n  },\n  "b31b_candidate"'),
                           (b'  "b31b_candidate"', b'\n}')]:
            pos = data.index(b',\n' + start)
            data = data[:pos] + data[data.index(end, pos):]
        self.assertEqual(hashlib.sha256(data).hexdigest(),
                         "d84d211b2e132782608e837c9c6e9b3a9ecee9910276d2edd16eabd4e71edb13")
        first = (ROOT / "comparison.csv").read_bytes().replace(b'\r\n', b'\n')[:510]
        self.assertEqual(hashlib.sha256(first).hexdigest(),
                         "779c625f689ae3ee528064c535bd39a40e480cd69a338f876e490281b2d89a3b")

    def test_split(self):
        self.assertEqual(REPORT["train23"]["evaluation"], [3, 7, 11, 15, 19, 23, 27])
        self.assertEqual(REPORT["train23"]["fit"], sc.TRAIN.tolist())
        self.assertEqual(REPORT["all30"]["fit"], list(range(30)))
        self.assertFalse(set(sc.TRAIN) & set(sc.TEST))

    def test_candidates(self):
        intr, matrices = sc.candidates(REPORT)
        self.assertEqual(len(matrices), 10)
        for k, v in intr.items():
            self.assertEqual(v, CFG["intrinsics"][k])
        for k, v in matrices.items():
            self.assertEqual(v, CFG["T_cam2end"][k])
            r = np.array(v)[:3, :3]
            np.testing.assert_allclose(r.T @ r, np.eye(3), atol=1e-10)
            self.assertAlmostEqual(np.linalg.det(r), 1)
        with (ROOT / "comparison.csv").open() as f:
            rows = list(csv.reader(f))[17:]
        self.assertEqual([(r[0], int(r[1])) for r in rows],
                         [(k, n) for k in matrices for n in (30, 24, 7)])

    def test_metrics(self):
        for key in ("train23", "all30"):
            track = REPORT[key]
            self.assertEqual(track["disagreement"]["pairs"], 10)
            for result in track["solvers"].values():
                v = result["vs_fit"]
                self.assertAlmostEqual(np.linalg.norm(v["axis_rms_mm"]), v["xyz_mm"]["rms"])
                self.assertEqual(result["ax_xb"]["pairs"], 21 if key == "train23" else 435)
        for m, shift in REPORT["all30_vs_train23"].items():
            a, b = [np.array(REPORT[k]["solvers"][m]["T_cam2end"]) for k in ("train23", "all30")]
            np.testing.assert_allclose(sc.distance(a, b), [shift["mm"], shift["deg"]], atol=1e-10)

    def test_reference_is_train_only(self):
        base = np.tile(np.eye(4), (30, 1, 1))
        cam = base.copy()
        cam[:, 2, 3] = np.arange(30) + 350
        base[:, 2, 3] = -cam[:, 2, 3]
        base[sc.TEST, 0, 3] = 3
        base[sc.TEST, 1, 3] = 4
        result = sc.metrics(base, np.eye(4), cam, sc.TRAIN, sc.TEST)
        self.assertEqual(result["vs_fit"]["xyz_mm"]["rms"], 5)
        self.assertEqual(result["within_sample"]["xyz_mm"]["rms"], 0)

    def test_ax_xb(self):
        rng = np.random.default_rng(31)
        g = np.tile(np.eye(4), (30, 1, 1))
        g[:, :3, :3] = Rotation.random(30, random_state=rng).as_matrix()
        g[:, :3, 3] = rng.normal(size=(30, 3))
        x = np.array(CFG["T_cam2end"]["all30_self_horaud"])
        c = np.linalg.inv(g @ x)
        result = sc.metrics(g, x, c, sc.TRAIN, sc.TEST)
        self.assertLess(result["ax_xb"]["translation_mm"]["max"], 1e-9)
        self.assertLess(result["ax_xb"]["rotation_deg"]["max"], 1e-9)

    def test_public_artifacts(self):
        pattern = r"(?i)(?:[a-z]:[\\/]|/(?:home|Users)/|\b(?:\d{1,3}\.){3}\d{1,3}\b|(?<![\d.])\d{12,}\b|VID_[0-9a-f]{4})"
        for name in ("calibration.json", "handeye_verify.json", "comparison.csv", "REPORT.md"):
            self.assertIsNone(re.search(pattern, (ROOT / name).read_text(encoding="utf8")), name)


if __name__ == "__main__":
    unittest.main()
