from copy import deepcopy
import itertools
import json
import unittest

import numpy as np

from experiments import identify as ident
from policy.load_model import features, predict, geometry_half_width


class LoadTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = json.loads(ident.CONFIG.read_bytes())
        cls.source = ident.Archive(cls.cfg)
        cls.train = list(cls.source.samples("model_fit"))
        cls.model, cls.ranks = ident.fit(cls.train, cls.cfg)
        cls.validation = list(cls.source.samples("validation"))
        cls.case = next(s for s in cls.train if s["modes"] == ["inside"])

    def test_frozen_roles_and_checksums(self):
        self.assertEqual((len(self.train), len(self.validation)), (60, 21))
        self.assertFalse({s["group_id"] for s in self.train} &
                         {s["group_id"] for s in self.validation})
        self.assertTrue(all("error" not in s for s in self.validation))
        with self.assertRaises(ValueError):
            list(self.source.samples("residual_cal"))
        with self.assertRaises(ValueError):
            ident.fit(self.train+self.validation, self.cfg)
        with self.assertRaises(ValueError):
            ident.fit(self.train+self.train[:1], self.cfg)
        with self.assertRaisesRegex(ValueError, "digest"):
            ident.Archive(dict(self.cfg, source_manifest_sha256="bad"))

    def test_rank_and_degenerate_design(self):
        self.assertEqual(len(self.ranks), 6)
        self.assertTrue(all(r["effective_rank"] == r["columns"] == 13 for r in self.ranks))
        with self.assertRaisesRegex(ValueError, "rank"):
            ident.fit_block([self.case]*20, "moment", self.cfg)

    def test_si_coefficients_against_augmented_least_squares(self):
        group = [s for s in self.train if "inside" in s["modes"]]
        for block, sl in ident.BLOCKS.items():
            params = self.model["modes"]["inside"][block]
            x = np.array([np.r_[features(s["view"], s["delta"], block), s["error"]] for s in group])
            xn = (x-x.mean(0))/x.std(0)
            y = np.array([s["targets"][2, sl] for s in group])
            ridge = np.eye(12)*np.sqrt(self.cfg["ridge"])
            coef = np.linalg.lstsq(np.vstack([xn, ridge]),
                                   np.vstack([y-y.mean(0), np.zeros((12, 3))]), rcond=None)[0]
            nominal = np.r_[x[0, :9], np.zeros(3)]
            expected = y.mean(0)+(nominal-x.mean(0))/x.std(0) @ coef
            pred = predict(self.model, "inside", 60, group[0]["view"], group[0]["delta"])
            np.testing.assert_allclose(pred[sl], expected, atol=1e-13)
            self.assertEqual(len(params["horizons"]), 5)

    def test_geometry_box_is_not_an_oracle(self):
        width = np.array([.00012, .00012, .0001])
        bound = geometry_half_width(self.model, "inside", 20, width)
        c = np.vstack([b["horizons"]["20"]["C"] for b in self.model["modes"]["inside"].values()])
        values = [abs(c @ (sign*width)) for sign in itertools.product([-1, 1], repeat=3)]
        np.testing.assert_allclose(bound, np.max(values, axis=0))
        with self.assertRaises(ValueError):
            geometry_half_width(self.model, "inside", 20, -width)

    def test_forecast_causality_negative_and_positive_controls(self):
        log = self.source.read(self.case["episode_id"]+"/sensors.json")
        messages = {k:[r["message"] for r in log["arrivals"] if r["message"]["channel"] == k]
                    for k in ("vision", "wrist", "pose")}
        def forecast():
            view = ident.project(messages, 600, .0005, self.source.cfg["sensors"])
            view.update(true_error_m=[1., 2., 3.], Y=99, path="future")
            return predict(self.model, "inside", 60, view, self.case["delta"])
        original = predict(self.model, "inside", 60, self.case["view"], self.case["delta"])
        for k, key in (("wrist", "wrench"), ("vision", "tip_m")):
            for msg in messages[k]:
                if msg["received"] > 600:
                    msg["value"][key][0] += .1
        np.testing.assert_array_equal(original, forecast())
        for k, key in (("wrist", "wrench"), ("vision", "tip_m")):
            current = [msg for msg in messages[k] if msg["received"] <= 600][-1]
            before = deepcopy(current["value"])
            current["value"][key][0] += .001
            self.assertFalse(np.array_equal(original, forecast()))
            current["value"] = before

    def test_invalid_history_units_and_scope(self):
        for key in ("wrist", "vision", "pose"):
            view = deepcopy(self.case["view"])
            view[key]["age_s"] = .5
            with self.assertRaises(ValueError):
                predict(self.model, "inside", 20, view, self.case["delta"])
        for ms, delta in [(30, [0]*3), (20, [0]*6), (20, [np.nan]*3)]:
            with self.assertRaises(ValueError):
                predict(self.model, "inside", ms, self.case["view"], delta)

    def test_direction_counts_and_separate_metrics(self):
        rows, metrics, directions = ident.evaluate(self.model, self.validation)
        self.assertEqual((len(rows), len(metrics), len(directions)), (105, 30, 42))
        self.assertTrue(all(r["families"] == 1 for r in directions))
        for r in rows:
            for block, sl in ident.BLOCKS.items():
                residual = [r[key]-r["pred_"+key] for key in ident.CHANNELS[sl]]
                self.assertAlmostEqual(r[block], np.linalg.norm(residual))
