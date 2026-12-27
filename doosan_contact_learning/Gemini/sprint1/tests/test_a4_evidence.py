import json
import unittest

import numpy as np

from Gemini.sprint1.src.a2_geometry import FIXTURES
from Gemini.sprint1.src.a4_baselines import baseline
from Gemini.sprint1.src.a4_evidence import audit, group, load, records
from Gemini.sprint1.src.a4_probe import extended_noise, sense
from Gemini.sprint1.src.a4_protocol import (CAL, CONSERVATIVE, ENDPOINTS, METHODS, OUT,
                                          PURE, SENS, calibrate, jobs)
from Gemini.sprint1.src.analyze_a4 import metrics, pairs, summary, timings
from Gemini.sprint1.src.continuous_fusion import decide
from assembly_lab.v7_height import inputs
from assembly_lab.v7_joint import disturbance
from experiments.v70_ablation import OUT as ARCHIVE


class ProtocolTests(unittest.TestCase):
    def test_calibration_streams_and_fixed_budget(self):
        b = calibrate()
        self.assertEqual(b.name, CAL)
        # Pin the independent pre-run statistic, not any test set residual.
        np.testing.assert_allclose([b.force, b.torque], [.06099269490155, .00197821608702], rtol=1e-10)
        self.assertEqual((CONSERVATIVE.force, CONSERVATIVE.torque), (.15, .010))
        np.testing.assert_array_equal(extended_noise(32)[:9000], disturbance(65))

    def test_sensor_input_rejects_unarrived_and_blocked_forks(self):
        info = dict(fork=100, sample=99, stop="", camera=[1., 1., 1.],
                    z=40., wrench=[1., 0., 1., 0., 0., 0.])
        with self.assertRaises(ValueError):
            sense((4, 0, 0), info, CONSERVATIVE)
        info["sample"] = 98
        obs = sense((4, 0, 0), info, CONSERVATIVE)
        self.assertEqual(obs.fixture, FIXTURES[4])
        info["stop"] = "probe_load"
        with self.assertRaises(ValueError):
            sense((4, 0, 0), info, CONSERVATIVE)

    def test_offline_scores_do_not_change_observation(self):
        info = dict(fork=100, sample=98, stop="", camera=[1., 1., 1.],
                    z=40., wrench=[1., 0., 1., 0., 0., 0.])
        obs = sense((4, 0, 0), info, CONSERVATIVE)
        masked = dict(info, fresh_camera=[12., 1., 1.], true_pose=[5., 2., 1.],
                      contact_id="post", floor=50., future_wrench=[1.]*6)
        self.assertEqual(obs, sense((4, 30, 0), masked, CONSERVATIVE))

    def test_protocol_sizes(self):
        self.assertEqual(len(list(jobs())), 176)
        self.assertEqual(sum(h > 0 for _, _, h in jobs()), 48)
        for i in (4, 5, 8, 9):
            self.assertEqual({p for j, p, h in jobs() if j == i}, set(range(32)))


class LedgerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = load()

    def test_full_matrix_and_no_unpaired_abstentions(self):
        audit(self.rows)
        self.assertEqual(len(self.rows), 2720)
        for m, n in ((METHODS[4], 352), (METHODS[5], 352), (PURE, 352), (SENS, 256)):
            self.assertEqual(sum(r["method"] == m for r in self.rows), n)
        with self.assertRaises(ValueError):
            audit(self.rows[:-1])

    def test_detect_prefix_gate_endpoint_and_leakage_tampering(self):
        i = next(i for i, r in enumerate(self.rows) if r["method"] == METHODS[4])
        r = self.rows[i]
        for change in (dict(prefix="other"), dict(decision="execute", yaw_ok=False),
                       dict(sample=r["fork"]), dict(cap_mm=1.), dict(phase="III"),
                       dict(physically_seated=not r["physically_seated"])):
            with self.assertRaises(ValueError):
                audit([*self.rows[:i], dict(r, **change), *self.rows[i+1:]])

    def test_d13_archive_reconstructs_masked_decision_for_both_budgets(self):
        with np.load(ARCHIVE/"p32_h20.npz", allow_pickle=False) as archive:
            prefix = archive["prefix"]
        end = len(prefix)-1
        ticks = end+np.arange(-82, 0, 20)
        info = dict(fork=end, sample=end-2, stop="", camera=inputs(32)[1],
                    z=prefix[ticks, 3].mean(), wrench=(prefix[ticks, 8:14]+disturbance(65)[ticks]).mean(0))
        for budget in (calibrate(), CONSERVATIVE):
            obs = sense((-1, 32, 20), info, budget)
            for r in self.rows:
                if r["case"] != "D13-32-H20" or r["budget"] != budget.name:
                    continue
                proposal = (decide(obs, r["cap_mm"]) if r["cap_mm"] is not None
                            else baseline(r["method"], obs))
                np.testing.assert_allclose(proposal["action"], [r["dx_mm"], r["dy_mm"], r["turn_deg"]], atol=1e-6)
                self.assertEqual(proposal["decision"], r["decision"])

    def test_preload_windows_and_source_pairing(self):
        groups = group([r for r in self.rows if r["method"] == METHODS[0] and r["stage"] != "no_frame"], "case")
        self.assertEqual(len(groups), 128)
        for block in groups.values():
            light, pressed = sorted(block, key=lambda r: r["stage"])
            self.assertEqual(light["prefix"], pressed["source"])
            self.assertGreater(pressed["fork"], light["fork"])
            self.assertGreaterEqual(pressed["block_min_N"], 3.)
            self.assertLessEqual(pressed["block_max_N"], 4.5)
            self.assertEqual(pressed["samples"], 50)

    def test_a2_light_controls_reproduce_slow_branches(self):
        from Gemini.sprint1.src.run_a2 import OUT as A2
        old = {(r["case"], r["method"]): r for r in records(A2/"summary.csv")
               if r["arm"] == "slow_3ms"}
        controls = {METHODS[0]: "M1_vision_only", METHODS[1]: "M3_wrench_vis_yaw",
                    PURE: "M2_wrench_pure"}
        hits = 0
        for r in self.rows:
            if r["stage"] == "light" and r["method"] in controls:
                ref = old[r["case"], controls[r["method"]]]
                for k in (*ENDPOINTS, "reason"):
                    self.assertEqual(str(r[k]), ref[k])
                for k in ("steps", "peak_force_N", "peak_moment_Nm", "min_outer_margin_mm"):
                    self.assertAlmostEqual(r[k], float(ref[k]), places=7)
                hits += 1
        self.assertEqual(hits, 384)

    def test_strict_and_fallback_are_separate(self):
        sub = [r for r in self.rows if r["method"] == METHODS[5]]
        stats = summary(sub)
        self.assertEqual(stats["issued"]+stats["abstained"], len(sub))
        self.assertEqual(sum(stats["phases"].values()), len(sub))
        self.assertEqual(stats["phases"]["V"], stats["abstained"])
        for i, k in enumerate(ENDPOINTS):
            self.assertEqual(stats["with_fallback"][i], stats["strict"][i]+stats["fallback_only"][i])
            self.assertEqual(stats["fallback_only"][i], sum(bool(r["fallback_only_"+k]) for r in sub))

    def test_published_pairs_and_undefined_iv_rates(self):
        table = pairs(self.rows)
        saved = records(OUT/"pairs.csv")
        self.assertEqual(len(table), len(saved))
        for r, ref in zip(table, saved):
            for k, v in r.items():
                self.assertEqual(ref[k], "" if v is None else str(v))
            if not r["n"]:
                self.assertIsNone(r["net_rescue_rate"])
            else:
                self.assertEqual(r["n"], sum(r[k] for k in ("left_only", "right_only", "both", "neither")))

    def test_recomputed_quantiles_and_all_aggregates(self):
        actual = json.loads(json.dumps(metrics(self.rows)))
        expected = json.loads((OUT/"metrics.json").read_text())
        for k in actual.keys()-{"environment"}:
            self.assertEqual(actual[k], expected[k], k)
        self.assertEqual(timings(self.rows), json.loads((OUT/"timing.json").read_text()))

    def test_only_small_review_files(self):
        allowed = {"summary.csv", "pairs.csv", "timing.json", "metrics.json", "tests.log",
                   "REPORT.md", "figures/fusion_comparison.png"}
        files = [p for p in OUT.rglob("*") if p.is_file()]
        self.assertEqual({p.relative_to(OUT).as_posix() for p in files}, allowed)
        self.assertLessEqual(sum(p.stat().st_size for p in files), 5_000_000)
