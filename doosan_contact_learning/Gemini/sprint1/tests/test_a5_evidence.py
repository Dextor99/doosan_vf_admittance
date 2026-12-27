from hashlib import sha256
import json
import unittest

import numpy as np

from Gemini.sprint1.src.a4_evidence import group, load as a4_load, records
from Gemini.sprint1.src.a4_protocol import ENDPOINTS
from Gemini.sprint1.src.a5_closed import long_noise
from Gemini.sprint1.src.a5_evidence import load, validate
from Gemini.sprint1.src.a5_figures import curves
from Gemini.sprint1.src.a5_grid import PHASES
from Gemini.sprint1.src.a5_protocol import (CAL, XJC, CONTROLS, FUSION, GROUPS, OUT, PRIOR,
                                          REGIMES, calibrate, read)
from Gemini.sprint1.src.analyze_a5 import aggregate, audit_inputs, pairs, timings


class ArchivedAudit(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.audit = audit_inputs()

    def test_independent_calibration_and_noise_extension(self):
        for family in ("D13","A2"):
            budget = calibrate(family)
            for r in self.audit:
                if (r["family"]=="D13") != (family=="D13"):
                    continue
                expected = (budget.force,budget.torque) if r["budget"]==CAL else (.15,.010)
                np.testing.assert_allclose([r["eps_f"],r["eps_tau"]],expected,rtol=1e-12)
        self.assertGreaterEqual(len(long_noise(32)), 26000)

    def test_frozen_sources_and_no_unmatched_frames(self):
        old = {r["case"]:r for r in a4_load() if r["method"]==FUSION[0] and
               (r["stage"]=="preload" or r["cohort"]=="D13_xjc")}
        self.assertEqual(len(old), 176)
        for r in self.audit:
            ref = old[r["case"]]
            self.assertEqual(r["source"],ref["source"])
            if r["family"]=="D13":
                self.assertGreater(r["fork"],ref["fork"])
                continue
            self.assertEqual(r["prefix"],ref["prefix"])
            self.assertEqual(r["sample"],ref["sample"])
            if r["budget"]==XJC and r["model"]=="A4":
                self.assertEqual(r["sample_contains_truth"],ref["frame_contains_truth"])
                self.assertEqual(r["initial_check"],ref["joint_contains_truth"])
                self.assertAlmostEqual(r["nonempty_area_ratio"] or 0.,ref["area_ratio"],places=10)

    def test_membership_and_empty_set_accounting(self):
        for r in self.audit:
            self.assertEqual(r["frame_contains_truth"],r["frame_reason"]=="kept")
            self.assertEqual(r["initial_check"],r["initial_reason"]=="kept")
            if r["empty_joint"]:
                self.assertFalse(r["initial_check"] or r["frame_contains_truth"])
            else:
                self.assertTrue(0<=r["nonempty_area_ratio"]<=1.000001)


class PublishedEvidence(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = load("closed_loop_summary.csv")
        cls.grid = load("phase_grid.csv")
        cls.audit = audit_inputs()

    def test_no_leakage_or_hidden_fallback(self):
        validate(self.rows)
        i = next(i for i,r in enumerate(self.rows) if r["execution"]=="degraded_fallback")
        row = self.rows[i]
        for changes in (dict(phase="IV"),dict(prefix="x"),dict(sample=row["fork"]),
                        dict(decision="execute"),dict(strict_physically_seated=True),
                        dict(execution="strict"),dict(camera_x=99.),dict(turn=11.)):
            with self.assertRaises(ValueError):
                validate([*self.rows[:i],dict(row,**changes),*self.rows[i+1:]])
        self.assertEqual(len(group(self.rows,"prefix")),176)
        self.assertEqual(len(group(self.rows,"regime","case")),288)

    def test_regime_calibrated_and_xjc_grid_cells(self):
        self.assertEqual(len(self.grid),840)
        for r in self.grid:
            self.assertEqual(sum(r[p] for p in PHASES),r["n"])
            self.assertTrue(0<=r["IV_frame_retained"]<=r["IV"])
            self.assertAlmostEqual(sum(r[p+"_rate"] for p in PHASES),1.)
            self.assertEqual(sum(r[k] for k in ("empty_joint","yaw_envelope","translation")),r["V"])
            self.assertLessEqual(r["empty_with_visual_solution"],r["empty_joint"])
            for label,(radius,angle,indices) in REGIMES.items():
                if (r["radius"],r["angle"])!=(radius,angle) or r["group"] not in [GROUPS[j] for j in indices]:
                    continue
                s = [x for x in self.rows if (x["group"],x["regime"],x["method"])==
                     (r["group"],label,r["method"])]
                key = "phase" if r["budget"]==CAL else "xjc_phase"
                for p in PHASES:
                    self.assertEqual(sum(x[key]==p for x in s), r[p])
                if r["budget"]==CAL:
                    self.assertEqual(sum(x[key]=="IV" and x["frame_contains_truth"] for x in s),
                                     r["IV_frame_retained"])

    def test_failed_strict_decisions_have_both_window_measurements(self):
        for r in self.rows:
            if (r["method"] in FUSION and r["decision"]=="execute" and
                    not all(r[k] for k in ENDPOINTS)):
                self.assertAlmostEqual(min(r["pre_outer_mm"],r["post_outer_mm"]),
                                       r["min_outer_margin_mm"])
                self.assertIsNotNone(r["descent_lateral_peak_N"])

    def test_conditional_denominators_and_prior_control(self):
        for (regime,),s in group(self.rows,"regime").items():
            by = group(s,"method")
            self.assertEqual(set(m for m, in by),set(CONTROLS+FUSION))
            self.assertTrue(all(r["execution"]=="strict" for r in by[PRIOR,]))
            for m in FUSION:
                sub = by[m,]
                stats = read(OUT/"metrics.json")["regimes"][regime]["methods"][m]
                issued = sum(r["decision"]=="execute" for r in sub)
                self.assertEqual(stats["issued"],issued)
                for i,k in enumerate(ENDPOINTS):
                    passed = sum(r["strict_"+k] for r in sub)
                    self.assertEqual(stats["with_fallback"][i],passed+sum(
                        bool(r["fallback_only_"+k]) for r in sub))
                    if issued:
                        self.assertAlmostEqual(stats["conditional_errors"][i],(issued-passed)/issued)
                    else:
                        self.assertIsNone(stats["conditional_errors"])

    def test_fourfold_counts_and_undefined_rates(self):
        table = pairs(self.rows)
        saved = records(OUT/"closed_loop_pairs.csv")
        self.assertEqual(len(table),len(saved))
        self.assertTrue(any(r["left"]==PRIOR and r["phase"]=="IV" for r in table))
        for r,ref in zip(table,saved):
            for k,v in r.items():
                self.assertEqual(ref[k],"" if v is None else str(v))
            if not r["n"]:
                self.assertIsNone(r["net_rescue_rate"])
            else:
                self.assertEqual(r["n"],sum(r[k] for k in ("both","neither","left_only","right_only")))
                self.assertEqual(r["net_rescue_rate"],(r["right_only"]-r["left_only"])/r["n"])

    def test_theoretical_curves_and_geometric_scaling(self):
        for j in GROUPS:
            (strict,raw),radius,angle = curves(j)
            self.assertTrue(0<strict<raw)
            self.assertTrue(np.all(np.diff(radius)<1e-6))
            self.assertAlmostEqual(angle[-1],strict)
            self.assertLess(abs(radius[-1]),1e-4)
        self.assertGreater(curves(4)[0][0],curves(5)[0][0])

    def test_file_integrity_size_and_full_recomputation(self):
        metrics = read(OUT/"metrics.json")
        for file,digest in metrics["sha256"].items():
            self.assertEqual(sha256((OUT/file).read_bytes()).hexdigest(),digest)
        for k,v in aggregate(self.audit,self.grid,self.rows).items():
            self.assertEqual(metrics[k],json.loads(json.dumps(v)))
        self.assertEqual(read(OUT/"timing.json"),timings(self.audit,self.rows))
        files = [p for p in OUT.rglob("*") if p.is_file()]
        self.assertEqual({p.relative_to(OUT).as_posix() for p in files},
                         {"REPORT.md","metrics.json","timing.json","tests.log","phase_grid.csv",
                          "multipoint_audit.csv","closed_loop_summary.csv","closed_loop_pairs.csv",
                          "figures/phase_diagram_2d.png","figures/closed_loop_regimes.png"})
        self.assertLessEqual(sum(p.stat().st_size for p in files),5_000_000)
