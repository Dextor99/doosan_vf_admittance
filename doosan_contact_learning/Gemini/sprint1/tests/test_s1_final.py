"""Independent analytic, protocol and paired evidence checks for S1-Final."""
from collections import Counter
from dataclasses import fields
from hashlib import sha256
from inspect import signature
import json
import unittest

import numpy as np
from scipy.spatial import ConvexHull

from Gemini.sprint1.src.a2_geometry import Fixture, tolerance
from Gemini.sprint1.src.a4_evidence import group, records
from Gemini.sprint1.src.a4_protocol import CONSERVATIVE, ENDPOINTS, SensorInput
from Gemini.sprint1.src.a4_baselines import baseline
from Gemini.sprint1.src.a5_protocol import read
from Gemini.sprint1.src.a6_gsp import M1, PRIOR, BLIND, M4, F2, certify
from Gemini.sprint1.src.a6_set_carving import Reading, Vision, initial
from Gemini.sprint1.src.run_a2 import cohort
from Gemini.sprint1.src.s1_final_geometry import G5, PENTAGON, cad, specimen, disk_area, probability
from Gemini.sprint1.src.s1_final_policy import Controller, PG, RIGID, METHODS, tier, solve, outer_m4
from Gemini.sprint1.src.s1_final_run import OUT, SPECS, jobs, initial_pose, key, noise_stream, setup
from Gemini.sprint1.src.s1_final_archive import replay, vision
from Gemini.sprint1.src.s1_final_evidence import (audit, clustered, dominates, inputs, metrics, pairs,
                                                    strata, timing)


def camera(shape=G5, c=1., w=1.5, r=.5, yaw=.25):
    return Vision(Fixture(shape, None, c), w, (.55, -1., .7), r, yaw)


class Geometry(unittest.TestCase):
    def test_asymmetric_pentagon_strict_convexity_and_uniform_gaps(self):
        p, n, b = cad(camera().fixture)
        np.testing.assert_array_equal(p, PENTAGON)
        self.assertEqual(len(ConvexHull(p).vertices), 5)
        np.testing.assert_array_equal(np.ptp(p, axis=0), [64., 44.])
        self.assertEqual(len(set(np.linalg.norm(np.roll(p, 1, axis=0)-p, axis=1))), 5)
        np.testing.assert_allclose(b-(p@n.T).max(axis=0), 1.)
        np.testing.assert_allclose(np.linalg.norm(n, axis=1), 1.)

    def test_native_walls_match_cad_and_bevel(self):
        for mode, shape, i in jobs():
            if i:
                continue
            c, w, _, _ = SPECS[mode]
            f = Fixture(shape, None, c)
            d = specimen(f, (0.,)*5, w)
            self.assertEqual(d.contact_ms, 3.)
            self.assertTrue(all(a.friction == .18 for a in d.parts))
            if shape.startswith("G2"):
                self.assertEqual(d.parts[1].size[2:], (c, 20., w))
                continue
            p, n, b = cad(f)
            np.testing.assert_array_equal(d.parts[-1].outline, p)
            for wall, normal, bound in zip(d.parts[1:-1], n, b, strict=True):
                angle = np.radians(wall.angles[2])
                np.testing.assert_allclose([np.cos(angle), np.sin(angle)], normal, atol=1e-12)
                np.testing.assert_allclose(wall.pos[:2], normal*bound)
                self.assertEqual(wall.outline[-2:], ((w, 20.), (0., 20.-w)))

    def test_circle_intersection_area_including_tangent(self):
        q = np.array([[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]])
        for p, target in ((q, np.pi), (q*.25, .25), (q+[1., 0.], np.pi/2),
                          (q+[1., 1.], np.pi/4), (q+[2., 0.], 0.)):
            self.assertAlmostEqual(disk_area(p, 1.), target, places=12)
            self.assertAlmostEqual(disk_area(p[::-1], 1.), target, places=12)

    def test_prior_exact_zero_yaw_and_no_position_dependency(self):
        # All G4 straight-wall residuals are 1 at yaw zero. The chamfered
        # corner removes a right isosceles triangle of leg length 2-sqrt(2).
        f = Fixture("G4_cut_rect", None, .5)
        expected = (4.-.5*(2.-np.sqrt(2.))**2)/(9*np.pi)
        self.assertAlmostEqual(probability(f, .5, 3., 0.), expected)
        self.assertAlmostEqual(probability(f, .5, .2, .25), 1.)
        self.assertEqual(list(signature(probability).parameters)[:4],
                         ["f", "bevel", "radius", "yaw_error"])

    def test_yaw_quadrature_refinement_and_disk_outer_approximation(self):
        for mode, shape, i in jobs():
            if i:
                continue
            c, w, r, a = SPECS[mode]
            f = Fixture(shape, None, c)
            p = probability(f, w, r, a)
            self.assertTrue(0 <= p <= 1)
            self.assertAlmostEqual(p, probability(f, w, r, a, step=.0625), delta=1e-4)
            self.assertEqual(p >= .5, probability(f, w, r, a, polygon=True) >= .5)


class Protocol(unittest.TestCase):
    def test_seed_independence_and_stratification(self):
        poses = [initial_pose(j) for j in jobs()]
        self.assertEqual(len(set(poses)), 192)
        self.assertFalse(set(poses).intersection(tuple(p) for j in range(10) for p in cohort(j)[0]))
        for mode in SPECS:
            for name in set(j[1] for j in jobs() if j[0] == mode):
                block = np.array([initial_pose(j) for j in jobs() if j[:2] == (mode, name)])
                n = len(block)
                self.assertEqual(n, 32 if name == G5 else 16)
                x, y, yaw, roll, pitch = block.T
                for a in ((np.hypot(x, y)-1.5)/4.5, (np.arctan2(y, x)/(2*np.pi))%1,
                          (yaw+6)/12, roll+.5, pitch+.5):
                    self.assertEqual(sorted((a*n).astype(int)), list(range(n)))

    def test_identical_stream_within_pose_only(self):
        it = iter(jobs())
        j, k = next(it), next(it)
        a, stream, v = setup(j)
        self.assertEqual(a.model.nv, 6)
        self.assertEqual(a.dt, .0005)
        np.testing.assert_array_equal(stream, noise_stream(j))
        self.assertFalse(np.array_equal(stream, noise_stream(k)))
        self.assertEqual(v, setup(j)[2])

    def test_visible_channels_and_hard_boundary(self):
        self.assertEqual([f.name for f in fields(Vision)], ["fixture","bevel","camera","radius","yaw_error"])
        self.assertEqual([f.name for f in fields(Reading)], ["z","wrench"])
        self.assertEqual(list(signature(Controller).parameters), ["v","method"])
        self.assertEqual(list(signature(Controller.observe).parameters), ["self","last","reading"])
        self.assertEqual(tier(True, 0.), 1)
        self.assertEqual(tier(False, .5), 2)
        self.assertEqual(tier(False, np.nextafter(.5, 0.)), 3)

    def test_rigid_ablation_changes_gate_on_boundary_probe(self):
        v = camera(r=1.)
        p, r = Controller(v), Controller(v, RIGID)
        self.assertEqual(p.start().status, "phase_II")
        self.assertEqual(r.start().status, "probe")
        self.assertEqual((p.route["tier"], r.route["tier"]), (1, 2))

    def test_tier_one_and_cap_bounds(self):
        for shape in ("G2_d_outer_only", "G4_cut_rect", G5):
            v = camera(shape)
            ctrl = Controller(v)
            d = ctrl.start()
            self.assertEqual(d.status, "phase_II")
            if shape != G5:
                self.assertEqual(solve(v, initial(v), .5), certify(v, initial(v), .5))
            p = Controller(camera(shape, .6, .5, 2., .5))
            p.start()
            self.assertEqual(p.route["cap"], .25)
            self.assertEqual(p.branch, BLIND)

    def test_m4_outer_formula_matches_a4(self):
        for shape in ("G2_d_outer_only", "G4_cut_rect"):
            v = camera(shape, r=2.6)
            for fz in (.2, 2., 3.7):
                sig = Reading(19.92, (.3, -.1, fz, .02, -.03, 0.))
                obs = SensorInput(v.fixture, None, v.camera, v.radius, v.yaw_error, sig.z+20.,
                                  sig.wrench, CONSERVATIVE)
                expected = baseline(M4, obs)["action"]
                np.testing.assert_allclose(outer_m4(v, sig), expected, atol=1e-12)
            for z in (19., 18.4):
                u, b = Controller(v), Controller(v, M4)
                self.assertEqual(u.observe(u.start(), Reading(z, sig.wrench)).action,
                                 b.observe(b.start(), Reading(z, sig.wrench)).action)

    def test_blind_budget_in_place_and_deepest(self):
        v = camera(G5, .6, .5, 2., .5)
        for depth, stop in ((.41, "blind_bevel"), (1.01, "entered")):
            ctrl = Controller(v)
            d = ctrl.start()
            end = ctrl.observe(d, Reading(20.-depth, (0.,)*6))
            self.assertEqual(end.status, stop)
            self.assertEqual(end.action, d.action)
        ctrl = Controller(v)
        d = ctrl.start()
        points = []
        for z in (19.9, 19.8, 19.7, 20.):
            points.append(d.action)
            d = ctrl.observe(d, Reading(z, (0.,)*6))
        self.assertEqual(d.status, "blind_deepest")
        self.assertEqual(d.action, points[2])
        np.testing.assert_allclose(np.linalg.norm(np.subtract(points[1:], points[0]), axis=1), 1.2)


class Published(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows, cls.audit = inputs()
        cls.groups = strata(cls.rows, cls.audit)
        cls.data = read(OUT/"metrics.json")
        cls.index = group(cls.rows, "case", "method")

    def test_complete_paired_matrix_and_all_endpoints(self):
        audit(self.rows, self.audit)
        self.assertEqual(len(self.rows), 256*6+192*5)
        self.assertEqual(Counter(a["dataset"] for a in self.audit), {"A":256,"B":192})
        self.assertEqual(set(a["case"] for a in self.audit if a["dataset"]=="B"),
                         {key(j) for j in jobs()})
        for a in self.audit:
            self.assertEqual(a["cap"], min(.5, .5*a["bevel"]))
            self.assertEqual(tolerance(a["c_out_mm"]), .1 if a["c_out_mm"] >= 1. else .05)

    def test_tampering_detected(self):
        for change in (dict(source="scored_oracle"), dict(camera_yaw=100.), dict(cap=1.)):
            with self.assertRaises(ValueError):
                audit(self.rows, [dict(self.audit[0], **change), *self.audit[1:]])
        for change in (dict(trajectory="mismatch"), dict(physically_seated=False),
                       dict(peak_force_N=15.), dict(tol_out_mm=3.)):
            with self.assertRaises(ValueError):
                audit([dict(self.rows[0], **change), *self.rows[1:]], self.audit)

    def test_online_replay_every_geometry_and_error_regime(self):
        for block in group(self.audit, "mode", "shape", "c_out_mm").values():
            a = block[0]
            v = vision(a)
            r = self.index[a["case"], PG][0]
            route, _ = replay(v, PG, json.loads(r["probes"]), [r["ux"],r["uy"],r["phi"]], r["decision"])
            for k, val in route.items():
                self.assertEqual(a[k], val)
            rigid = Controller(v, RIGID)
            rigid.start()
            self.assertEqual(a["rigid_tier"], rigid.route["tier"])
            with self.assertRaises(ValueError):
                replay(v, PG, json.loads(r["probes"]), [1.e5,0.,0.], r["decision"])

    def test_tier_execution_and_rigid_source(self):
        for a in self.audit:
            pg = self.index[a["case"], PG][0]
            if a["tier"] == 1:
                self.assertEqual(pg["probes_used"], 0)
                self.assertEqual(pg["decision"], "phase_II")
            else:
                ref = self.index[a["case"], M4 if a["tier"] == 2 else BLIND][0]
                self.assertEqual(ref["trajectory"], pg["trajectory"])
                self.assertTrue(1 <= pg["probes_used"] <= (1 if a["tier"] == 2 else 4))
            rigid = self.index[a["case"], a["rigid_source"]][0]
            self.assertEqual(rigid["trajectory"], a["rigid_trajectory"])
            if a["rigid_tier"] == 1:
                self.assertEqual(rigid["method"], PRIOR)

    def test_agreeing_actions_have_identical_history(self):
        for (case,), block in group(self.rows, "case").items():
            seen = {}
            for r in block:
                command = (r["probes"], r["ux"], r["uy"], r["phi"],
                           r["decision"] in ("entered","blind_bevel"))
                self.assertEqual(seen.setdefault(command, r["trajectory"]), r["trajectory"])

    def test_early_stops_cannot_manufacture_a_release_window(self):
        for r in self.rows:
            if r["load"]:
                self.assertFalse(any(r[k] for k in ENDPOINTS))
                self.assertFalse(r["release_step"])
                for field in ("pre_mm","post_mm","slip_mm"):
                    self.assertIsNone(r[field])
            elif r["release_step"]:
                self.assertAlmostEqual(min(r["pre_mm"], r["post_mm"]), r["min_outer_margin_mm"])

    def test_physical_vs_strict_f2_and_held_out_fairness(self):
        cells = self.data["cells"]
        original = read(OUT.parent/"A6/metrics.json")["conditions"]
        for label in ("C0","H1","H2"):
            a = original[label+"/"+F2]
            self.assertEqual(cells[label][F2]["counts"][:3], a["with_fallback"])
            self.assertEqual(cells[label][F2+"_strict"]["counts"][:3], a["strict"])
        for m in METHODS:
            self.assertEqual(cells["ALL"][m]["n"], 448)
            self.assertEqual(cells["B"][m]["n"], 192)
            self.assertEqual([cells[k][m]["n"] for k in SPECS], [32]*6)
            for i in range(4):
                self.assertEqual(cells["ALL"][m]["counts"][i],
                                 sum(cells[k][m]["counts"][i] for k in ("A","B1","B2")))

    def test_exact_pairs_and_correlated_pose_sensitivity(self):
        saved = records(OUT/"pairs.csv")
        expected = pairs(self.groups)
        self.assertEqual(len(saved), len(expected))
        for raw, row in zip(saved, expected):
            self.assertEqual(raw, {k:str(v) for k,v in row.items()})
            self.assertEqual(row["n"], sum(row[k] for k in ("both","neither","left_only","right_only")))
            if row["scope"] == "ALL":
                self.assertEqual(row["unique_poses"], 320)
            if row["scope"] == "B":
                self.assertAlmostEqual(row["pose_swap_p"], row["mcnemar_exact_p"])
        self.assertEqual(clustered({"x":2, "y":2}), .5)
        self.assertEqual(clustered({"x":0}), 1.)

    def test_pareto_and_serial_timing_recomputed(self):
        a = dict(counts=[5,4,2,1], seconds={"p50":5}, probes_mean=1.)
        self.assertFalse(dominates(a,a))
        self.assertTrue(dominates(a,dict(a, probes_mean=2.)))
        self.assertFalse(dominates(a,dict(a, counts=[5,4,3,2])))
        for k, obj in metrics(self.groups, self.audit).items():
            self.assertEqual(json.loads(json.dumps(obj)), self.data[k])
        self.assertEqual(timing(self.groups), read(OUT/"timing.json"))

    def test_artifact_hashes_and_size(self):
        for name, value in self.data["sha256"].items():
            self.assertEqual(sha256((OUT/name).read_bytes()).hexdigest(), value)
        files = [p for p in OUT.rglob("*") if p.is_file()]
        self.assertLessEqual(sum(p.stat().st_size for p in files), 5_000_000)
        self.assertEqual({p.relative_to(OUT).as_posix() for p in files},
                         {"REPORT.md","summary.csv","pairs.csv","routing_audit.csv","metrics.json",
                          "timing.json","tests.log","figures/pg3t_heldout_benchmark.png"})
