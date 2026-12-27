from hashlib import sha256
import json
import unittest

import numpy as np

from Gemini.sprint1.src.a2_geometry import FIXTURES
from Gemini.sprint1.src.a4_evidence import group, records
from Gemini.sprint1.src.a4_protocol import ENDPOINTS
from Gemini.sprint1.src.a5_protocol import read
from Gemini.sprint1.src.a6_diagnostics import check_geometry
from Gemini.sprint1.src.a6_evidence import audit, audit_case, load, metrics, pairs, timing
from Gemini.sprint1.src.a6_gsp import ALL, BLIND, F1, F2, GSP, NO, Policy
from Gemini.sprint1.src.a6_protocol import OUT, jobs, key
from Gemini.sprint1.src.a6_set_carving import Vision, Reading, LATERAL


class PublishedEvidence(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = load("summary.csv")
        cls.trace = load("probe_trace.csv")
        cls.blocks = group(cls.rows,"case")
        cls.steps = group(cls.trace,"case","method")
        cls.metric = read(OUT/"metrics.json")

    def test_complete_matrix_common_inputs_and_trajectory_equivalence(self):
        audit(self.rows,self.trace)
        self.assertEqual(len(self.blocks),256)
        self.assertEqual(len(self.rows),1792)
        for mode,n in (("C0",64),("H1",128),("H2",64)):
            self.assertEqual(sum(r["mode"]==mode for r in self.rows),7*n)

    def test_mutated_readings_gate_and_score_cannot_pass_audit(self):
        j = ("H1",4,0)
        cell = self.blocks[key(j),]
        idx = next(i for i,r in enumerate(cell) if r["method"]==F2)
        for update in (dict(camera_x=99.),dict(cap=.25),dict(prefix="wrong"),dict(phi=20.),
                       dict(certified=not cell[idx]["certified"]),
                       dict(physically_seated=not cell[idx]["physically_seated"])):
            changed = list(cell)
            changed[idx] = dict(cell[idx],**update)
            with self.assertRaises(ValueError):
                audit_case(j,changed,self.steps)
        for update in (dict(sample=1e6),dict(area_ratio=1.9),dict(ux=10.)):
            s = list(self.steps[key(j),F2])
            s[1] = dict(s[1],**update)
            with self.assertRaises((ValueError,AssertionError)):
                audit_case(j,cell,{**self.steps,(key(j),F2):s})

    def test_policies_replay_off_arrived_channels_only(self):
        # A complete per-method replay at one initial condition per fixture and setting.
        for j in jobs():
            if j[2]!=0:
                continue
            for r in self.blocks[key(j),]:
                v = Vision(FIXTURES[j[1]],r["bevel"],tuple(r["camera_"+k] for k in ("x","y","yaw")),
                           r["radius"],r["angle"])
                policy = Policy(v,r["method"])
                d = policy.decide()
                for p in self.steps[r["case"],r["method"]][1:]:
                    self.assertEqual(d.status,"probe")
                    np.testing.assert_allclose(d.action,[p["ux"],p["uy"],p["phi"]],atol=1e-7)
                    if not p["count"]:
                        break
                    w = tuple(p[k] for k in ("fx","fy","fz","mx","my","mz"))
                    d = policy.decide(d,Reading(p["z_mm"],w))
                if r["decision"]!="probe_stop":
                    self.assertEqual(d.status,r["decision"])
                    np.testing.assert_allclose(d.action,[r["ux"],r["uy"],r["phi"]],atol=1e-7)

    def test_published_exclusions_reproduce_without_trajectory_files(self):
        affected = set(t["case"] for t in self.trace if t.get("first_exclusion"))
        for j in jobs():
            if key(j) not in affected:
                continue
            steps = {m:[dict(t) for t in self.steps[key(j),m]] for m in ALL}
            for m in GSP:
                for t in steps[m]:
                    t.pop("first_exclusion",None)
                    t.pop("violation_mm",None)
            check_geometry(j,self.blocks[key(j),],steps)
            for m in GSP:
                for t,ref in zip(steps[m],self.steps[key(j),m]):
                    self.assertEqual(t.get("first_exclusion"),ref.get("first_exclusion"))
                    if t.get("first_exclusion"):
                        self.assertAlmostEqual(t["violation_mm"],ref["violation_mm"])

    def test_carving_subset_monotonicity_and_direct_entry(self):
        for (_,method),s in self.steps.items():
            if method not in GSP:
                continue
            self.assertEqual(s[0]["area_ratio"],1.)
            for a,b in zip(s,s[1:]):
                if not a["truth_retained"]:
                    self.assertFalse(b["truth_retained"])
                if a["truth_retained"] and not b["truth_retained"]:
                    self.assertTrue(b.get("first_exclusion"))
                if b["kind"]=="entered":
                    self.assertEqual(a["area_ratio"],b["area_ratio"])
                if b["kind"]=="bevel":
                    if method==NO:
                        self.assertLessEqual(b["all_bands_ratio"],b["area_ratio"]+1e-7)
                    else:
                        self.assertLessEqual(b["area_ratio"],b["all_bands_ratio"]+1e-7)
                        if np.hypot(b["fx"],b["fy"])<=LATERAL:
                            self.assertAlmostEqual(b["area_ratio"],b["all_bands_ratio"])

    def test_recomputed_denominators_progress_and_errors(self):
        for (mode,m),block in group(self.rows,"mode","method").items():
            stat = self.metric["conditions"][mode+"/"+m]
            cert = [r for r in block if r["certified"]]
            self.assertEqual(len(cert),stat["certified"])
            self.assertEqual(sum(stat["probe_histogram"]),len(block))
            for i,k in enumerate(ENDPOINTS):
                self.assertEqual(stat["strict"][i]+stat["fallback_only"][i],stat["with_fallback"][i])
                if cert:
                    self.assertAlmostEqual(stat["certified_error_rate"][i],
                                           sum(not r[k] for r in cert)/len(cert))
                else:
                    self.assertIsNone(stat["certified_error_rate"])
            if m in GSP:
                for k,point in enumerate(stat["progress"]):
                    self.assertEqual(point["certified"],sum(r["probes_used"]<=k for r in cert))
                    self.assertEqual(point["observed"],sum(r["probes_used"]>=k for r in block))
                    self.assertEqual(point["retained"],sum(t[k]["truth_retained"] for r in block
                                     if len(t:=self.steps[r["case"],m])>k))
            if m==BLIND:
                self.assertEqual(stat["probe_histogram"][0],0)

    def test_paired_fourfold_and_budget_delta(self):
        saved = records(OUT/"pairs.csv")
        expected = pairs(self.rows)
        self.assertEqual(len(saved),len(expected))
        self.assertEqual(len(expected),180)
        for ref,row in zip(saved,expected):
            self.assertEqual({k:str(v) for k,v in row.items()},ref)
            self.assertEqual(row["n"],sum(row[k] for k in ("both","neither","left_only","right_only")))
            self.assertEqual(row["net_right_minus_left"],row["right_only"]-row["left_only"])
            if row["left"]==BLIND:
                self.assertIn(row["right"],(F1,F2))
                cell = self.metric["conditions"]
                self.assertAlmostEqual(row["probe_delta"],cell[row["mode"]+"/"+row["right"]]["probes_mean"]
                                       -cell[row["mode"]+"/"+BLIND]["probes_mean"])

    def test_statistics_and_file_budget(self):
        for k,v in metrics(self.rows,self.trace).items():
            if k!="versions":
                self.assertEqual(json.loads(json.dumps(v)),self.metric[k])
        self.assertEqual(timing(self.trace),read(OUT/"timing.json"))
        for file,digest in self.metric["sha256"].items():
            self.assertEqual(sha256((OUT/file).read_bytes()).hexdigest(),digest)
        files = [p for p in OUT.rglob("*") if p.is_file()]
        self.assertLessEqual(sum(p.stat().st_size for p in files),5_000_000)
        self.assertEqual({p.relative_to(OUT).as_posix() for p in files},
                         {"REPORT.md","metrics.json","timing.json","summary.csv","pairs.csv",
                          "probe_trace.csv","tests.log","figures/gsp_comparison.png",
                          "figures/set_carving_progress.png"})
