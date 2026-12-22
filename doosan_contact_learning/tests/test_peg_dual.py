import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np

from experiments import dual_check, peg_dual as dual


class DualTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(dual.CONFIG.read_bytes())

    def test_disjoint_preflight_and_action_counts(self):
        with TemporaryDirectory() as tmp:
            rec = SimpleNamespace(parameters=self.cfg,path=Path(tmp),summary={},event=lambda *a: None)
            rows, groups = dual.preflight(rec)
            self.assertEqual(len(groups),189)
            self.assertEqual(rec.summary["shared_entities"],0)
            for role, count in self.cfg["counts"].items():
                for stage in dual.STAGES:
                    part = [r for r in rows if r["planned_stage"]==stage and r["locked_role"]==role]
                    self.assertEqual([sum(r["action"]==a for r in part) for a in dual.ACTIONS],
                                     [count//7]*7)

    def test_reusing_original_seed_is_blocked(self):
        with TemporaryDirectory() as tmp:
            self.cfg["seed"] = 22037
            rec = SimpleNamespace(parameters=self.cfg,path=Path(tmp))
            with self.assertRaisesRegex(ValueError, "overlap"):
                dual.preflight(rec)
            self.assertFalse((rec.path/"split.json").exists())
            self.assertIn("seed", (rec.path/"overlap.csv").read_text())

    def test_window_and_euler_boundaries(self):
        w = np.zeros((201,6))
        w[[0,40,200],0] = [2,-3,4]
        z = np.zeros_like(w)
        c = np.zeros(201,dtype=bool)
        c[40:] = True
        rows = dual.labels(w,z,40,.0005,c)
        self.assertEqual(rows[0]["point_fx_n"],-3)
        self.assertAlmostEqual(rows[0]["mean_fx_n"],-3/40)
        self.assertAlmostEqual(rows[0]["impulse_fx_n"],.001)
        self.assertAlmostEqual(rows[1]["impulse_fx_n"],-.0015)
        self.assertEqual(rows[4]["impulse_fx_n"],0)
        self.assertEqual(rows[4]["peak_index_force_n"],200)
        self.assertEqual([r["switches"] for r in rows],[1,0,0,0,0])
        self.assertEqual(rows[0]["contact_fraction"],0)
        self.assertEqual(rows[1]["contact_fraction"],1)

    def test_impulses_preserve_direction_and_transient(self):
        w = np.zeros((401,6))
        w[23,0],w[24,0],w[28,5] = 4,-4,-.06
        r = dual.labels(w,w,80,.00025,np.zeros(401,dtype=bool))[0]
        self.assertEqual(r["point_fx_n"],0)
        self.assertEqual(r["mean_fx_n"],0)
        self.assertEqual(r["impulse_fx_n"],0)
        self.assertAlmostEqual(r["lateral_impulse_ns"],.002)
        self.assertAlmostEqual(r["peak_mz_nm"],-.06)
        self.assertAlmostEqual(r["peak_moment_nm"],.06)

    def test_invalid_time_and_incomplete_trace(self):
        for n,dt in [(200,.0005),(201,.00025),(202,.0005)]:
            with self.assertRaises(ValueError):
                dual.windows(np.zeros((n,6)),40,dt)
        with self.assertRaises(ValueError):
            dual.windows(np.full((201,6),np.nan),40,.0005)

    def test_fit_only_comparison_and_duplicate_ids(self):
        samples = [dict(locked_role=role, action="+x") for role in ("residual_cal","validation")]
        self.assertEqual(dual_check.comparisons(samples,["base"],{},{}),[])
        with TemporaryDirectory() as tmp:
            f = Path(tmp)/"a.csv"
            f.write_text("id,variant\na,base\na,base\n")
            with self.assertRaisesRegex(ValueError, "duplicate"):
                dual_check.index_csv(f,["id","variant"])

    def test_two_grids_one_parent_same_group_and_replay(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)
            r = dual.design(self.cfg)["episodes"][63]
            group = dict(group_id="g",split_role="model_fit")
            for dt in self.cfg["time_steps_s"]:
                row,targets = dual.collect_one((self.cfg,r,group,"base",dt,path,True))
                self.assertEqual(row["status"],"ok")
                self.assertEqual(row["group_id"],"g")
                self.assertTrue(row["replay_full"])
                self.assertEqual([x["ms"] for x in targets],[20,40,60,80,100])

    def test_restart_checks_identity_and_rebuilds_labels(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)
            r = dual.design(self.cfg)["episodes"][0]
            job = (self.cfg,r,dict(group_id="g",split_role="model_fit"),"base",.0005)
            original = dual.collect_one((*job,path/"old",False))
            recovered = dual.resume_one((*job,path/"new",False),path/"old")
            self.assertEqual(original,recovered)
            source = path/"old"/"base_500"/r["episode_id"]/"status.json"
            row = json.loads(source.read_bytes())
            row["split_role"] = "validation"
            source.write_text(json.dumps(row))
            with self.assertRaisesRegex(ValueError,"mismatch"):
                dual.resume_one((*job,path/"mismatch",False),path/"old")
