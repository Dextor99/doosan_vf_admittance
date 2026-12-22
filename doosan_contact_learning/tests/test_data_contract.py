from copy import deepcopy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from experiments import records, split, validate_data as vd
from experiments.decision_data import project, sample


class ContractTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = json.loads(split.CONFIG.read_bytes())
        cls.assignments, _ = split.partition(cls.cfg)
        cls.tables, cls.sources = vd.materialize(cls.cfg, cls.assignments, "trial")
        cls.peg = next(r for r in cls.tables["samples"] if r["task_id"] == "peg")

    def verify(self, tables):
        vd.validate_tables(tables, self.assignments, "trial", self.sources)

    def test_original_peg_and_two_handwritten_examples(self):
        self.verify(self.tables)
        self.assertEqual(len(self.tables["samples"]), 3)
        self.assertEqual([r["source_kind"] for r in self.tables["episodes"]].count("synthetic_fixture"), 2)
        frames = vd.decode(self.peg["frames_json"])
        view = vd.decode(self.peg["visible_json"])
        self.assertEqual([f["seq"] for f in frames["wrist"]], list(range(521, 529)))
        self.assertEqual(frames["vision"][0]["seq"], 25)
        self.assertEqual(frames["pose"][0]["seq"], 264)
        self.assertEqual([view[k]["age_s"] for k in ("vision", "wrist", "pose")], [.060, .004, .004])
        self.assertEqual(view["wrist"]["span_s"], .014)
        self.assertEqual(view["skew_s"], .056)
        pose = view["pose"]["values"][0]
        self.assertEqual(pose["error_m"], [x-y for x, y in zip(pose["center_m"], pose["reference_m"])])
        self.assertAlmostEqual(pose["error_m"][2], -.0003914535235974015)

    def test_arrival_boundary_expiry_and_counterfactuals(self):
        fixture = deepcopy(self.cfg["episodes"][1])
        row, _, _, limits = sample(fixture)
        frames = row["frames_json"]
        a = frames["vision"][0]
        b = dict(deepcopy(a), sampled=95, received=110, seq=1)
        frames["vision"].append(b)
        visible = lambda: project(frames, 100, .001, limits)
        original = visible()
        self.assertEqual(original["vision"]["age_s"], .030)
        b["value"]["tip_m"][0] += 1.
        b["received"] = 111
        frames["truth"] = {"actual_error": 99, "Y": 400, "path": "a different file"}
        self.assertEqual(visible(), original)
        frames["vision"].remove(b)
        self.assertEqual(visible(), original)
        limits["vision"]["max_age_s"] = .029
        self.assertIsNone(visible())
        limits["vision"]["max_age_s"] = .030
        a["value"]["tip_m"][0] += .001
        self.assertNotEqual(visible(), original)
        self.assertEqual(original, sample(dict(fixture, true_error=7, Y=42, path="other"))[0]["visible_json"])

    def test_pending_frame_and_truth_rejected_at_row(self):
        for change, reason in [
            (lambda x: x["wrist"][-1].update(received=2121), "future"),
            (lambda x: x["vision"][0]["value"].update(true_offset_m=0.), "whitelist"),
            (lambda x: x["vision"][0].update(valid=False), "header"),
            (lambda x: x["pose"][0]["value"].update(error_m=[0.]*3), "error_m"),
            (lambda x: x["wrist"][1].update(seq=521), "history"),
            (lambda x: x["pose"][0]["value"].update(center_m=[float("nan")]*3), "center_m")]:
            with self.subTest(reason=reason):
                tables = deepcopy(self.tables)
                r = tables["samples"][0]
                frames = vd.decode(r["frames_json"])
                change(frames)
                r["frames_json"] = json.dumps(frames)
                with self.assertRaisesRegex(ValueError, "samples.csv:2 .*"+reason):
                    self.verify(tables)

    def test_bad_units_version_role_and_keys(self):
        for changes in [dict(schema_version="2"), dict(split_role="model_fit"),
                        dict(units_json='{"length":"mm"}'), dict(visible_json='{"Y":5}'),
                        dict(decision_s="NaN"), dict(extra="true_pose")]:
            tables = deepcopy(self.tables)
            tables["samples"][0].update(changes)
            with self.assertRaisesRegex(ValueError, "samples.csv:2"):
                self.verify(tables)
        tables = deepcopy(self.tables)
        tables["samples"].append(self.peg)
        with self.assertRaisesRegex(ValueError, "samples.csv:5 duplicate"):
            self.verify(tables)

    def test_linked_tables_and_orphan_branch(self):
        # In-memory test records only. No action or outcome is written to the T18 archive.
        tables = deepcopy(self.tables)
        def add(table, **values):
            row = {k: self.peg[k] for k in vd.COMMON}
            row.update(dict.fromkeys(vd.FIELDS[table], "test"))
            row.update(values)
            tables[table].append(row)
        add("snapshots", decision_id="d2120", snapshot_id="s", step="2120")
        add("candidates", snapshot_id="s", action_id="a", action_json="[0,0,0,0,0,0]",
            mask_json="[1,1,1,0,0,0]", progress="0", tolerance="1", margins_json='{"fx_n":1}',
            allowed="1", first_rejection="")
        add("branches", snapshot_id="s", action_id="a", p1="0", ph="0", rollback_m="0",
            peak_n="0", impulse_ns="0", violation="0", diagnostic_only="0", Y="0", A="0", E="0")
        add("decisions", decision_id="d2120", allowed_json='["a"]', choice="a", score="0",
            probability="0", timeout="0", elapsed_s=".001")
        self.verify(tables)
        tables["branches"][0]["action_id"] = "missing"
        with self.assertRaisesRegex(ValueError, "branches.csv:2 orphan branch"):
            self.verify(tables)

    def test_two_independent_runs_and_tampering(self):
        with TemporaryDirectory(dir=records.ROOT) as tmp, patch.object(records, "OUTPUTS", Path(tmp)):
            one, two = split.run(), split.run()
            self.assertNotEqual(one, two)
            self.assertEqual(vd.recheck(one), vd.recheck(two))
            self.assertEqual((one/"group_report.csv").read_bytes(), (two/"group_report.csv").read_bytes())
            self.assertFalse(vd.recheck(one)["peg_fit_cal_available"])
            meta = vd.decode((one/"manifest.json").read_text())
            self.assertIn("configs/split_v1.json", meta["source_sha256"])
            self.assertEqual(meta["config_sha256"], meta["artifact_sha256"]["config.json"])
            p = two/"samples.csv"
            p.write_text(p.read_text().replace("peg_task", "wrong_frame"))
            with self.assertRaisesRegex(ValueError, "samples.csv:2"):
                vd.recheck(two)
