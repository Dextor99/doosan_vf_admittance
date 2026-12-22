from contextlib import redirect_stderr
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from experiments import records, split


def episode(name, **fields):
    row = dict(episode_id=name, source_kind="simulation", task_id="peg",
               **{k: k+name for k in split.SCOPE})
    row.update(fields)
    return row


class SplitTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(split.CONFIG.read_bytes())

    def assign(self, *rows, previous=None):
        self.cfg["episodes"] = rows
        result, conflicts = split.partition(self.cfg, previous)
        self.assertFalse(conflicts)
        return {r["episode_id"]: r for r in result}

    def test_transitive_derivations_and_order(self):
        rows = [episode("A", part_id="tool"), episode("B", part_id="tool", parent_id="trajectory"),
                episode("C", parent_id="trajectory"), episode("noise", parent_id="trajectory"),
                episode("mirror", parent_id="trajectory"), episode("D")]
        assigned = self.assign(*rows)
        self.assertEqual(assigned, self.assign(*reversed(rows)))
        self.assertEqual(len({assigned[r["episode_id"]]["group_id"] for r in rows[:-1]}), 1)
        self.assertNotEqual(assigned["A"]["split_role"], assigned["D"]["split_role"])

    def test_scopes_and_ood(self):
        self.cfg["test_ood"] = [["peg", "f"]]
        self.cfg["test_id"] = [["peg", "i"]]
        data = self.assign(episode("a", fixture_family="f"), episode("b", fixture_family="f"),
                           episode("c", fixture_family="f", task_id="surface"),
                           episode("d", fixture_family="i"))
        self.assertEqual(data["a"]["split_role"], "test_ood")
        self.assertEqual(data["a"]["group_id"], data["b"]["group_id"])
        self.assertEqual(data["c"]["split_role"], "model_fit")
        self.assertEqual(data["d"]["split_role"], "test_id")

    def test_excluded_sources_and_missing_keys(self):
        data = self.assign(episode("a", source_kind="T20"), episode("b", source_kind="T31"),
                           episode("c", part_id=""), episode("d", part_id=None))
        self.assertEqual([r["split_role"] for r in data.values()],
                         ["debug", "diagnostic", "quarantine", "quarantine"])
        self.assertNotEqual(data["c"]["group_id"], data["d"]["group_id"])
        self.assertEqual(self.assign(episode("a"))["a"]["reason"], "single_component")

    def test_append_keeps_roles_and_blocks_bridge(self):
        rows = [episode("a"), episode("b")]
        data = self.assign(*rows)
        prior = dict(split_id=self.cfg["split_id"], leave_task_out=None, assignments=list(data.values()))
        result = self.assign(*rows, episode("c"), previous=prior)
        self.assertEqual(result["b"], data["b"])
        self.cfg["episodes"] = rows + [episode("bridge", parent_id="parent_ida", part_id="part_idb")]
        assigned, conflicts = split.partition(self.cfg, prior)
        self.assertFalse(assigned)
        self.assertIn("bridge", conflicts[0]["chain"])
        with self.assertRaises(ValueError):
            self.assign(*rows[:1], previous=prior)

    def test_leave_task_out_and_lock_collision(self):
        self.cfg["leave_task_out"] = "surface"
        result = self.assign(episode("s", task_id="surface"), episode("p"))
        self.assertEqual(result["s"]["split_role"], "test_ood")
        self.cfg["episodes"] = [episode("s", task_id="surface", locked_role="residual_cal")]
        self.assertTrue(split.partition(self.cfg)[1])

    def test_failed_run_retains_chain(self):
        self.cfg["episodes"] = [episode("a", locked_role="debug", part_id="shared"),
                                episode("b", parent_id="p", part_id="shared"),
                                episode("c", parent_id="p", locked_role="test_id")]
        with TemporaryDirectory(dir=records.ROOT) as tmp, patch.object(records, "OUTPUTS", Path(tmp)):
            config = Path(tmp)/"conflict.json"
            config.write_text(json.dumps(self.cfg))
            with redirect_stderr(StringIO()), self.assertRaisesRegex(ValueError, "locks"):
                split.run(config)
            folder, = (Path(tmp)/"split").iterdir()
            self.assertEqual(json.loads((folder/"manifest.json").read_bytes())["status"], "failed")
            self.assertIn("part_id/*/shared -> b -> parent_id/*/p", (folder/"conflicts.csv").read_text())
            self.assertFalse((folder/"split.json").exists())

    def test_persisted_assignments_do_not_open_payloads(self):
        from experiments.validate_data import recheck
        with TemporaryDirectory(dir=records.ROOT) as tmp, patch.object(records, "OUTPUTS", Path(tmp)):
            config = Path(tmp)/"parents.json"
            self.cfg["episodes"] = [episode(str(i)) for i in range(4)]
            config.write_text(json.dumps(self.cfg))
            first = split.run(config)
            self.cfg["previous_run"] = str(first)
            self.cfg["episodes"].insert(0, episode("new", parent_id="parent_id0"))
            config.write_text(json.dumps(self.cfg))
            second = split.run(config)
            before, after = [{a["episode_id"]: a for a in
                             json.loads((p/"split.json").read_bytes())["assignments"]}
                             for p in (first, second)]
            self.assertTrue(all(before[k] == after[k] for k in before))
            self.assertEqual(after["0"]["group_id"], after["new"]["group_id"])
            self.assertEqual(recheck(second)["counts"]["samples"], 0)
            self.assertFalse(recheck(second)["peg_fit_cal_available"])
