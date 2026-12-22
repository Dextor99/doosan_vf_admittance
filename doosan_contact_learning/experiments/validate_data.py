"""Export and independently recheck a T21 decision slice, without modifying a run."""
import argparse
import csv
import json
import math
from pathlib import Path

from contact_sim.frames import validate_units
from .decision_data import project, require, sample
from .records import _sha256, _unique_keys, _write_json
from .split import SCOPE, TASKS, digest, entities, partition, previous_split, report, write_rows

COMMON = "schema_version run_id task_id episode_id group_id split_role".split()
FIELDS = {
    "episodes": [*SCOPE, *"block_id method setup_version termination qualified elapsed_s source_kind source_run_id source_line".split()],
    "samples": "decision_id decision_step dt_s decision_s units_json frame reference_point clock_map frames_json visible_json".split(),
    "snapshots": "snapshot_id decision_id step stage model_sha256 state_sha256 disturbance_clock controller_version sensor_version".split(),
    "candidates": "snapshot_id action_id action_json mask_json progress tolerance margins_json allowed first_rejection".split(),
    "branches": "snapshot_id action_id disturbance_id continuation_id p1 ph rollback_m peak_n impulse_ns violation Y A E diagnostic_only".split(),
    "decisions": "decision_id method allowed_json choice score probability timeout elapsed_s exit_reason model_version feature_version".split(),
}
KEYS = dict(episodes=[], samples=["decision_id"], snapshots=["snapshot_id"],
            candidates=["snapshot_id", "action_id"],
            branches=["snapshot_id", "action_id", "disturbance_id", "continuation_id"],
            decisions=["decision_id", "method"])


def encode(data):
    return {k: json.dumps(v, allow_nan=False, sort_keys=True) if k.endswith("_json")
            else str(v) if v is not None else "" for k, v in data.items()}


def materialize(cfg, assignments, run_id):
    inputs = {r["episode_id"]: r for r in cfg["episodes"]}
    tables = {t: [] for t in FIELDS}
    provenance = {}
    for a in assignments:
        if a["split_role"] == "quarantine":
            continue
        eid = a["episode_id"]
        source = inputs[eid]
        base = dict(schema_version=1, run_id=run_id, **{k: a[k] for k in COMMON[2:]})
        line = None
        # Parent-only registrations must not manufacture samples or open holdout payloads.
        if source["source_kind"] in ("sensors", "synthetic_fixture"):
            try:
                data, line, hashes, limits = sample(source)
            except (ValueError, KeyError, TypeError) as exc:
                raise ValueError(f"source {eid}: {exc}") from exc
            provenance[eid] = dict(hashes=hashes, limits=limits)
            tables["samples"].append(encode(dict(**base, **data)))
        else:
            require(source["source_kind"] in ("T20", "T31", "simulation", "registry", "diagnostic", "debug"),
                    f"source {eid}: unknown source_kind")
        fields = {k: source.get(k) for k in FIELDS["episodes"]}
        fields["source_line"] = line
        tables["episodes"].append(encode(dict(**base, **fields)))
    return tables, provenance


def export(folder, cfg, assignments):
    tables, provenance = materialize(cfg, assignments, folder.name)
    for name, rows in tables.items():
        write_rows(folder/(name+".csv"), COMMON+FIELDS[name], rows)
    _write_json(folder/"sources.json", provenance)


def load_csv(path, columns):
    with path.open(encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        require(reader.fieldnames == columns, f"{path.name}:1 schema or forbidden column")
        return list(reader)


def decode(value):
    return json.loads(value, object_pairs_hook=_unique_keys)


def numeric(row, fields, lower=None, upper=None):
    for key in fields.split():
        x = float(row[key])
        require(math.isfinite(x) and (lower is None or x >= lower) and
                (upper is None or x <= upper), key)


def validate_tables(tables, assignments, run_id, provenance):
    index = {a["episode_id"]: a for a in assignments if a["split_role"] != "quarantine"}
    seen = {t: {} for t in FIELDS}
    for table in FIELDS:
        for line, row in enumerate(tables[table], 2):
            try:
                require(set(row) == set(COMMON+FIELDS[table]) and None not in row.values(), "schema")
                eid = row["episode_id"]
                require(eid in index and row["run_id"] == run_id and row["schema_version"] == "1",
                        "run/version/episode")
                require(all(row[k] == index[eid][k] for k in COMMON[2:]), "group or split_role")
                pk = (eid, *(row[k] for k in KEYS[table]))
                require(all(k.strip() for k in pk) and pk not in seen[table], "duplicate or empty key")
                if table != "episodes":
                    require((eid,) in seen["episodes"], "orphan episode")
                if table == "episodes":
                    require(all(row[k].strip() for k in SCOPE), "entity")
                    require(row["qualified"] in ("", "0", "1"), "qualified")
                    if row["elapsed_s"]:
                        numeric(row, "elapsed_s", 0)
                elif table == "samples":
                    validate_units(decode(row["units_json"]))
                    step, dt = int(row["decision_step"]), float(row["dt_s"])
                    require(float(row["decision_s"]) == step*dt, "decision_s")
                    view = project(decode(row["frames_json"]), step, dt,
                                   provenance[eid]["limits"], selected=True)
                    require(digest(view) == digest(decode(row["visible_json"])), "visible whitelist/values")
                elif table in ("snapshots", "decisions"):
                    require((eid, row["decision_id"]) in seen["samples"], "orphan decision")
                    if table == "snapshots":
                        require(int(row["step"]) >= 0 and all(row[k] for k in FIELDS[table]), "snapshot")
                    else:
                        allowed = decode(row["allowed_json"])
                        require(isinstance(allowed, list) and len(set(allowed)) == len(allowed)
                                and (row["choice"] in allowed if row["choice"] else bool(row["exit_reason"])),
                                "choice outside allowed set or missing exit")
                        require(row["timeout"] in ("0", "1"), "timeout")
                        numeric(row, "elapsed_s", 0)
                        if row["probability"]:
                            numeric(row, "probability", 0, 1)
                        if row["score"]:
                            numeric(row, "score")
                elif table == "candidates":
                    require(pk[:2] in seen["snapshots"], "orphan snapshot")
                    action, mask = decode(row["action_json"]), decode(row["mask_json"])
                    require(len(action) == len(mask) == 6 and all(
                        type(v) in (float, int) and math.isfinite(v) and m in (0, 1) and (m or v == 0)
                        for v, m in zip(action, mask)), "action/mask")
                    require(row["allowed"] in ("0", "1") and
                            (row["allowed"] == "0") == bool(row["first_rejection"]), "rejection")
                    numeric(row, "progress tolerance", 0)
                    margins = decode(row["margins_json"])
                    require(isinstance(margins, dict) and margins and all(
                        math.isfinite(x) for x in margins.values()), "margins")
                elif table == "branches":
                    parent = seen["candidates"].get(pk[:3])
                    require(parent, "orphan branch")
                    require(all(row[k] in ("0", "1") for k in ("diagnostic_only", "violation", "E")),
                            "branch flag")
                    require(parent["allowed"] == "1" or row["diagnostic_only"] == "1", "rejected action")
                    numeric(row, "p1 ph", 0, 1)
                    numeric(row, "rollback_m peak_n impulse_ns", 0)
                    numeric(row, "Y A")
                seen[table][pk] = row
            except (ValueError, KeyError, TypeError, OverflowError) as exc:
                raise ValueError(f"{table}.csv:{line} {exc}") from exc
    require(len(seen["episodes"]) == len(index), "incomplete episodes")


def validate(folder):
    def read(name):
        return decode((folder/name).read_text(encoding="utf-8"))
    cfg, split = read("config.json"), read("split.json")
    previous = previous_split(cfg)
    expected, conflicts = partition(cfg, previous)
    require(not conflicts and len(split["assignments"]) == len(expected), "split.json assignment count")
    for n, (a, b) in enumerate(zip(split["assignments"], expected)):
        require(a == b, f"split.json assignments[{n}] mismatch for {b['episode_id']}")
    require(split["schema_version"] == 1 and split["run_id"] == folder.name
            and split["input_sha256"] == _sha256(folder/"config.json")
            and split["previous_sha256"] == (digest(previous) if previous else None)
            and all(cfg[k] == split[k] for k in ("seed", "isolation", "split_id", "leave_task_out")),
            "split.json version or source")
    require(not load_csv(folder/"conflicts.csv", ["left", "right", "chain"]), "unresolved conflicts")
    roles = report(expected)
    require(load_csv(folder/"group_report.csv", list(roles[0])) == [encode(r) for r in roles],
            "group_report.csv counts")
    by_id = {a["episode_id"]: a for a in expected}
    owner = {}
    for i, source in enumerate(cfg["episodes"], 1):
        a = by_id[source["episode_id"]]
        for key in entities(source):
            group = (a["group_id"], a["split_role"])
            require(owner.setdefault(key, group) == group, f"episodes[{i}] cross-role {key}")
    tables = {t: load_csv(folder/(t+".csv"), COMMON+FIELDS[t]) for t in FIELDS}
    original, provenance = materialize(cfg, expected, folder.name)
    require(provenance == read("sources.json"), "sources.json mismatch")
    validate_tables(tables, expected, folder.name, provenance)
    for name, rows in tables.items():
        require(len(rows) == len(original[name]), f"{name}.csv count")
        for line, (actual, source) in enumerate(zip(rows, original[name]), 2):
            require(actual == source, f"{name}.csv:{line} source mismatch")
    return dict(valid=True, counts={k: len(v) for k, v in tables.items()},
                cross_role_entities=0, groups=len({a["group_id"] for a in expected}),
                quarantine=[a for a in expected if a["split_role"] == "quarantine"],
                synthetic_samples=sum(row["source_kind"] == "synthetic_fixture"
                                      for row in tables["episodes"]),
                development_groups=len({a["group_id"] for a in expected
                                        if a["split_role"] in ("model_fit", "residual_cal",
                                                              "policy_train", "validation")}),
                missing_roles={t: [r["split_role"] for r in roles if r["task_id"] == t
                               and not r["groups"] and r["split_role"] != "quarantine"] for t in TASKS},
                peg_fit_cal_available=all(any(r["task_id"] == "peg" and r["split_role"] == role
                    for r in tables["samples"]) for role in ("model_fit", "residual_cal")))


def recheck(folder):
    manifest = decode((folder/"manifest.json").read_text())
    require(manifest["stage"] == "split" and manifest["status"] == "completed", "incomplete split")
    result = validate(folder)
    require(result == decode((folder/"validation.json").read_text()), "changed validation result")
    for name, sha in manifest["artifact_sha256"].items():
        require(_sha256(folder/name) == sha, f"artifact changed: {name}")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, required=True)
    print(json.dumps(recheck(parser.parse_args().run), indent=2, ensure_ascii=False))
