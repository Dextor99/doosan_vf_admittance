"""Route B v1. Partition whole parent components before extracting decisions."""
import argparse
from collections import defaultdict, deque
import csv
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path

from .records import ROOT, record_run, _sha256, _write_json

CONFIG = ROOT/"configs"/"split_v1.json"
TASKS = ("peg", "surface", "placement")
DEV = ("model_fit", "residual_cal", "policy_train", "validation")
ROLES = ("debug", "diagnostic", "test_ood", "test_id", *DEV, "quarantine")
SCOPE = dict(parent_id="global", part_id="global", fixture_family="task", initial_family="task")


def write_rows(path, columns, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)


def digest(value):
    data = json.dumps(value, sort_keys=True, ensure_ascii=False, allow_nan=False)
    return hashlib.sha256(data.encode()).hexdigest()


def missing(value):
    return not isinstance(value, str) or value.strip().lower() in ("", "unknown", "null", "none")


def entities(row):
    for key, scope in SCOPE.items():
        if not missing(row.get(key)):
            yield (key, row["task_id"] if scope == "task" else "*", row[key].strip())


def locks(row, cfg):
    if row.get("locked_role") is not None:
        if row["locked_role"] not in ROLES:
            raise ValueError(f"Unknown role for {row['episode_id']}")
        yield row["locked_role"]
    if row["source_kind"] in ("synthetic_fixture", "sensors", "T20", "debug"):
        yield "debug"
    if row["source_kind"] in ("T31", "diagnostic"):
        yield "diagnostic"
    if row["task_id"] == cfg["leave_task_out"]:
        yield "test_ood"
    for role in ("test_ood", "test_id"):
        if [row["task_id"], str(row.get("fixture_family")).strip()] in cfg[role]:
            yield role


def component(start, edges):
    paths = {start: None}
    queue = deque([start])
    while queue:
        node = queue.popleft()
        for other, key in edges[node]:
            if other not in paths:
                paths[other] = (node, key)
                queue.append(other)
    return paths


def chain(paths, end):
    result = [end]
    while paths[end]:
        end, key = paths[end]
        result.extend(["/".join(key), end])
    return " -> ".join(reversed(result))


def partition(cfg, previous=None):
    if (type(cfg["schema_version"]) is not int or cfg["schema_version"] != 1
            or cfg["isolation"] != SCOPE or not cfg["episodes"]
            or cfg["leave_task_out"] not in (None, *TASKS) or missing(cfg["split_id"])
            or type(cfg["seed"]) is not int or not cfg["roles"]
            or not set(cfg["roles"]) <= set(DEV)):
        raise ValueError("Invalid v1 split settings")
    for role in ("test_ood", "test_id"):
        for pair in cfg[role]:
            if (not isinstance(pair, list) or len(pair) != 2 or pair[0] not in TASKS
                    or missing(pair[1]) or pair[1] != pair[1].strip()):
                raise ValueError(f"{role} requires [task_id, fixture_family]")
    rows = {}
    for i, row in enumerate(cfg["episodes"], 1):
        eid = row["episode_id"]
        if missing(eid) or eid != eid.strip() or eid in rows or row["task_id"] not in TASKS:
            raise ValueError(f"episodes[{i}] invalid task or duplicate/missing episode_id {eid}")
        rows[eid] = row
    prior, old_groups = {}, {}
    if previous is not None:
        if previous["split_id"] != cfg["split_id"] or previous["leave_task_out"] != cfg["leave_task_out"]:
            raise ValueError("Cannot mix split versions or leave-one-task-out settings")
        for old in previous["assignments"]:
            eid = old["episode_id"]
            if eid not in rows or old["source_digest"] != digest(rows[eid]):
                raise ValueError(f"Frozen episode missing or modified: {eid}")
            prior[eid] = old["split_role"]
            old_groups[eid] = old["group_id"]
    edges, owner = defaultdict(list), {}
    for eid in sorted(rows):
        for key in entities(rows[eid]):
            first = owner.setdefault(key, eid)
            if first != eid:
                edges[first].append((eid, key))
                edges[eid].append((first, key))
    groups, visited, conflicts = [], set(), []
    for eid in sorted(rows):
        if eid in visited:
            continue
        members = sorted(component(eid, edges))
        visited.update(members)
        required, gaps = {}, []
        for mid in members:
            for k in SCOPE:
                if missing(rows[mid].get(k)):
                    gaps.append(f"{mid}/{k}")
            for role in locks(rows[mid], cfg):
                required.setdefault(role, mid)
            if mid in prior:
                required.setdefault(prior[mid], mid)
        if gaps and any(mid in prior and prior[mid] != "quarantine" for mid in members):
            required["quarantine"] = gaps[0].rsplit("/", 1)[0]
        if len(required) > 1:
            left, *others = sorted(required)
            paths = component(required[left], edges)
            for right in others:
                conflicts.append(dict(left=left, right=right, chain=chain(paths, required[right])))
        role = "quarantine" if gaps else next(iter(required), None)
        inherited = [old_groups[mid] for mid in members if mid in old_groups]
        group_id = min(inherited) if inherited else "g_"+digest(members)[:16]
        groups.append(dict(group_id=group_id, members=members,
                           role=role, reason=" ".join(gaps)))
    if conflicts:
        return [], conflicts
    # Seeded order, stable tie breaking and no reshuffling previously locked roles.
    counts = {role: sum(g["role"] == role for g in groups) for role in cfg["roles"]}
    assignments = []
    for g in sorted(groups, key=lambda g: digest([cfg["seed"], g["group_id"]])):
        role = g["role"]
        if not role:
            if len(groups) == 1:
                role, g["reason"] = "quarantine", "single_component"
            else:
                role = min(counts, key=counts.get)
                counts[role] += 1
        for eid in g["members"]:
            assignments.append(dict(episode_id=eid, task_id=rows[eid]["task_id"],
                entities=[list(key) for key in entities(rows[eid])],
                group_id=g["group_id"], split_role=role, reason=g["reason"],
                source_digest=digest(rows[eid])))
    return sorted(assignments, key=lambda a: a["episode_id"]), []


def report(assignments):
    result = []
    for task in TASKS:
        for role in ROLES:
            items = [a for a in assignments if a["task_id"] == task and a["split_role"] == role]
            result.append(dict(task_id=task, split_role=role, episodes=len(items),
                groups=len({a["group_id"] for a in items}), status="present" if items else "missing"))
    return result


def previous_split(cfg):
    if not cfg["previous_run"]:
        return None
    path = ROOT/cfg["previous_run"]
    manifest = json.loads((path/"manifest.json").read_bytes())
    if (manifest["stage"] != "split" or manifest["status"] != "completed"
            or _sha256(path/"split.json") != manifest["artifact_sha256"]["split.json"]):
        raise ValueError("Invalid previous run")
    return json.loads((path/"split.json").read_bytes())


def run(config=CONFIG):
    with record_run("split", Path(config)) as rec:
        cfg = rec.parameters
        previous = previous_split(cfg)
        assignments, conflicts = partition(cfg, previous)
        write_rows(rec.path/"conflicts.csv", ["left", "right", "chain"], conflicts)
        if conflicts:
            _write_json(rec.path/"validation.json", dict(valid=False, conflicts=conflicts))
            raise ValueError("Incompatible group locks, see conflicts.csv")
        stats = report(assignments)
        write_rows(rec.path/"group_report.csv", list(stats[0]), stats)
        split = dict(schema_version=1, run_id=rec.path.name, split_id=cfg["split_id"],
            frozen_utc=datetime.now(timezone.utc).isoformat(), isolation=SCOPE, seed=cfg["seed"],
            input_sha256=_sha256(rec.path/"config.json"), leave_task_out=cfg["leave_task_out"],
            assignments=assignments, previous_sha256=digest(previous) if previous else None)
        _write_json(rec.path/"split.json", split)
        from .validate_data import export, validate
        try:
            export(rec.path, cfg, assignments)
            result = validate(rec.path)
        except Exception as exc:
            _write_json(rec.path/"validation.json", dict(valid=False, error=str(exc)))
            raise
        _write_json(rec.path/"validation.json", result)
        rec.summary.update(result)
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    print(run(parser.parse_args().config))
