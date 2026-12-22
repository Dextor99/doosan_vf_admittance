"""T32a only. Preserve T32 choices, refresh common external forces once."""
import csv
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from . import gate
from .identify import checked
from .peg_dual import save
from .records import ROOT, Run, record_run, _sha256

CONFIG = ROOT/"configs"/"recheck.json"


def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def archive(path, digest, stage):
    meta = json.loads(checked(path/"manifest.json", digest).read_bytes())
    if meta["stage"] != stage or meta["status"] != "completed":
        raise ValueError("invalid source")
    for name, expected in meta["artifact_sha256"].items():
        checked(path/name, expected)
    return meta


def inputs(cfg):
    src = ROOT/"outputs"/"gate"/cfg["source"]
    meta = archive(src, cfg["source_hash"], "gate")
    base = meta["parameters"]
    gate.validate(base)
    if (cfg["trials"] != base["reserved_trials"] or cfg["trials"] != [5, 6, 7, 8]
            or cfg["training"] is not False or cfg["action_release"] is not False):
        raise ValueError("invalid independent recheck")
    return src, base


def run():
    with record_run("recheck", CONFIG) as rec:
        cfg = rec.parameters
        src, base = inputs(cfg)
        target = rec.path
        jobs, states = gate.freeze(Run(target, base, {}))
        original = rows(src/"selected.csv")
        if len(original) != len(states):
            raise ValueError("incomplete state list")
        for s, old in zip(states, original):
            if any(str(s[k]) != old[k] for k in ("episode_id", "group_id", "block", "mode", "allowed")):
                raise ValueError("frozen population changed")
            folder = target/s["episode_id"]
            folder.mkdir()
            (folder/"history.json").write_bytes((src/folder.name/"history.json").read_bytes())
        (target/"selected.csv").write_bytes((src/"selected.csv").read_bytes())
        rec.event("choices_frozen", _sha256(target/"selected.csv"))
        physical, outcomes, segments = [], [], []
        with ProcessPoolExecutor(max_workers=6) as pool:
            for a, b, c in pool.map(gate.simulate, [(j, cfg["trials"], "reserved") for j in jobs]):
                physical.extend(a)
                outcomes.extend(b)
                segments.extend(c)
        expected = {(s["episode_id"], a, t) for s in original
                    for a in filter(None, s["allowed"].split("|")) for t in cfg["trials"]}
        if len(outcomes) != len(expected) or {(r["episode_id"], r["first"], r["trial"])
                                              for r in outcomes} != expected:
            raise ValueError("missing or duplicate branch")
        save(target/"outcomes.csv", outcomes)
        save(target/"physical.csv", physical)
        save(target/"segments.csv", segments)
        rec.summary.update(branches=len(outcomes), segments=len(segments), training=False, action_release=False)
    return target


if __name__ == "__main__":
    print(run())
