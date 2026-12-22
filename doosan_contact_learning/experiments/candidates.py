"""T26: replay visible inputs only. Never read status, branch traces or labels."""
from collections import Counter
import json
from time import perf_counter_ns

import numpy as np

from policy.candidates import PegModel, choose, propose, screen
from policy.envelope import Bounds
from tasks.task import describe
from . import peak_audit as audit
from .decision_data import project, sample
from .envelope import frozen_inputs
from .identify import checked
from .peak_data import read
from .peg_dual import save
from .records import ROOT, record_run
from .split import partition

CONFIG = ROOT/"configs"/"candidates.json"


def inputs(cfg):
    data = ROOT/"outputs"/"peak_diagnostic"/cfg["diagnostic_run"]
    checked(data/"manifest.json", cfg["diagnostic_manifest_sha256"])
    selected, split, model, radii, base, meta, cal = audit.diagnostic_inputs(
        data, json.loads(audit.CONFIG.read_bytes()))
    scope = frozen_inputs(base)[1]
    expected = {name: tuple(split["actions"][key]) for key, name in split["candidates"].items()}
    if {a.action_id: a.delta[:3] for a in propose("peg", cfg)} != expected:
        raise ValueError("menu differs from frozen R2")
    settings = selected[0][0]
    mode_limits = {k: settings[k] for k in ("contact_n", "depth_band_m")}
    peg = PegModel(scope, model, radii, base, cal["params"], mode_limits)
    return selected, meta, peg


def visible(log, sensors):
    return project({k: log[k]["frames"] for k in ("vision", "wrist", "pose")},
                   1200, .00025, sensors)


def cases(cfg):
    selected, meta, peg = inputs(cfg)
    for settings, parent, group, _, data in selected:
        eid = parent["episode_id"]
        log = read(data, meta, eid+"/sensors.json")["decision"]
        view = visible(log, settings["sensors"])
        if view is None or view != read(data, meta, eid+"/visible.json"):
            raise ValueError("visible replay mismatch")
        yield "peg", eid, group["group_id"], view, peg
    debug = json.loads((ROOT/"configs"/"split_v1.json").read_bytes())
    groups = {a["episode_id"]: a["group_id"] for a in partition(debug)[0] if a["split_role"] == "debug"}
    for row in debug["episodes"]:
        if row["task_id"] != "peg":
            yield row["task_id"], row["episode_id"], groups[row["episode_id"]], sample(row)[0]["visible_json"], None


def run():
    with record_run("candidates", CONFIG) as rec:
        cfg = rec.parameters
        states, details, timing = [], [], []
        for task_id, eid, gid, view, peg in cases(cfg):
            desc = describe(task_id)
            key = dict(schema_version=1, run_id=rec.path.name, task_id=task_id, episode_id=eid,
                       group_id=gid, split_role="diagnostic" if peg else "debug",
                       source_run_id=cfg["diagnostic_run"] if peg else "route_b_debug_v1",
                       frame=desc.frame, reference_point=desc.reference_point, action_release=False)
            start = perf_counter_ns()
            actions = propose(task_id, cfg)
            mid = perf_counter_ns()
            result = screen(task_id, cfg, view, actions, peg)
            end = perf_counter_ns()
            # Interface smoke test only. T27 defines the baseline scores.
            decision = choose(result, lambda c: float(np.dot(c.action.delta[:3], desc.advance_axis)))
            timing.append(dict(key, propose_us=(mid-start)/1000, screen_us=(end-mid)/1000,
                               total_us=(perf_counter_ns()-start)/1000))
            if any("invalid_model" in c.reasons or "invalid_observation" in c.reasons
                   for c in result.checks) and peg:
                raise ValueError("unexpected invalid diagnostic input")
            key.update(modes="|".join(result.modes))
            states.append(dict(key, candidates=len(actions), allowed=len(result.allowed),
                               status=decision.status, choice=decision.action_id))
            scores = dict(decision.scores)
            for c in result.checks:
                details.append(dict(key, action_id=c.action.action_id, allowed=c.allowed,
                                    reasons="|".join(c.reasons), score_m=scores.get(c.action.action_id),
                                    dof_mask="111000", scale_m=desc.scale_m, scale_rad=desc.scale_rad,
                                    **dict(zip(("dx_m","dy_m","dz_m","rx_rad","ry_rad","rz_rad"), c.action.delta)),
                                    **dict(zip(("margin_"+k for k in Bounds._fields), c.margins))))
        save(rec.path/"states.csv", states)
        save(rec.path/"candidates.csv", details)
        save(rec.path/"timing.csv", timing)
        rec.summary.update(action_release=False, calibration_sha256=audit.FROZEN,
                           scoring="debug_advance_m", physical_executions=0)
        for task_id in ("peg", "surface", "placement"):
            rows = [r for r in states if r["task_id"] == task_id]
            part = [r for r in details if r["task_id"] == task_id]
            rec.summary[task_id] = dict(states=len(rows), candidates=len(part),
                allowed=sum(r["allowed"] for r in part), status=dict(Counter(r["status"] for r in rows)),
                reasons=dict(Counter(k for r in part for k in r["reasons"].split("|") if k)))
    return rec.path


if __name__ == "__main__":
    print(run())
