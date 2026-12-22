"""T28. Timed visible-only replay, with B0 on a separate system track."""
from collections import Counter
import json
from time import perf_counter_ns

import numpy as np

from contact_sim.admittance import AdmittanceConfig
from policy.lookahead import conventional, mechanism
from tasks.task import describe
from . import baselines, candidates
from .identify import checked
from .peg_dual import save
from .records import ROOT, record_run

CONFIG = ROOT/"configs"/"lookahead.json"


def inputs(cfg):
    analytic = json.loads(checked(baselines.CONFIG, cfg["analytic_sha256"]).read_bytes())
    menu = json.loads(checked(candidates.CONFIG, analytic["candidates_sha256"]).read_bytes())
    path = checked(ROOT/"configs"/"admittance.json", cfg["admittance_sha256"])
    controller = AdmittanceConfig(**json.loads(path.read_bytes())["controller"])
    return analytic, menu, controller


def run():
    with record_run("lookahead", CONFIG) as rec:
        cfg = rec.parameters
        analytic, menu, controller = inputs(cfg)
        rows, paths, b0 = [], [], []
        for task, eid, gid, view, peg in candidates.cases(menu):
            desc = describe(task)
            key = dict(schema_version=1, run_id=rec.path.name, task_id=task, episode_id=eid,
                       group_id=gid, split_role="diagnostic" if peg else "debug",
                       source_run_id=menu["diagnostic_run"] if peg else "route_b_debug_v1",
                       frame=desc.frame, reference_point=desc.reference_point, action_release=False)
            start = perf_counter_ns()
            delta, _ = conventional(task, view, cfg["b0"], controller)
            cost = perf_counter_ns()-start
            late = cost >= cfg["budget_ms"]*1_000_000
            b0.append(dict(key, method="B0", track="system", elapsed_us=cost/1000,
                           status="timeout_exit" if late else "reference" if delta else "exit",
                           **dict(zip(("dx_m","dy_m","dz_m"), () if late else delta or ()))))
            result, decisions = mechanism(task, view, peg, menu, analytic, cfg)
            allowed = "|".join(c.action.action_id for c in result.allowed)
            for d in decisions:
                rows.append(dict(key, track="mechanism", method=d.method, allowed=allowed,
                                 status=d.status, choice=d.choice, elapsed_us=d.elapsed_ns/1000,
                                 differs_from_B2=d.choice != decisions[1].choice))
                paths.extend(dict(key, method=d.method, **p) for p in d.paths)
        save(rec.path/"decisions.csv", rows)
        save(rec.path/"rollouts.csv", paths)
        save(rec.path/"b0.csv", b0)
        rec.summary.update(action_release=False, physical_executions=0, budget_ms=cfg["budget_ms"],
                           projected_paths=len(paths), debug_states=len(b0)-42)
        for name in ("G", "B2", "lookahead", "B0"):
            part = [r for r in rows+b0 if r["method"] == name and r["task_id"] == "peg"]
            if len(part) != 42:
                raise ValueError("incomplete diagnostic replay")
            times = [r["elapsed_us"]/1000 for r in part]
            summary = dict(status=dict(Counter(r["status"] for r in part)),
                           median_ms=float(np.median(times)), p95_ms=float(np.percentile(times, 95)),
                           max_ms=max(times))
            if name != "B0":
                summary["differs_from_B2"] = sum(r["differs_from_B2"] for r in part)
            rec.summary[name] = summary
    return rec.path


if __name__ == "__main__":
    print(run())
