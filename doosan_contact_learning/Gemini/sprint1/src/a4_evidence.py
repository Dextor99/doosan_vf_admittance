"""Offline-only assembly of the compact score ledger. Pose truth enters only here."""
from collections import defaultdict
import csv
import json

import numpy as np
from assembly_lab.v7_height import inputs
from .a2_geometry import endpoints
from .a3_archives import records
from .a3_theorem import polygon_distance
from .a4_decisions import observations
from .a4_probe import original
from .a4_protocol import (CAL, ENDPOINTS, LIGHT, LOCAL, METHODS, OLD, OUT,
                          PRELOAD, PURE, SENS, XJC, jobs, name)
from .continuous_fusion import project
from .a4_witness import conflict
from .run_a2 import cohort

TEXT = {"key", "case", "cohort", "stage", "budget", "method", "prefix", "source",
        "stop", "reason", "decision", "gate_reason", "phase", "compatible",
        "height_modes", "trajectory_sha256", "execution"}


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write_csv(path, rows):
    keys = dict.fromkeys(k for r in rows for k in r)
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(keys), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def load():
    def value(k, v):
        if k in TEXT:
            return v
        if not v:
            return None
        if v in ("True", "False"):
            return v == "True"
        x = float(v)
        if not np.isfinite(x):
            raise ValueError(k)
        return x
    return [{k: value(k, v) for k, v in r.items()} for r in records(OUT/"summary.csv")]


def group(rows, *fields):
    d = defaultdict(list)
    for r in rows:
        d[tuple(r[k] for k in fields)].append(r)
    return d


def cohort_name(job, stage, budget):
    j, _, h = job
    if h:
        return "D13_cal" if budget == CAL else "D13_xjc"
    return ("G2_" if j in (4, 5) else "G4_")+stage


def membership(job, obs):
    pieces = project(obs, "joint")
    j, i, h = job
    if h:
        xy, old, err, _ = inputs(i)
        theta = old[2]+err
    else:
        pose = cohort(j)[0][i]
        xy, theta = pose[:2], pose[2]
    return any(p.lo-1e-8 <= theta <= p.hi+1e-8 and polygon_distance(p.polygon, xy) <= 1e-7
               for p in pieces)


def assemble():
    rows = []
    times = read_json(LOCAL/"timings.json")
    diagnostics = read_json(LOCAL/"diagnostics.json")
    motions = group([r for job in jobs() for tag in ("base", "fusion")
                     for r in read_json(LOCAL/tag/(name(job)+".json"))], "key")
    for key, job, info, obs in observations():
        stage, budget = info["stage"], obs.budget
        meta = dict(case=name(job), cohort=cohort_name(job, stage, budget.name),
                    stage=stage, budget=budget.name, parent=job[1], height=job[2],
                    prefix=info["prefix"], source=info["source"], fork=info["fork"],
                    sample=info["sample"], samples=info["samples"], encoder_z_mm=info["z"],
                    probe_fz_N=info["wrench"][2], probe_peak_N=info["peak"],
                    probe_peak_Nm=info["moment"], block_min_N=min(info["block_fz"], default=None),
                    block_max_N=max(info["block_fz"], default=None),
                    eps_f_N=budget.force, eps_tau_Nm=budget.torque, joint_contains_truth=membership(job, obs))
        checks = diagnostics[key]
        if checks.pop("initial_check") != meta["joint_contains_truth"]:
            raise ValueError("archived initial state mismatch")
        meta.update(checks, witness_excess_mm=conflict(obs))
        for entry in motions[key,]:
            r = dict(entry)
            r["initial_ms"] = r["ms"]
            r["ms"] = times[key][r["method"]]
            dx, dy, turn = r.pop("action")
            allowed = r["decision"] == "execute"
            result = dict(meta, **r, dx_mm=dx, dy_mm=dy, turn_deg=turn,
                          execution="strict" if allowed else "degraded_fallback")
            for k in ENDPOINTS:
                # Rollout columns include the separately labelled counterfactual.
                result["strict_"+k] = allowed and result[k]
                result["fallback_only_"+k] = None if allowed else result[k]
            rows.append(result)
    OUT.mkdir(exist_ok=True, parents=True)
    write_csv(OUT/"summary.csv", rows)


def expected_keys():
    for job in jobs():
        for stage, b in ([(OLD, CAL), (OLD, XJC)] if job[2] else [(LIGHT, XJC), (PRELOAD, XJC)]):
            yield f"{name(job)}/{stage}/{b}", job, stage, b


def audit(rows):
    blocks = group(rows, "key")
    if len(rows) != 2720 or len(blocks) != 352:
        raise ValueError("incomplete ledger")
    for key, job, stage, b in expected_keys():
        block = blocks[key,]
        methods = {*METHODS, PURE} if job[2] else {*METHODS, PURE, SENS}
        if len(block) != len(methods) or {r["method"] for r in block} != methods:
            raise ValueError(f"unpaired {key}")
        fixed = ("prefix", "source", "sample", "samples", "fork", "encoder_z_mm", "probe_fz_N",
                 "eps_f_N", "eps_tau_Nm", "joint_contains_truth")
        if len(group(block, *fixed)) != 1:
            raise ValueError("different observations")
        for r in block:
            if (r["stage"] != stage or r["budget"] != b or r["case"] != name(job)
                    or r["cohort"] != cohort_name(job, stage, b)
                    or r["source"] != original()[(job[1], job[2]) if job[2] else name(job)]
                    or (stage != PRELOAD and r["source"] != r["prefix"])):
                raise ValueError("input mismatch")
            if (r["sample"] > r["fork"]-2 or np.hypot(r["dx_mm"], r["dy_mm"]) > 8.0000001
                    or abs(r["turn_deg"]) > 10 or r["ms"] <= 0
                    or r["assembly_ms"] != .5*r["steps"]):
                raise ValueError("delay, timing or stroke")
            if stage == PRELOAD and (r["samples"] != 50 or
                    not 3 <= r["block_min_N"] <= r["probe_fz_N"] <= r["block_max_N"] <= 4.5):
                raise ValueError("invalid preload")
            if stage == OLD and (r["samples"] != 5 or r["sample"] != r["fork"]-2):
                raise ValueError("invalid D13 window")
            if b == XJC and (r["eps_f_N"], r["eps_tau_Nm"]) != (.15, .010):
                raise ValueError("XJC budget mismatch")
            if r["method"] == PURE and r["turn_deg"] != 0:
                raise ValueError("visual yaw for pure wrench")
            if ((r["peak_force_N"] > 12 or r["peak_moment_Nm"] > .5) != (r["stop"] == "load")
                    or r["peak_force_N"] < r["probe_peak_N"]-1e-8
                    or r["peak_moment_Nm"] < r["probe_peak_Nm"]-1e-8):
                raise ValueError("invalid protection")
            allowed = r["decision"] == "execute"
            if r["method"] in (*METHODS[4:], SENS):
                cap = {METHODS[4]: 0., METHODS[5]: .5, SENS: 1.}[r["method"]]
                if (r["witness_excess_mm"] is not None and r["witness_excess_mm"] > 2*cap+1e-6
                        and allowed):
                    raise ValueError("released despite a conflict witness")
                if r["cap_mm"] != cap:
                    raise ValueError("invalid capture allowance")
                phase = ("I" if r["force_feasible"] else "II") if r["vision_feasible"] else (
                    "III" if r["force_feasible"] else "IV")
                if (allowed != (r["gate_reason"] == "ok")
                        or r["phase"] != (phase if allowed else "V")
                        or (allowed and (not r["yaw_ok"] or r["margin_mm"] < -1e-8))
                        or r["area_ratio"] > 1.0000001
                        or (not allowed and r["decision"] != "abstain_phase_V")):
                    raise ValueError("invalid convex gate")
            elif not allowed:
                raise ValueError("missing baseline")
            if r["execution"] != ("strict" if allowed else "degraded_fallback"):
                raise ValueError("hidden fallback")
            for k, passed in endpoints(r).items():
                if r[k] != passed or r["strict_"+k] != (allowed and passed) or (
                        r["fallback_only_"+k] != (None if allowed else passed)):
                    raise ValueError(f"score mismatch {key} {k}")
    for (budget,), block in group(rows, "budget").items():
        if len(group(block, "eps_f_N", "eps_tau_Nm")) != 1:
            raise ValueError(f"budget changed inside {budget}")
    for (case, stage), block in group(rows, "case", "stage").items():
        if len(group(block, "prefix", "fork", "source", "sample", "probe_fz_N")) != 1:
            raise ValueError("different common prefix")
        for same in group(block, "dx_mm", "dy_mm", "turn_deg").values():
            if len(group(same, "trajectory_sha256", *ENDPOINTS)) != 1:
                raise ValueError("identical actions diverged")
