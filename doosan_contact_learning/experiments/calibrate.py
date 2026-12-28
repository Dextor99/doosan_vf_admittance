"""T24 family-level calibration and independent simulation audit. No action release."""
import argparse
from collections import defaultdict
from itertools import product
import json
from math import ceil, sqrt
from pathlib import Path

import numpy as np

from policy.load_model import BLOCKS, TIMES, predict, vector
from .calibration_data import CONFIG, diagnostic_plan, inputs
from .decision_data import project
from .identify import checked
from .peg_pilot import STAGES, classify, ticks
from .peg_dual import save, windows
from .split import digest, partition, write_rows
from .records import _sha256, _write_json, record_run


def quantile(scores, target):
    ordered = sorted(scores)
    if (not 0 < target < 1 or not ordered or not np.isfinite(ordered).all()
            or ordered[0] < 0):
        raise ValueError("invalid scores or target")
    rank = ceil((len(ordered)+1)*target)
    if rank > len(ordered):
        raise ValueError("too few independent families for finite radius")
    return dict(n=len(ordered),rank=rank,radius=float(ordered[rank-1]),maximum=float(ordered[-1]))


def wilson(hits,n):
    if not 0 <= hits <= n or not n:
        raise ValueError("invalid counts")
    z = 1.959963984540054
    p = hits/n
    mid = (p+z*z/(2*n))/(1+z*z/n)
    half = z*sqrt((p*(1-p)+z*z/(4*n))/n)/(1+z*z/n)
    return max(0.,mid-half),min(1.,mid+half)


def box_radius(matrix, width):
    """Ball enclosing all eight mapped vertices for one block and horizon."""
    width = vector(width,(3,))
    if min(width)<0:
        raise ValueError("negative width")
    vertices = np.array(list(product((-1,1),repeat=3)))*width
    return float(np.linalg.norm(vertices @ vector(matrix,(3,3)).T,axis=1).max())


# The original Linux plan fixes the exact coordinates used to collect T24.
# On Windows some sin/cos results differ by one bit. Only this byte-identical
# archive can supply the original coordinates, never a newly generated plan.
T24_PLAN_SHA256 = "8fa7d93b7aea26dafb9cac416f781f479563ded1bb711c2957a2c7cba2d9ba9d"


def archive_groups(plan, saved):
    """Verify a hash-pinned plan against generated rows and recompute its split."""
    for generated, frozen in zip(plan["episodes"], saved["episodes"], strict=True):
        if generated["initial_family"] != digest(generated["initial"]):
            raise ValueError("generated family mismatch")
        for field in ("initial", "target"):
            a, b = generated[field], frozen[field]
            if len(a) != 3 or len(b) != 3 or a[2] != b[2]:
                raise ValueError("diagnostic depth mismatch")
            try:
                np.testing.assert_array_max_ulp(a[:2], b[:2], maxulp=2)
            except AssertionError as exc:
                raise ValueError("diagnostic coordinate mismatch") from exc
            generated[field] = list(b)
        generated["initial_family"] = digest(generated["initial"])
    groups, conflicts = partition(plan)
    if conflicts or plan != saved:
        raise ValueError("diagnostic plan mismatch")
    return groups


def diagnostics(folder, cfg, source):
    meta = json.loads((folder/"manifest.json").read_bytes())
    if (meta["stage"]!="calibration_data" or meta["status"]!="completed"
            or meta["parameters"]!=cfg):
        raise ValueError("wrong diagnostic archive")
    def read(name):
        path = checked(folder/name, meta["artifact_sha256"][name])
        return np.load(path) if name.endswith(".npy") else json.loads(path.read_bytes())
    plan, groups = diagnostic_plan(cfg,source)
    saved = read("plan.json")
    if saved != plan and meta["artifact_sha256"]["plan.json"] == T24_PLAN_SHA256:
        groups = archive_groups(plan, saved)
    if (saved!=plan or read("split.json")["assignments"]!=groups
            or {g["group_id"] for g in groups} & {g["group_id"] for g in source.groups}):
        raise ValueError("diagnostic provenance mismatch")
    return groups, read


def samples(groups, read, role, variant, cfg):
    if role not in ("residual_cal","diagnostic"):
        raise ValueError("forbidden source role")
    dt = {"base_250":.00025,"base_500":.0005}[variant]
    step, stride = ticks(cfg["decision_s"],dt),ticks(.02,dt)
    for g in groups:
        if g["split_role"] != role:
            continue
        eid = g["episode_id"]
        prefix = f"{variant}/{eid}/"
        row = read(prefix+"status.json")
        if (row["status"]!="ok" or row["dt_s"]!=dt or row["decision_step"]!=step
                or row["variant"]!=variant or any(row[k]!=g[k] for k in
                ("episode_id","split_role","group_id"))):
            raise ValueError(f"invalid row {prefix}")
        log = read(prefix+"sensors.json")
        messages = {k:log["decision"][k]["frames"] for k in ("vision","wrist","pose")}
        view = project(messages,step,dt,cfg["sensors"],selected=True)
        modes,_ = classify(view,cfg)
        if not modes or "|".join(modes)!=row["modes"] or view!=read(prefix+"visible.json"):
            raise ValueError("invalid observation")
        trace = read(prefix+"trace.npy")
        if not np.array_equal(trace[:,0],np.arange(step+5*stride+1)):
            raise ValueError("invalid time grid")
        w = trace[step:,-6:]
        if not np.isfinite(w).all():
            raise ValueError("nonfinite wrench")
        point,mean,_ = windows(w,stride,dt)
        yield dict(episode_id=eid,group_id=g["group_id"],role=role,variant=variant,
                   view=view,modes=modes,delta=[row[f"d{a}_m"] for a in "xyz"],
                   action=row["action"],point=point,mean=mean,w=w,stride=stride)


def predictions(model,s,mode):
    src = model["source"]
    if (s["variant"]!=src["variant"] or s["group_id"] in model["fit_groups"]
            or mode not in s["modes"]):
        raise ValueError("incompatible group, mode or model")
    def forecast(delta):
        return np.stack([predict(model,mode,t,s["view"],delta) for t in TIMES])
    pred = forecast(s["delta"])
    return pred, s[src["label"]]-pred, forecast([0.]*3)


def calibrate(model, data, target):
    scores = defaultdict(dict)
    for s in data:
        if s["role"]!="residual_cal":
            raise ValueError("not a calibration family")
        for mode in s["modes"]:
            _,err,_ = predictions(model,s,mode)
            if not np.isfinite(err).all():
                raise ValueError("nonfinite residual")
            group = scores[mode].setdefault(s["group_id"],dict(segments=0,force=0.,moment=0.))
            group["segments"] += 1
            for block,sl in BLOCKS.items():
                group[block] = max(group[block],float(np.linalg.norm(err[:,sl],axis=1).max()))
    params = {}
    for mode in STAGES:
        params[mode] = {block:quantile([g[block] for g in scores[mode].values()],target)
                        for block in BLOCKS}
    return params,scores


def audit(model, name, s, params, methods):
    if s["role"]!="diagnostic":
        raise ValueError("independent diagnostics only")
    width = s["view"]["vision"]["values"][-1]["half_width_m"]
    stride = s["stride"]
    for mode in s["modes"]:
        pred,err,zero = predictions(model,s,mode)
        for block,sl in BLOCKS.items():
            residual = params[mode][block]["radius"]
            curves = model["modes"][mode][block]["horizons"]
            for i,ms in enumerate(TIMES):
                geo = box_radius(curves[str(ms)]["C"],width)
                observed = np.linalg.norm(err[i,sl])
                norm = np.linalg.norm(pred[i,sl])
                gap = np.linalg.norm((pred[i]-zero[i])[sl])
                loads = np.linalg.norm(s["w"][i*stride:(i+1)*stride+1,sl],axis=1)
                peak = loads.max()
                for method in methods:
                    radius = {"nominal":0.,"geometry":geo,"residual":residual,
                              "combined":geo+residual}[method]
                    yield dict(model=name,mode=mode,method=method,block=block,ms=ms,
                        episode_id=s["episode_id"],group_id=s["group_id"],action=s["action"],
                        residual=observed,radius=radius,covered=int(observed<=radius),
                        predicted_norm=norm,upper=norm+radius,peak=peak,
                        peak_ms=20*(i+int(loads.argmax())/stride),
                        missed=int(peak>norm+radius),excess=max(0.,peak-norm-radius),
                        action_gap=gap,width_ratio=2*radius/gap if gap>1e-12 else None)


def aggregate(rows):
    families = defaultdict(list)
    for r in rows:
        families[r["group_id"]].append(r)
    flags, ratios = [],[]
    for part in families.values():
        if {(r["block"],r["ms"]) for r in part} != set(product(BLOCKS,TIMES)):
            raise ValueError("incomplete family")
        flags.append(dict(
            force=all(r["covered"] for r in part if r["block"]=="force"),
            moment=all(r["covered"] for r in part if r["block"]=="moment"),
            joint=all(r["covered"] for r in part),
            peak_force=all(not r["missed"] for r in part if r["block"]=="force"),
            peak_moment=all(not r["missed"] for r in part if r["block"]=="moment"),
            peak_joint=all(not r["missed"] for r in part)))
        ratios.extend((r["block"],r["width_ratio"]) for r in part if r["width_ratio"] is not None)
    n = len(flags)
    result = dict(families=n,observations=len(rows))
    for key in flags[0]:
        hits = sum(f[key] for f in flags)
        lo,hi = wilson(hits,n)
        result.update({key+"_hits":hits,key:hits/n,key+"_lo":lo,key+"_hi":hi})
    for block in BLOCKS:
        vals = [x for b,x in ratios if b==block]
        result[block+"_ratios"] = len(vals)
        result[block+"_width_ratio"] = np.median(vals) if vals else None
    result["covered_but_missed"] = sum(f["joint"] and not f["peak_joint"] for f in flags)
    return result


def run(diagnostic):
    with record_run("calibrate",CONFIG) as rec:
        cfg = rec.parameters
        scope,models,source = inputs(cfg)
        _write_json(rec.path/"scope.json",scope)
        params,scores,used = {},[],set()
        variants = sorted({m["source"]["variant"] for m in models.values()})
        for v in variants:
            data = list(samples(source.groups,source.read,"residual_cal",v,source.cfg))
            for name,m in models.items():
                if m["source"]["variant"]!=v:
                    continue
                params[name],groups = calibrate(m,data,cfg["target"])
                for mode,entries in groups.items():
                    used.update(entries)
                    scores.extend(dict(model=name,mode=mode,group_id=k,**val) for k,val in entries.items())
        save(rec.path/"scores.csv",scores)
        file = rec.path/"calibration.json"
        _write_json(file,dict(version=cfg["version"],scope=scope,target=cfg["target"],
            quantile=cfg["quantile"],family_ids=sorted(used),radii=params,action_release=False))
        rec.event("radii_frozen",_sha256(file))
        groups,read = diagnostics(diagnostic,cfg,source)
        rows = []
        for v in variants:
            for s in samples(groups,read,"diagnostic",v,source.cfg):
                for name,m in models.items():
                    if m["source"]["variant"]==v:
                        rows.extend(audit(m,name,s,params[name],cfg["estimators"]))
        save(rec.path/"diagnostics.csv",rows)
        write_rows(rec.path/"missed_peaks.csv",list(rows[0]),[r for r in rows if r["missed"]])
        buckets = defaultdict(list)
        for r in rows:
            buckets[r["model"],r["mode"],r["method"]].append(r)
        coverage = [dict(model=name,mode=mode,method=method,**aggregate(part))
                    for (name,mode,method),part in buckets.items()]
        save(rec.path/"coverage_by_mode.csv",coverage)
        rec.summary.update(diagnostic_run=diagnostic.name,diagnostic_families=len(groups),
            diagnostic_manifest_sha256=_sha256(diagnostic/"manifest.json"),
            calibration_families=len(used),calibration_sha256=_sha256(file),
            primary=scope["primary"],action_release=False)
    return rec.path


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("diagnostic",type=Path)
    print(run(parser.parse_args().diagnostic))
