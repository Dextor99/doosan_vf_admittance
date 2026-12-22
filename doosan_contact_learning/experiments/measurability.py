"""T32e read-only crosswalk. No hardware interface, model fitting or rollout."""
from collections import defaultdict
from itertools import pairwise
import json
from statistics import fmean

import numpy as np

from .identify import checked
from .peg_dual import save
from .recheck import rows
from .records import ROOT, record_run

CONFIG = ROOT/"configs"/"measurability.json"
LEGACY = ROOT.parent/"doosan_vf_admittance"
CHANNELS = {
    "axial_force": ("N", "载荷轴向、正负号和同步采样"),
    "lateral_force": ("N", "横向投影与运动背景分布"),
    "torsion": ("N·m", "工具轴投影、力臂与换点"),
    "bending": ("N·m", "弯矩分量、参考点与换点"),
    "vision_position": ("m", "配准、重复装夹、遮挡与位置真值"),
    "vision_direction": ("rad", "配准和方向真值、翻转记录"),
    "following": ("m", "内部目标与实测轨迹同钟对齐"),
    "delay": ("s", "采样、到达、决策与命令生效时钟"),
}


def source(cfg, stage, name):
    batch, digest = cfg["runs"][stage]
    folder = ROOT/"outputs"/stage/batch
    meta = json.loads(checked(folder/"manifest.json",digest).read_bytes())
    if meta["stage"]!=stage or meta["status"]!="completed":
        raise ValueError("wrong archive")
    return checked(folder/name,meta["artifact_sha256"][name])


def static(data):
    out = []
    for axis in ("fx_n","fy_n","fz_n","mx_nm","my_nm","mz_nm"):
        x = np.asarray([float(r[axis]) for r in data if r["group"]=="baseline"])
        if len(x)<2 or not np.isfinite(x).all():
            raise ValueError("invalid static record")
        levels = np.unique(x.round(6))
        out.append(dict(axis=axis,frames=len(x),mean=x.mean(),sd=x.std(ddof=1),
                        levels=len(levels),min_gap=np.diff(levels).min() if len(levels)>1 else None))
    return out


def tracking(data):
    times = np.array([float(r["time_s"]) for r in data])
    error = np.array([[float(r[f"target_{a}_mm"])-float(r[f"actual_{a}_mm"])
                       for a in "xyz"] for r in data])
    if not np.isfinite(error).all() or not np.isfinite(times).all() or np.any(np.diff(times)<=0):
        raise ValueError("invalid tracking series")
    seq = [r.get("robot_sequence") for r in data]
    repeated = gap = None
    if any(seq) and not all(seq):
        raise ValueError("partial robot sequence")
    if all(seq):
        fresh = [True]+[a!=b for a,b in pairwise(seq)]
        repeated = len(seq)-sum(fresh)
        if sum(fresh)>1:
            gap = np.median(np.diff(times[fresh]))
    err_m = np.linalg.norm(error,axis=1)/1000
    return dict(rows=len(data),mode=data[0]["mode"],first_s=times[0],last_s=times[-1],
                median_row_s=np.median(np.diff(times)),repeated_sequence=repeated,
                median_update_s=gap,last_error_m=err_m[-1],max_error_m=max(err_m))


def classify(name):
    # These roles apply only to the pinned legacy catalog, never to a new capture.
    if name == "results/offset_baseline_20261112.csv":
        return "static"
    if name.startswith("results/sdu"):
        return "offline_excluded"
    if name.startswith("logs/sdu_") and name.endswith(".csv"):
        return "free_motion"
    if name.endswith((".md",".cpp",".txt")):
        return "metadata"
    raise ValueError("unreviewed source")


def history(cfg, out):
    old = json.loads(source(cfg,"scale_audit","summary.json").read_bytes())["historical_inputs"]
    if any(cfg["history"].get(k)!=v for k,v in old.items()):
        raise ValueError("legacy provenance changed")
    files = {}
    audit, series, levels = [], [], []
    for name, digest in cfg["history"].items():
        path = LEGACY/name
        if path.is_file():
            files[name] = checked(path,digest)
        role = classify(name)
        audit.append(dict(path=name,sha256=digest,present=name in files,role=role,matched=False))
    for item in audit:
        name = item["path"]
        if not item["present"]:
            continue
        if item["role"]=="static":
            levels = static(rows(files[name]))
        if item["role"]=="free_motion":
            settings = files.get(name+".config.txt")
            info = dict(line.split("=",1) for line in settings.read_text().splitlines() if "=" in line) if settings else {}
            data = rows(files[name])
            if any(r["mode"] not in ("free-6d","free-xyz") for r in data):
                raise ValueError("not an audited free-motion log")
            series.append(dict(source=name,filter_parameter_s=info.get("filter_s"),
                               sensor_to_tcp_m=info.get("sensor_to_tcp_m"),**tracking(data)))
    save(out/"inventory.csv",audit)
    save(out/"static.csv",levels)
    save(out/"tracking.csv",series)
    return dict(verified=sum(r["present"] for r in audit),sources=len(audit),free_logs=len(series),
                static_frames=levels[0]["frames"] if levels else None)


def summarize(data, action_a, action_b, metrics, trials):
    """Paired peak differences. Average absolute gaps within each parent first."""
    pairs = defaultdict(dict)
    for r in data:
        key = r["episode_id"],int(r["trial"])
        action = r["action"]
        if action in pairs[key] or key[1] not in trials:
            raise ValueError("bad action/trial")
        pairs[key][action] = r
    grouped = defaultdict(list)
    for (eid,_), part in pairs.items():
        if action_a in part and action_b in part:
            a,b = part[action_a],part[action_b]
            grouped[eid].append([abs(fn(a)-fn(b)) for fn in metrics.values()])
    if any(len(v)!=len(trials) for v in grouped.values()):
        raise ValueError("incomplete paired trials")
    if not grouped:
        return []
    x = np.stack([np.mean(v,axis=0) for v in grouped.values()])
    if not np.isfinite(x).all():
        raise ValueError("nonfinite simulated difference")
    return [dict(a=action_a,b=action_b,metric=k,parents=len(x),paired_trials=len(x)*len(trials),
                 median=med,p90=high) for k,(med,high) in zip(metrics,np.quantile(x,[.5,.9],axis=0).T)]


def simulated(cfg):
    peg = rows(source(cfg,"recheck","physical.csv"))
    states = {r["episode_id"]:r for r in rows(source(cfg,"surface_gate","states.csv"))}
    surf = [dict(r,action=r["first"],shape=states[r["episode_id"]]["shape"])
            for r in rows(source(cfg,"surface_gate","check_physical.csv"))]
    def absolute(r,k,u):
        return max(abs(float(r[k+"_min_"+u])),abs(float(r[k+"_max_"+u])))
    pm = dict(axial_force=lambda r:absolute(r,"resistance","n"),
              lateral_force=lambda r:float(r["lateral_max_n"]),
              torsion=lambda r:absolute(r,"torsion","nm"), bending=lambda r:float(r["bending_max_nm"]))
    sm = dict(normal_force=lambda r:float(r["normal_n"]),wrist_magnitude=lambda r:float(r["moment_nm"]),
              path_error=lambda r:float(r["path_m"]))
    gaps = []
    for mode in ("mouth","inside"):
        part = [r for r in peg if r["mode"]==mode]
        gaps.extend(dict(task="peg",stage=mode,**r) for r in
                    summarize(part,"advance_1_zero","retreat",pm,range(5,9)))
    for shape in ("flat","slope","arc"):
        part = [r for r in surf if r["shape"]==shape]
        for a in ("press","ease","left","right","slow"):
            gaps.extend(dict(task="surface",stage=shape,**r) for r in
                        summarize(part,a,"nominal",sm,range(4,8)))
    for r in gaps:
        r["unit"] = ("m" if r["metric"]=="path_error" else "N" if r["metric"].endswith("force")
                     else "N·m")
    return gaps


def evidence(gaps):
    for task, stages in (("peg",("mouth","inside")),("surface",("flat","slope","arc")),
                         ("placement",("entry","seat","hold"))):
        for stage in stages:
            for channel,(unit,missing) in CHANNELS.items():
                ref = dict(peg="peg_upper_end",surface="tool_wrist",placement="part_wrist")[task]
                if channel.startswith("vision"):
                    ref = "相机与工装"
                elif channel in ("following","delay"):
                    ref = "TCP" if channel=="following" else "设备与主机时钟"
                metric = "normal_force" if task=="surface" and channel=="axial_force" else channel
                sim = [r for r in gaps if (task,stage,metric)==(r["task"],r["stage"],r["metric"])]
                yield dict(task=task,stage=stage,channel=channel,unit=unit,sim_reference=ref,
                           sim_window="0–100 ms" if task=="peg" and sim else
                                      "[20,120) ms" if sim else None,
                           sim_metric=metric if sim else None,
                           sim_median_gaps="|".join(f'{r["a"]}-{r["b"]}={r["median"]:.9g}' for r in sim),
                           actual_reference="未知",bandwidth_hz="未知",window_s="未知",
                           background="未知",contact_difference="未知",matched_blocks=0,
                           false_positive_rate=None,false_negative_rate=None,
                           status="未知",gap=missing)


def run():
    with record_run("measurability",CONFIG) as rec:
        cfg = rec.parameters
        if cfg["training"] is not False or cfg["action_release"] is not False:
            raise ValueError("read-only review")
        rec.summary.update(history(cfg,rec.path))
        gaps = simulated(cfg)
        save(rec.path/"sim_gaps.csv",gaps)
        table = list(evidence(gaps))
        save(rec.path/"channels.csv",table)
        peg = rows(source(cfg,"recheck_review","independent_recheck.csv"))
        surf = rows(source(cfg,"surface_gate_review","independent_recheck.csv"))
        r2 = [r for r in rows(source(cfg,"recheck_review","r2_review.csv")) if r["subset"]=="all"]
        save(rec.path/"r2_counts.csv",r2)
        gains = []
        for name, data, key in (("peg",peg,"gain"),("surface",surf,"check_best")):
            values = [float(r[key]) for r in data if r[key]]
            gains.append(dict(task=name,parents=len(data),comparable=len(values),mean_gain=fmean(values),
                              eligible=sum(r["eligible"]=="True" for r in data)))
        save(rec.path/"gains.csv",gains)
        rec.summary.update(channels=len(table),matched_blocks=sum(r["matched_blocks"] for r in table),
                           unknown=sum(r["status"]=="未知" for r in table),
                           training=False,action_release=False)
    return rec.path


if __name__=="__main__":
    print(run())
