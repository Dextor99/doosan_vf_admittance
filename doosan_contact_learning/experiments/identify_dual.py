"""T23b. Separate affine fits for each T22a grid and target definition."""
from collections import defaultdict
import json
import os
from pathlib import Path

import numpy as np

from policy.load_model import BLOCKS, CHANNELS, TIMES, features, predict
from .decision_data import project
from .identify import checked, fit_block, rms, standardize
from .peg_dual import windows, save
from .peg_pilot import ACTIONS, STAGES, classify, ticks
from .records import ROOT, record_run, _sha256, _write_json
from .split import partition

CONFIG = ROOT/"configs"/"identify_dual.json"
LABELS = ("point","mean")


class Archive:
    def __init__(self, cfg):
        self.base = ROOT/"outputs"/"peg_dual"/cfg["source_run"]
        meta = json.loads(checked(self.base/"manifest.json", cfg["source_manifest_sha256"]).read_bytes())
        if meta["status"] != "completed" or meta["stage"] != "peg_dual":
            raise ValueError("invalid V2 archive")
        self.hashes = meta["artifact_sha256"]
        self.cfg = self.read("config.json")
        plan = self.read("plan.json")
        split = self.read("split.json")
        self.groups, conflicts = partition(plan)
        if (conflicts or self.groups != split["assignments"]
                or self.hashes["plan.json"] != split["input_sha256"]
                or len({g["group_id"] for g in self.groups}) != len(self.groups)):
            raise ValueError("inconsistent frozen split")
        self.variants = {f"{p}_{round(dt*1e6)}":dt for p in self.cfg["profiles"]
                         for dt in self.cfg["time_steps_s"]}

    def read(self, name):
        file = checked(self.base/name,self.hashes[name])
        return np.load(file) if name.endswith(".npy") else json.loads(file.read_bytes())

    def samples(self, variant, role):
        if role not in ("model_fit","validation"):
            raise ValueError("reserved role")
        dt = self.variants[variant]
        start, stride = ticks(self.cfg["decision_s"],dt), ticks(.02,dt)
        for group in self.groups:
            if group["split_role"] != role:
                continue
            eid = group["episode_id"]
            prefix = f"{variant}/{eid}/"
            row = self.read(prefix+"status.json")
            if (row["status"] != "ok" or row["variant"] != variant or row["dt_s"] != dt
                    or row["decision_step"] != start or any(row[k]!=group[k]
                    for k in ("episode_id","group_id","split_role"))):
                raise ValueError(f"trajectory mismatch {prefix}")
            log = self.read(prefix+"sensors.json")
            frames = {k:log["decision"][k]["frames"] for k in ("vision","wrist","pose")}
            view = project(frames,start,dt,self.cfg["sensors"],selected=True)
            modes,_ = classify(view,self.cfg)
            if not modes or "|".join(modes)!=row["modes"] or view!=self.read(prefix+"visible.json"):
                raise ValueError(f"observation mismatch {prefix}")
            trace = self.read(prefix+"trace.npy")
            if not np.array_equal(trace[:,0],np.arange(start+5*stride+1)):
                raise ValueError("invalid trace clock")
            w = trace[start:,-6:]
            point,mean,impulse = windows(w,stride,dt)
            sample = dict(episode_id=eid,group_id=group["group_id"],role=role,modes=modes,
                          action=row["action"],delta=[row[f"d{a}_m"] for a in "xyz"],
                          view=view,point=point,mean=mean)
            if role == "model_fit":
                sample["error"] = [row[f"e{a}_m"] for a in "xyz"]
            else:
                zp,zm,_ = windows(self.read(prefix+"zero.npy"),stride,dt)
                sample.update(zero_point=zp,zero_mean=zm,impulse=impulse,
                              peaks={k:np.linalg.norm(w[:,sl],axis=1).max() for k,sl in BLOCKS.items()})
            yield sample


def fit(samples, cfg):
    if (not samples or any(s["role"] != "model_fit" for s in samples)
            or len({s["group_id"] for s in samples}) != len(samples)
            or cfg["label"] not in LABELS or cfg["ridge"] <= 0):
        raise ValueError("invalid fit or groups")
    model = dict(version=cfg["version"],source=cfg,modes={},frame="peg_task",
                 reference_point="peg_upper_end",channels=CHANNELS,calibrated=False)
    stats = []
    for mode in STAGES:
        subset = [s for s in samples if mode in s["modes"]]
        counts = {a:sum(s["action"]==a for s in subset) for a in ACTIONS}
        if not all(counts.values()):
            raise ValueError(f"missing actions {mode}")
        model["modes"][mode] = {}
        for block in BLOCKS:
            kind = "ridge"
            if mode == "approach" and all(not np.any(s["targets"]) for s in subset):
                kind = "unidentified_zero_control"
                x = np.array([np.r_[features(s["view"],s["delta"],block),s["error"]] for s in subset])
                design = np.column_stack([np.ones(len(x)),standardize(x)[0]])
                sv = np.linalg.svd(design,compute_uv=False)
                rank = int(sum(sv > sv[0]*cfg["relative_rank_cutoff"]))
                report = dict(n=len(x),columns=design.shape[1],effective_rank=rank,condition=None)
                params = dict(singular_values=sv.tolist(),horizons={str(ms):dict(
                    b=[0.]*3,H=np.zeros((3,6)).tolist(),B=np.zeros((3,3)).tolist(),
                    C=np.zeros((3,3)).tolist()) for ms in TIMES})
            else:
                params,report = fit_block(subset,block,cfg)
            params["kind"] = kind
            model["modes"][mode][block] = params
            stats.append(dict(mode=mode,block=block,kind=kind,**report,**counts))
    return model, stats


def freeze(source, rec):
    folder = rec.path/"models"
    folder.mkdir()
    ranks, hashes = [],{}
    for variant in source.variants:
        train = list(source.samples(variant,"model_fit"))
        for label in LABELS:
            cfg = dict(rec.parameters,variant=variant,label=label)
            model,stats = fit([dict(s,targets=s[label]) for s in train],cfg)
            model["fit_groups"] = [s["group_id"] for s in train]
            name = f"{variant}_{label}.json"
            _write_json(folder/name,model)
            hashes[name] = _sha256(folder/name)
            ranks.extend(dict(variant=variant,label=label,**r) for r in stats)
    save(rec.path/"rank_report.csv",ranks)
    _write_json(rec.path/"frozen.json",hashes)
    rec.event("all_models_frozen",_sha256(rec.path/"frozen.json"))
    return hashes


def sign_agreement(a,b,eps):
    if abs(a)<=eps:
        return None
    return int(b*np.sign(a)>eps)


def score(model, sample, label, other):
    """Compare same-parent effects; never pass measured outcomes to predict."""
    if (sample["role"]!="validation" or sample["group_id"] in model["fit_groups"]
            or model["source"]["label"]!=label or other["group_id"]!=sample["group_id"]
            or sample["action"]!=other["action"]):
        raise ValueError("validation group or target mismatch")
    view,delta = sample["view"],sample["delta"]
    hold = np.mean([v["wrench"] for v in view["wrist"]["values"]],axis=0)
    eps = model["source"]["direction_epsilon"]
    for mode in sample["modes"]:
        for i,ms in enumerate(TIMES):
            pred = predict(model,mode,ms,view,delta)
            pred0 = predict(model,mode,ms,view,[0.]*3)
            y,y0 = sample[label][i],sample["zero_"+label][i]
            actual = y-y0
            alt = other[label][i]-other["zero_"+label][i]
            for block,sl in BLOCKS.items():
                def length(x):
                    return float(np.linalg.norm(x[sl]))
                row = dict(variant=model["source"]["variant"],label=label,mode=mode,block=block,
                           group_id=sample["group_id"],episode_id=sample["episode_id"],
                           action=sample["action"],ms=ms,err=length(y-pred),hold=length(y-hold),
                           effect=length(actual),effect_err=length(actual-(pred-pred0)),
                           grid_gap=length(actual-alt),peak=sample["peaks"][block],
                           impulse_err=length(sample["impulse"][i]-.02*pred),
                           predicted_norm=length(pred),target_norm=length(y),
                           direction=sign_agreement(length(y)-length(y0),length(pred)-length(pred0),eps))
                for j,key in enumerate(CHANNELS[sl]):
                    row["residual_"+key] = (y-pred)[sl][j]
                yield row


def aggregate(rows):
    """First reduce within a family, then weight families equally."""
    by_group = defaultdict(list)
    for r in rows:
        by_group[r["group_id"]].append(r)
    families = list(by_group.values())
    active = [g for g in families if g[0]["action"]!="zero"]
    def group_rms(key, groups):
        return rms([rms([x[key] for x in g]) for g in groups]) if groups else None
    data = dict(families=len(families),active=len(active))
    for k in ("err","hold","impulse_err"):
        data[k] = group_rms(k,families)
    for k in ("effect","effect_err","grid_gap"):
        data[k] = group_rms(k,active)
    data["active_err"] = group_rms("err",active)
    signed = [x["direction"] for x in rows if x["direction"] is not None]
    data.update(direction_tests=len(signed),direction_hits=sum(signed),
                wins=sum(rms([x["err"] for x in g])<rms([x["hold"] for x in g]) for g in families))
    return data


def summarize(rows):
    buckets = defaultdict(list)
    for r in rows:
        key = tuple(r[k] for k in ("variant","label","mode","block"))
        for dimension,value in (("overall","all"),("ms",r["ms"]),("action",r["action"])):
            buckets[key+(dimension,value)].append(r)
    tables = defaultdict(list)
    for (variant,label,mode,block,dim,value),part in buckets.items():
        result = aggregate(part)
        tables[dim].append(dict(variant=variant,label=label,mode=mode,block=block,
                                **{dim:value},**result))
    return tables


def audit_families(rows):
    groups = defaultdict(list)
    for r in rows:
        groups[tuple(r[k] for k in ("variant","label","mode","block","group_id"))].append(r)
    reports = []
    for items in groups.values():
        if sorted(r["ms"] for r in items) != list(TIMES):
            raise ValueError("missing horizon")
        first = items[0]
        report = {k:first[k] for k in ("variant","label","mode","block","group_id","episode_id","action")}
        report.update(aggregate(items))
        peak = first["peak"]
        report.update(physical_peak=peak, sampled_peak=max(r["target_norm"] for r in items),
                      nominal_peak=max(r["predicted_norm"] for r in items),
                      peak_shortfall=max(0.,peak-max(r["predicted_norm"] for r in items)))
        reports.append(report)
    return reports


def plot(folder, tables):
    os.environ.setdefault("MPLCONFIGDIR",str(ROOT/".tmp"/"matplotlib"))
    from matplotlib.figure import Figure
    from matplotlib.colors import TwoSlopeNorm
    from matplotlib.cm import ScalarMappable

    for name,dim,columns,num,den,title in [
        ("horizon","ms",TIMES,"err","hold","Load RMSE / hold RMSE"),
        ("direction","action",ACTIONS[1:],"effect_err","effect","Action-effect RMSE / measured effect RMS")]:
        profile_labels = sorted({r["variant"] for r in tables[dim]})
        axes_y = [(v,l) for v in profile_labels for l in LABELS]
        fig = Figure(figsize=(13,7),layout="constrained")
        axes = fig.subplots(1,4,sharey=True)
        norm = TwoSlopeNorm(vmin=0,vcenter=1,vmax=2)
        for ax,(mode,block) in zip(axes,[(m,b) for m in ("mouth","inside") for b in BLOCKS]):
            cells = {(r["variant"],r["label"],r[dim]):r for r in tables[dim]
                     if r["mode"]==mode and r["block"]==block}
            data = np.full((len(axes_y),len(columns)),np.nan)
            for i,(v,l) in enumerate(axes_y):
                for j,col in enumerate(columns):
                    row = cells[v,l,col]
                    if row[den]:
                        data[i,j] = row[num]/row[den]
            ax.imshow(data,cmap="RdBu_r",norm=norm,aspect="auto")
            ax.set_xticks(range(len(columns)),columns)
            ax.xaxis.tick_top()
            ax.set_title(mode.capitalize()+" / "+block,pad=12)
            ax.set_yticks(range(len(axes_y)),[f"{v}   {l}" for v,l in axes_y])
            for i,j in np.ndindex(data.shape):
                val = data[i,j]
                ax.text(j,i,f"{val:.2f}",ha="center",va="center",fontsize=8,
                        color="white" if val<.42 or val>1.58 else "black")
            for y in (3.5,7.5,11.5):
                ax.axhline(y,color="white",lw=2)
        fig.colorbar(ScalarMappable(norm=norm,cmap="RdBu_r"),ax=axes,shrink=.8,extend="max")
        fig.suptitle(title+"    |    validation    |    blue < 1 < red",fontsize=15)
        fig.savefig(folder/(name+".png"),dpi=150)


def run():
    with record_run("identify_dual",CONFIG) as rec:
        source = Archive(rec.parameters)
        hashes = freeze(source,rec)
        rows = []
        for profile in source.cfg["profiles"]:
            sets = {v:{s["group_id"]:s for s in source.samples(v,"validation")}
                    for v in (profile+"_500",profile+"_250")}
            for variant,other in (tuple(sets),tuple(reversed(sets))):
                for label in LABELS:
                    name = f"{variant}_{label}.json"
                    file = checked(rec.path/"models"/name,hashes[name])
                    model = json.loads(file.read_bytes())
                    for gid,s in sets[variant].items():
                        rows.extend(score(model,s,label,sets[other][gid]))
        save(rec.path/"residuals.csv",rows)
        tables = summarize(rows)
        for key,items in tables.items():
            save(rec.path/(key+".csv"),items)
        save(rec.path/"families.csv",audit_families(rows))
        plot(rec.path/"figures",tables)
        rec.summary.update(models=len(hashes),fit_groups=len(model["fit_groups"]),
            validation_groups=len({r["group_id"] for r in rows}),calibrated=False,
            frozen_sha256=_sha256(rec.path/"frozen.json"),rows=len(rows))
    return rec.path


if __name__ == "__main__":
    print(run())
