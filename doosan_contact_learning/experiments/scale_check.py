"""Read paired runs, compare action effects across grids, and refine selected cases."""
import argparse
import json
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .records import record_run, _sha256
from .scale_audit import inputs, menu, snapshot, branch, read, save, ROOT


def verify(path):
    meta = json.loads((path/"manifest.json").read_bytes())
    if meta["stage"] != "scale_audit" or meta["status"] != "completed":
        raise ValueError("incomplete scale audit")
    for name, expected in meta["artifact_sha256"].items():
        if _sha256(path/name) != expected:
            raise ValueError(f"changed input {name}")
    return meta


def effect(trace, zero, us):
    # Last 20 ms, (80,100], aligned to the same physical interval.
    f = trace[:,4:7]-zero[:,4:7]
    return np.stack([f[-1], f[-(20000//us):].mean(axis=0)])


def compare(a, b):
    x = np.linalg.norm(a-b, axis=1)
    return dict(end_diff_n=x[0], mean_diff_n=x[1],
                end_effect_n=np.linalg.norm(b[0]), mean_effect_n=np.linalg.norm(b[1]))


def baseline_windows(job):
    """Recheck the five original horizons on every baseline contact parent."""
    cfg, parent, first, output = job
    eid = parent["episode_id"]
    folder = ROOT/"outputs"/"peg_pilot"/cfg["source"]/eid
    snap,_ = snapshot(folder, parent, cfg, "base", .000125)
    actions = [(i,a,u) for i,(a,mm,u) in enumerate(menu(cfg["steps_mm"])) if mm in (0.,.1)]
    traces = np.stack([branch(snap, u) for _,_,u in actions])
    np.save(output/f"{eid}_base_125.npy", traces)
    grids = {us: np.load(first/f"{eid}_base_{us}.npy")[[i for i,_,_ in actions]]
             for us in (500,250)}
    grids[125] = traces
    rows = []
    for j,(_,a,_) in enumerate(actions[1:], 1):
        for ms in (20,40,60,80,100):
            effects = {}
            for us, grid in grids.items():
                stop = ms*1000//us+1
                effects[us] = effect(grid[j,:stop],grid[0,:stop],us)
            for us in (500,250):
                rows.append(dict(parent=eid,stage=parent["planned_stage"],action=a,ms=ms,
                                 coarse_us=us, **compare(effects[us], effects[us//2])))
    return rows


def run(first, reverse):
    ma, mb = verify(first), verify(reverse)
    if (ma["config_sha256"] != mb["config_sha256"] or ma["source_sha256"] != mb["source_sha256"]
            or json.loads((first/"summary.json").read_bytes())["reverse"]
            or not json.loads((reverse/"summary.json").read_bytes())["reverse"]):
        raise ValueError("expected matching forward and reverse runs")
    for name, sha in ma["artifact_sha256"].items():
        if name.endswith((".csv", ".npy")) and name != "events.csv" and mb["artifact_sha256"].get(name) != sha:
            raise ValueError(f"order dependence {name}")
    with record_run("scale_check", first/"config.json") as rec:
        cfg = rec.parameters
        parents, _ = inputs(cfg)
        actions = list(menu(cfg["steps_mm"]))
        jobs = [(cfg,p,first,rec.path) for p in parents if p["planned_stage"] != "approach"]
        with ProcessPoolExecutor(max_workers=4) as pool:
            windows = [r for batch in pool.map(baseline_windows,jobs) for r in batch]
        save(rec.path/"windows.csv", windows)
        grids, selected, summary, robustness = [], [], [], []
        noise = read(first/"noise.csv")
        for profile in cfg["profiles"]:
            for stage in ("mouth","inside"):
                cases = []
                for parent in parents:
                    if parent["planned_stage"] != stage:
                        continue
                    eid = parent["episode_id"]
                    arrays = [np.load(first/f"{eid}_{profile}_{us}.npy") for us in (500,250)]
                    for i,(act,mm,u) in enumerate(actions):
                        if not mm:
                            continue
                        a,b = [effect(x[i], x[0], us) for x,us in zip(arrays,(500,250))]
                        row = dict(parent=eid,profile=profile,stage=stage,action=act,mm=mm,**compare(a,b))
                        grids.append(row)
                        if mm == .1:
                            cases.append((row, parent, u, b))
                def rms(key):
                    return float(np.sqrt(np.mean([x[0][key]**2 for x in cases])))
                summary.append(dict(profile=profile, stage=stage, pairs=len(cases),
                    **{k:rms(k) for k in ("end_diff_n","mean_diff_n","end_effect_n","mean_effect_n")}))
                row,parent,u,b = max(cases, key=lambda x:x[0]["end_diff_n"])
                folder = ROOT/"outputs"/"peg_pilot"/cfg["source"]/row["parent"]
                snap,_ = snapshot(folder,parent,cfg,profile,.000125)
                zero,t = branch(snap,np.zeros(3)),branch(snap,u)
                np.save(rec.path/f"{profile}_{stage}_125.npy",np.stack([zero,t]))
                c = effect(t,zero,125)
                selected.append(dict(**row,**{"refined_"+k:v for k,v in compare(b,c).items()}))
                for mm in cfg["steps_mm"]:
                    for sigma in cfg["noise_n"]:
                        for q in (0.,cfg["quantum_n"]):
                            subset = [r for r in noise if r["profile"] == profile and r["stage"] == stage
                                and float(r["mm"]) == mm and float(r["sigma_n"]) == sigma
                                and float(r["quantum_n"]) == q]
                            totals = {k:sum(int(r[k]) for r in subset)
                                      for k in ("comparisons","correct","ties","excluded")}
                            robustness.append(dict(profile=profile,stage=stage,mm=mm,sigma_n=sigma,
                                quantum_n=q,**totals,accuracy=totals["correct"]/totals["comparisons"]
                                if totals["comparisons"] else None))
        for name, data in (("step_comparison",grids),("grid_rms",summary),
                           ("refined",selected),("ordering",robustness)):
            save(rec.path/(name+".csv"), data)
        rec.summary.update(forward=first.name, reverse=reverse.name, order_equal=True,
                           pairs=len(grids), refined_pairs=len(selected))
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("first", type=Path)
    parser.add_argument("reverse", type=Path)
    args = parser.parse_args()
    print(run(args.first,args.reverse))
