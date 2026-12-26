"""Post-hoc refinement of D13 exits, preserving drive and physical prefix."""
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
from hashlib import sha256
from copy import deepcopy
import numpy as np
from assembly_lab.studies import table
from policy.v70_continuous import bounds, BORE
from policy.v70_projection import diagnose
from .v70_ablation import (CASES, OUT as S4, Simulation,
                           scene, base, disturbance, trace, sections, score, camera_at, ACTIONS)
from .v70_ablation_audit import replay
from .v70_confusion import read

OUT = S4.parent/"diagnosis"


def rerun(pair):
    a,c = pair
    i,h = int(c["parent"]),int(c["height"])
    data = dict(parent=i,height=h,A=a["result"],C=c["result"],best=c["best"])
    with np.load(S4/f"p{i}_h{h}.npz") as f:
        prefix = f["prefix"]
    if sha256(prefix.tobytes()).hexdigest()!=c["prefix"] or c["prefix"]!=a["prefix"]:
        raise ValueError("prefix mismatch")
    cam = camera_at(i,prefix[-61])
    data.update(bore_upper=BORE-1.25-max(0,np.linalg.norm(cam[:2])-4))
    if c["result"]!="exit":
        return dict(data,kind="kept",result=c["result"])
    kind,action = diagnose(cam,ACTIONS[int(a["goal"])])
    if action is None:
        return dict(data,kind=kind,result="exit")
    design = scene(i,h,"H20 分段" if h==20 else "原轨迹")
    parent = Simulation(design,3)
    noise = disturbance(2*i+1)
    if base.probe(parent,noise):
        raise ValueError("unexpected stop")
    np.testing.assert_array_equal(prefix,trace(parent))
    sim = deepcopy(parent)
    descent = [(r[0],r[3]) for r in design.parts[3].trajectory]
    base.follow(sim,action[:2],-action[2],2,noise,descent,align_flat=True,lateral=True)
    raw = trace(sim)
    np.testing.assert_array_equal(raw[:len(prefix)],prefix)
    release = round(sim.design.parts[3].release_s/base.DT)
    stats = score(raw,release,sections(design))
    if replay(raw,release,len(prefix)-1,noise,h)!=stats["result"]:
        raise ValueError("score mismatch")
    np.savez_compressed(OUT/f"p{i}_h{h}.npz",raw=raw)
    return dict(data,kind=kind,dx=action[0],dy=action[1],turn=action[2],
                worst=bounds(cam,action[None],1.25,1.25)[0][0],
                sha256=sha256(raw.tobytes()).hexdigest(),**stats)


if __name__=="__main__":
    rows = read(S4/"results.csv")
    records = {(int(r["parent"]),int(r["height"]),r["mode"]):r for r in rows if r["mask"]=="full"}
    with ProcessPoolExecutor(5) as pool:
        output = list(pool.map(rerun,[(records[i,h,"A"],records[i,h,"C"]) for i,h in CASES]))
    table(OUT/"refinement.csv",output)
    print(Counter((r["kind"],r["result"]) for r in output))
