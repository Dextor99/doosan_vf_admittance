"""Counterfactual color/depth swaps for three preselected grid points."""
import csv
import numpy as np
from s25_yaw_ablation import f, a, g, REP


def pairs():
    with (f.OUT/"b33_errors.csv").open(encoding="utf8") as file:
        rows=list(csv.DictReader(file))
    for k in REP:
        valid=[r for r in rows if r["point"]==k and r["mode"]=="single" and r["status"]=="ok"]
        ordered=sorted(valid,key=lambda r:float(r["dyaw_deg"]))
        yield k,[int(ordered[j]["frame"]) for j in (0,-1)]


def swap():
    f.verify()
    complete,=a.grid.LOCAL.glob("*/complete.json")
    out={}
    for k,indices in pairs():
        frames=[f.d.read(complete.parent/k/str(i)) for i in indices]
        zrgb=np.zeros((2,2))
        reasons=[]
        for depth in range(2):
            for rgb in range(2):
                r=f.v.register(frames[rgb][0],frames[depth][1])
                zrgb[depth,rgb]=r["yaw"]
                reasons.append(f.v.acceptance(r))
        out[k]=dict(indices=indices,yaw_deg=zrgb.tolist(),reasons=reasons,
                    rgb_delta=a.wrap(np.diff(zrgb,axis=1).ravel()).tolist(),
                    depth_delta=a.wrap(np.diff(zrgb,axis=0).ravel()).tolist())
    return out
