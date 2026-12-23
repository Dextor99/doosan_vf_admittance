"""Independent archive checks for the fixed-axis translation experiments."""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np

from . import branch, episode, translation_v53 as b
from .check_v53 import read, verify
from .records import ROOT

LIGHT = ROOT/"outputs/translation_light/20261223T024352_647060Z_e6203eeb4515"


def check(root,large=False):
    verify(root,"translation_large" if large else "translation_light")
    plan = json.loads((root/"plan.json").read_bytes())
    if plan!=b.fixtures(large):
        raise ValueError("plan changed")
    gains = json.loads((root/"gains.json").read_bytes())
    eps,ds = read(root/"episodes.csv"),read(root/"decisions.csv")
    expected = {(f["group_id"],m) for f in plan for m in b.METHODS}
    if len(eps)!=len(expected) or {(e["group"],e["method"]) for e in eps}!=expected:
        raise ValueError("missing or repeated start")
    template = next(episode.cases(json.loads(episode.CONFIG.read_bytes())))
    seen = 0
    for f in plan:
        group = f["group_id"]
        prefix = np.load(root/group/"trace.npy")[:branch.START+1]
        first = json.loads((root/group/"visible.json").read_bytes())
        for e in (r for r in eps if r["group"]==group):
            name = e["episode"]
            rows = [r for r in ds if r["episode"]==name]
            seen += len(rows)
            views = json.loads((root/(name+".json")).read_bytes())
            raw = np.load(root/(name+".npy")).reshape(-1,branch.STEPS+1,len(branch.COLUMNS))
            if (len(raw)!=int(e["executed"]) or len(raw)!=sum(r["executed"]=="True" for r in rows)
                    or any(r["exit"] for r in rows[:-1]) or (rows and rows[-1]["exit"]!=e["exit"])
                    or (views and views[0]!=first)):
                raise ValueError("prefix, execution or termination mismatch")
            ctl = b.Controller(e["method"],f["bore_radius_m"]-f["peg_radius_m"],template.context,gains)
            prev = prefix[-2,4:7]
            for i,(r,view) in enumerate(zip(rows,views,strict=True)):
                cmd,reason = ctl.decide(view)
                if (int(r["step"])!=branch.START+i*branch.STEPS or int(r["index"])!=i
                        or r["choice"]!=(cmd.action_id if cmd else "")):
                    raise ValueError("replay mismatch")
                if r["executed"]!="True":
                    if r["exit"]!=("decision_timeout" if float(r["compute_ms"])>=50 else reason):
                        raise ValueError("unaccounted stop")
                    continue
                delta = np.array([float(r[k]) for k in ("dx","dy","dz")])
                if float(r["compute_ms"])>=50 or max(abs(delta))>b.STEP+1e-12:
                    raise ValueError("budget exceeded")
                np.testing.assert_allclose(delta,cmd.delta[:3],atol=1e-12,rtol=0)
                direction = branch.FRAME.vector_to_world(delta)
                if not large and i==0 and e["method"]=="vision" and f["stratum"]!="axis":
                    if direction[:2]@np.array(f["initial"][:2])>=0:
                        raise ValueError("wrong centering sign")
                staircase = np.minimum(np.arange(401)//80+1,5)[:,None]/5
                np.testing.assert_allclose(raw[i,:,7:10],prev+staircase*direction,atol=1e-12,rtol=0)
                prev = prev+direction
            xyz,pen,w = prefix[:,1:4],prefix[:,7],prefix[:,8:]
            if len(raw):
                trace = np.vstack([*raw[:,:-1],raw[-1,-1:]])
                np.testing.assert_array_equal(trace[:,0],np.arange(branch.START,branch.START+len(trace)))
                xyz = np.vstack((xyz[:-1],trace[:,4:7]))
                pen = np.r_[pen[:-1],trace[:,3]]
                w = np.vstack((w[:-1],trace[:,10:]))
            score = episode.endpoints.peg(xyz,pen,f,template.endpoint,branch.DT)
            for k in ("final_depth_m","final_hold_s","ph","current"):
                np.testing.assert_allclose(score[k],float(e[k]),rtol=0,atol=1e-12)
            for k,v in b.loads(w)._asdict().items():
                np.testing.assert_allclose(v,float(e[k]),rtol=0,atol=1e-12)
            if (e["qualified"]=="True")!=(score["completed"] and e["exit"]=="completed"):
                raise ValueError("incorrect qualification")
    if seen!=len(ds):
        raise ValueError("orphan decision")
    print(root.name,len(eps),"starts",seen,"decisions")
    for m in b.METHODS:
        rows = [e for e in eps if e["method"]==m]
        print(m,dict(Counter(e["exit"] for e in rows)))
    if not large:
        admitted = [m for m in ("vision","recover") if all(e["qualified"]=="True" for e in eps if e["method"]==m)]
        if not admitted:
            raise ValueError("light milestone unmet")
    return eps


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--light",type=Path,default=LIGHT)
    parser.add_argument("--large",type=Path)
    args = parser.parse_args()
    check(args.light)
    if args.large:
        check(args.large,True)
