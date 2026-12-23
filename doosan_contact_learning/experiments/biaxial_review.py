"""Audit D1 from the sealed predictions and full-rate trajectories."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import numpy as np

from .biaxial_v53 import PLAN,DIGEST,commands
from .biaxial_plan import CONFIG,settings,design,predict
from .check_v53 import verify,read
from .identify import checked
from .records import ROOT,record_run
from .peg_dual import save
from .free_advance_v53 import loads
from policy.envelope import Bounds
from contact_sim.biaxial import model_for
from tasks.biaxial_geometry import H,direction,measure
from tasks.pitch_geometry import score

SOURCE = ROOT/"outputs/biaxial_v53/20261223T030326_706643Z_b2f372c17d22"


def audit(path):
    checked(PLAN/"manifest.json",DIGEST)
    verify(PLAN,"biaxial_plan")
    if path==SOURCE:
        checked(path/"manifest.json","17d14eec19cae63a35520e8bf67e46847e9fe601e979a88cd11c45eb58896647")
    verify(path,"biaxial_v53")
    cfg = json.loads(CONFIG.read_bytes())
    cases = design()
    if (json.loads((path/"plan.json").read_bytes())!=cases or
            any((path/name).read_bytes()!=(PLAN/name).read_bytes() for name in ("protocol.md","config.json"))
            or json.loads((path/"config.json").read_bytes())!=cfg):
        raise ValueError("incompatible trial")
    endpoint = json.loads(checked(ROOT/"configs/endpoints.json",cfg["endpoint_sha256"]).read_bytes())["peg"]
    limits = Bounds(**json.loads((path/"limits.json").read_bytes()))
    forecasts = read(PLAN/"predictions.csv")
    eps = read(path/"episodes.csv")
    decisions = defaultdict(list)
    for d in read(path/"decisions.csv"):
        decisions[d["episode"]].append(d)
    if len(eps)!=92 or len(decisions)!=92 or len(forecasts)!=184:
        raise ValueError("incomplete pairs")
    results = []
    for c in cases:
        i = c["group"]
        model,f,xml = model_for(settings(cfg,c),c["variant"])
        name = f'{c["variant"]}_{c["gap_mm"]}_{c["friction"]}.xml'
        if xml!=(path/name).read_text():
            raise ValueError("plant changed")
        dt = model.opt.timestep
        stride = round(.02/dt)
        for active,method in enumerate(("lock","active")):
            eid = f"d{i:02d}_{method}"
            e = eps[2*i+active]
            p = forecasts[4*i+2+active]
            if e["episode"]!=eid or p!={k:str(v) for k,v in predict(c,f,active,5.1).items()}:
                raise ValueError("pair or prediction mismatch")
            with np.load(path/(eid+".npz")) as data:
                raw = data["trace"]
                depth,valid,gap,span = measure(raw[:,:5],raw[:,-1],f,endpoint)
                np.testing.assert_allclose(gap,data["gap"],rtol=0,atol=1e-14)
            initial = np.radians([c["rx_deg"],c["ry_deg"]])
            ref = np.r_[c["x_mm"]*.001,c["y_mm"]*.001,.00545,initial]
            np.testing.assert_array_equal(raw[0,:10],np.r_[ref[:3]+H*direction(initial),initial,np.zeros(5)])
            left = c["budget_mm"]*.001
            insert = late = False
            k = 0
            for j,d in enumerate(decisions[eid]):
                q = raw[max(0,k-2*stride),:5]
                obs = q[:3]-H*direction(q[3:])
                ctrl,target,insert,phase,remaining = commands(ref,obs,initial,active,left,j,insert)
                if int(d["index"])!=j or phase!=d["phase"] or late:
                    raise ValueError("invalid decision sequence")
                late = float(d["compute_ms"])>=cfg["budget_ms"]
                if d["executed"]!=str(not late):
                    raise ValueError("deadline mismatch")
                if late:
                    continue
                np.testing.assert_allclose(obs[:2],[float(d["tip_x_m"]),float(d["tip_y_m"])],atol=1e-14,rtol=0)
                np.testing.assert_array_equal(raw[k:k+5*stride,10:15],np.repeat(ctrl,stride,axis=0))
                k += 5*stride
                left,ref = remaining,target
            peak = loads(raw[:,15:21]*[1,-1,-1,1,-1,-1])
            outcome = score(depth,valid,dt,endpoint)
            reason = "decision_timeout" if late else "overload" if min(peak.margins(limits).values())<0 else outcome["terminal"] or "timeout"
            if k!=len(raw)-1 or e["exit"]!=reason or (e["qualified"]=="True")!=(reason=="completed"):
                raise ValueError("exit mismatch")
            touch = np.linalg.norm(raw[:-1,15:18],axis=1)>0
            for key,value in dict(time_s=k*dt,contact_s=touch.sum()*dt,overlap_mm=span[-1]*1000,
                                  used_mm=c["budget_mm"]-1000*left,hold_s=outcome["hold_s"],**peak._asdict()).items():
                np.testing.assert_allclose(float(e[key]),value,rtol=0,atol=1e-12)
            # Secondary analysis at first common progress, before final dwell.
            reach = np.flatnonzero((depth>=endpoint["target_m"])&valid)
            progress = {}
            if len(reach):
                before = loads(raw[:reach[0]+1,15:21]*[1,-1,-1,1,-1,-1])
                progress = {"reach_"+k:v for k,v in before._asdict().items()}
                progress.update(reach_overlap_mm=span[reach[0]]*1000,reach_s=reach[0]*dt)
            results.append(dict(**e,**progress,predicted=p["contact"],excess_um=p["excess_um"],sensitive=p["sensitive"],
                                match=(p["contact"]=="True")==bool(touch.any()),
                                travel_error_mm=float(e["used_mm"])-float(p["travel_mm"])))
    return results


def run(path):
    with record_run("biaxial_review",CONFIG) as rec:
        rows = audit(path)
        save(rec.path/"comparison.csv",rows)
        pairs = []
        for l,a in zip(rows[::2],rows[1::2]):
            pairs.append(dict(group=l["group"],kind=l["kind"],budget_mm=l["budget_mm"],variant=l["variant"],
                              lock_s=l["contact_s"],active_s=a["contact_s"],
                              delta_time_s=float(a["time_s"])-float(l["time_s"]),
                              delta_bending_nm=float(a["bending_max_nm"])-float(l["bending_max_nm"])))
        save(rec.path/"pairs.csv",pairs)
        rec.summary.update(source=str(path),matches=sum(r["match"] for r in rows),
                           sensitive=sum(r["sensitive"]=="True" for r in rows),
                           replays=sum(int(r["replays"]) for r in rows),
                           travel_misses=sum(abs(r["travel_error_mm"])>1e-9 for r in rows))
        print(rec.summary)
    return rec.path


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--source",type=Path,default=SOURCE)
    print(run(parser.parse_args().source.resolve()))
