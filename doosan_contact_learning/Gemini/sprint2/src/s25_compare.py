"""Statistics from B3.3's frozen reduction and paired sensitivity checks."""
import csv
import json
import numpy as np
from s25_yaw_ablation import OUT, a, f, jobs, load


def slope(drift):
    slopes=[abs(drift[u][y]["slope"]) for u in ("tcp_x_mm","tcp_y_mm","cam_x_mm","cam_y_mm")
            for y in ("dx_mm","dy_mm","xy_mm") if drift[u][y]]
    return max(slopes,default=None)


def group_stats(rows,ref,median,minimum,keys):
    agg=[]
    for k in keys:
        group=[r for r in rows if r["point"]==k]
        poses=[r["pose"] for r in group if r["status"]=="ok"]
        if len(poses)>=minimum:
            p=a.center(poses,median)
            agg.append(dict(point=k,**dict(zip(a.AXES,a.residual(p,ref))),
                            **{u:np.mean([r[u] for r in group]) for u in a.INPUTS}))
    return dict(accepted=len(agg),errors=a.distribution(a.valid_errors(agg)),
                points=[r["point"] for r in agg],max_slope=slope(a.trends(agg)))


def switches(rows,keys):
    spans={}
    for k in keys:
        ys=[r["pose"][2] for r in rows if r["point"]==k and r["status"]=="ok"]
        if len(ys)>1:
            spans[k]=float(np.ptp(a.wrap(np.array(ys)-ys[0])))
    return dict(spans=spans,median=float(np.median(list(spans.values()))),
                maximum=max(spans.values()),switches=sum(x>1 for x in spans.values()))


def compare():
    tasks=list(jobs())
    raw=[json.loads(line) for line in (OUT/"replay.tmp").read_text().splitlines()]
    assert len(raw)==len(tasks)==302
    with (f.OUT/"b33_errors.csv").open(encoding="utf8") as file:
        base=[r for r in csv.DictReader(file) if r["mode"]=="single"]
    assert len(base)==280
    old=load(f.OUT/"replay22.json")
    keys=[k for k,_ in a.grid.PLAN if k.startswith("P")]
    common=[i for i,group in enumerate(raw[22:]) if all(not x["reasons"] for x in group)]
    strict=[k for k in keys if sum(x["point"]==k and x["status"]=="ok" for x in base)==10]
    assert len(strict)==17
    results={}
    for v in range(4):
        history={}
        for (k,_,_),group in zip(tasks[:22],raw[:22]):
            item=group[v].copy()
            delta=a.residual(item.pop("pose"),group[0]["pose"])
            assert old[k]["failed"]==group[0]["reasons"]
            item.update(vs_frozen_xy=delta[3],vs_frozen_yaw=delta[2],
                        gross_accepted=bool(not item["reasons"] and
                                            (delta[3]>3 or abs(delta[2])>5)))
            history[k]=item
        rows=[]
        for (k,i,_),group,b in zip(tasks[22:],raw[22:],base):
            assert (k,i)==(b["point"],int(b["frame"]))
            x=group[v]
            rows.append(dict(point=k,frame=i,status="rejected" if x["reasons"] else "ok",
                             pose=x["pose"],reasons=x["reasons"],**{u:float(b[u]) for u in a.INPUTS}))
        m,_=a.summarize(rows)
        valid=[r for r in rows if r["point"] in keys and r["status"]=="ok"]
        ref=a.center([r["pose"] for r in valid],True)
        for mode in ("single","mean10","median10"):
            m[mode]["max_slope"]=slope(m[mode]["drift"])
        for mode in ("mean10","median10"):
            m[mode+"_n7"]=group_stats(rows,ref,mode=="median10",7,keys)
            m[mode+"_fixed17"]=group_stats(rows,ref,mode=="median10",10,strict)
        m["within_yaw"]=switches(rows,keys)
        both=[rows[i] for i in common if rows[i]["point"] in keys]
        paired_ref=a.center([r["pose"] for r in both],True)
        m["common"]=dict(**switches(both,keys),errors=a.distribution(
            [a.residual(r["pose"],paired_ref) for r in both]))
        m["center_sensitivity"]={}
        centers=[]
        for k in ("C0","C1","C2"):
            pp=[r["pose"] for r in rows if r["point"]==k and r["status"]=="ok"]
            centers.append(a.center(pp) if pp else None)
            m["center_sensitivity"][k]=len(pp)
        if centers[0] is not None and centers[2] is not None:
            m["center_sensitivity"]["delta"]=dict(zip(a.AXES,a.residual(centers[2],centers[0])))
        m["history"]=history
        m["frames"]=[]
        for row,group,b in zip(rows,raw[22:],base):
            if not v:
                assert row["status"]==b["status"]
                if row["status"]=="ok":
                    np.testing.assert_allclose([row[x] for x in a.AXES],[float(b[x]) for x in a.AXES],
                                               atol=1e-9,rtol=0)
            x=group[v].copy()
            delta=a.residual(x.pop("pose"),ref)
            x.update(point=row["point"],frame=row["frame"],accepted=not row["reasons"],
                     diagnostic_xy=delta[3],diagnostic_yaw=delta[2])
            m["frames"].append(x)
        m["secondary_count"]=sum(x["local"]["secondary"] for x in m["frames"])
        results[f"C{v}"]=m
    return results
