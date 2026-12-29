"""Offline only. Produce relative results from one complete, immutable B3.3 session."""
import csv
import json
import re
import sys
from collections import Counter
import numpy as np
import b3_grid_run as grid
from b3_capture_win import transform, require
from b33_freeze import d, v, verify, LOCK, OUT

AXES = ("dx_mm","dy_mm","dyaw_deg","xy_mm")
INPUTS = ("tcp_x_mm","tcp_y_mm","yaw_deg","cam_x_mm","cam_y_mm","cam_z_mm","elapsed_s")


def wrap(x):
    return (x+180)%360-180


def center(a,median=False):
    a=np.array(a,float)
    y=np.angle(np.mean(np.exp(1j*np.deg2rad(a[:,2]))),deg=True)
    if median:
        y+=np.median(wrap(a[:,2]-y))
    xy=(np.median if median else np.mean)(a[:,:2],axis=0)
    return np.r_[xy,wrap(y)]


def residual(p,ref):
    x,y,r=np.subtract(p,ref)
    return np.array([x,y,wrap(r),np.hypot(x,y)])


def stats(x):
    a=np.asarray(x,float)
    if not len(a):
        return None
    return dict(n=len(a),mean=a.mean(),sd=a.std(),min_signed=a.min(),max_signed=a.max(),
                **dict(zip(("P50","P95","P99","Max"),np.percentile(abs(a),[50,95,99,100]))),
                RMS=np.sqrt(np.mean(a*a)))


def distribution(a):
    return {k:stats([e[i] for e in a]) for i,k in enumerate(AXES)}


def regression(x,y,limit=False):
    x=np.asarray(x,float)
    y=np.asarray(y,float)
    if len(x)<2 or np.ptp(x)<1e-9:
        return None
    slope=float(np.polyfit(x,y,1)[0])
    return dict(slope=slope,pearson=float(np.corrcoef(x,y)[0,1]) if np.ptp(y)>1e-10 else None,
                below_003=abs(slope)<.03 if limit else None)


def trends(rows):
    return {u:{a:regression([r[u] for r in rows],[r[a] for r in rows],
                            u.endswith("_mm") and a.endswith("_mm")) for a in AXES} for u in INPUTS}


def rates(rows):
    n=len(rows)
    counts=Counter(r["status"] for r in rows)
    return dict(n=n,accepted=counts["ok"],rejected=counts["rejected"],failed=counts["failed"],
                rejection_rate=counts["rejected"]/n,failure_rate=counts["failed"]/n,
                unusable_rate=1-counts["ok"]/n)


def summarize(rows):
    require([(r["point"],r["frame"]) for r in rows]==[(k,i) for k,_ in grid.PLAN for i in range(10)],
            "Incomplete or unordered grid")
    main=[r for r in rows if r["point"].startswith("P")]
    valid=[r for r in main if r["status"]=="ok"]
    ref=center([r["pose"] for r in valid],True) if valid else None
    metrics=dict(scope="relative_consistency_only",all_frames=rates(rows),single=rates(main),
                 center_frames=rates([r for r in rows if r["point"].startswith("C")]),
                 within={},centers=[],reason_counts=dict(Counter(s for r in rows for s in r["reasons"])))
    for r in rows:
        if r["status"]=="ok" and ref is not None:
            r.update(zip(AXES,residual(r["pose"],ref)))
    public=[]
    for r in rows:
        public.append(dict(mode="single",**{k:x for k,x in r.items() if k not in ("pose","reasons")},
                           reasons="|".join(r["reasons"])))
    metrics["single"].update(errors=distribution(valid_errors(valid)),drift=trends(valid))
    within=[]
    baseline=None
    for mode in ("mean10","median10"):
        agg=[]
        for k,_ in grid.PLAN:
            group=[r for r in rows if r["point"]==k]
            poses=[r["pose"] for r in group if r["status"]=="ok"]
            if mode=="mean10" and k.startswith("P") and len(poses)>1:
                errors=[residual(p,center(poses)) for p in poses]
                metrics["within"][k]=distribution(errors)
                within.extend(errors)
            out=dict(mode=mode,point=k,frame="",status="ok" if len(poses)==10 else
                     ("failed" if any(r["status"]=="failed" for r in group) else "rejected"),
                     reasons="" if len(poses)==10 else "incomplete_10")
            out.update({u:np.mean([r[u] for r in group]) for u in INPUTS})
            public.append(out)
            if k.startswith("P"):
                agg.append(out)
            if len(poses)!=10:
                continue
            p=center(poses,mode=="median10")
            if ref is not None:
                out.update(zip(AXES,residual(p,ref)))
            if mode=="mean10" and k.startswith("C"):
                if k=="C0":
                    baseline=p
                metrics["centers"].append(dict(point=k,elapsed_s=out["elapsed_s"],
                    vs_C0=dict(zip(AXES,residual(p,baseline))) if baseline is not None else None))
        good=[r for r in agg if r["status"]=="ok"]
        metrics[mode]=dict(**rates(agg),errors=distribution(valid_errors(good)),drift=trends(good))
    metrics["pooled_within"]=distribution(within)
    metrics["center_time_slopes"]={a:regression([r["elapsed_s"] for r in metrics["centers"]],
        [r["vs_C0"][a] for r in metrics["centers"]]) if len(metrics["centers"])==3 else None for a in AXES}
    return metrics,public


def valid_errors(rows):
    return [[r[k] for k in AXES] for r in rows]


def fit(img,z):
    import cv2
    r=v.register(img,z)
    if r["diagnostic_pose"] is not None:
        outer,inner=[d.v1.project_loop(loop,r["diagnostic_pose"],d.K,d.D)
                     for loop in (d.CAD.outer_vertices_mm,*d.CAD.inner_loops_mm)]
        mask=np.zeros(z.shape,np.uint8)
        cv2.fillPoly(mask,[outer],1)
        cv2.fillPoly(mask,[inner],0)
        depth=v.segment_top_face_from_depth(z,d.K,d.CAD.height_mm,expected_area_mm2=d.CAD.solid_area_mm2,
              radius_mm=d.CAD.radius_max_mm,roi_pad_px=d.OPTIONS["roi_pad_px"],dist_coeffs=d.D,
              local_radius_mm=d.OPTIONS["local_radius_mm"])
        r.update(top_pixel_count=int(depth["top_pixel_count"]),solid_valid_px=int(np.sum((mask>0)&(z>0))),
                 hole_fraction=float(np.mean(z[mask>0]==0)) if mask.any() else None)
    return r


def yaw(t):
    return float(np.degrees(np.arctan2(t[1,0],t[0,0])))


def inputs(tcp,cam,t0,c0,elapsed):
    return dict(zip(INPUTS, [*(tcp-t0)[:2,3],yaw(tcp[:3,:3]@t0[:3,:3].T),*(cam-c0)[:3,3],elapsed]))


def process(folder):
    load=lambda p:json.loads(p.read_text())
    s=load(folder/"session.json")
    require(load(folder/"complete.json")==dict(session_id=folder.name,frames=280) and
            s["session_id"]==folder.name and s["calibration"]==d.INTR and s["setup"]==grid.SETUP and
            s["lock"]==d.v1.digest(LOCK) and s["plan"]==json.loads(json.dumps(grid.PLAN)),"Invalid manifest")
    rows=[]
    details=[]
    gaps=Counter()
    pairing=[]
    for k,delta in grid.PLAN:
        h=np.load(folder/k/"dwell.npy",allow_pickle=False)
        history=[]
        for a in h:
            grid.check(a,True)
            grid.append(history,a)
        for i in range(10):
            path=folder/k/str(i)
            m=load(path/"metadata.json")
            t=m["host_receive_s"]
            require((m["session_id"],m["point_id"],m["frame_id"])==(folder.name,k,i) and
                    m["depth_scale"]==s["depth_scale"] and m["robot"]==grid.paired(h,t) and
                    all(d.v1.digest(path/f)==m["sha256"][f] for f in ("color.png","depth.npy")),
                    "Frame mismatch")
            pairing.append(m["robot"]["nearest_ms"])
            if i:
                skipped=grid.continuous(prev,m)
                require(m.get("skipped_frames",skipped)==skipped,"Skip record mismatch")
                gaps.update(skipped)
            else:
                require(t-h[0][18]>=1,"Dwell too short")
            prev=m
            tcp=transform(m["robot"]["posx"])
            cam=transform(m["robot"]["flange"])@np.array(d.INTR["cam2end"])
            if not rows:
                t0,c0,start=tcp,cam,t
            x=inputs(tcp,cam,t0,c0,t-start)
            # Both the C0 observation and this observation have a bounded arrival error.
            diff=np.subtract(list(x.values())[:3],delta)
            require(np.hypot(*diff[:2])<=2*grid.STILL_MM+1e-6 and
                    abs(diff[2])<=2*grid.STILL_DEG+.001,"Feedback vs plan")
            r=fit(*d.read(path))
            reasons=v.acceptance(r)
            status="failed" if "regions" not in r else ("rejected" if reasons else "ok")
            if status=="failed":
                reasons=["registration_failure"]
            part=cam@r["pose"] if status=="ok" else None
            pose=[*part[:2,3],yaw(part)] if part is not None else None
            rows.append(dict(point=k,frame=i,status=status,reasons=reasons,pose=pose,**x,
                             gap=r.get("gap"),height_mm=r.get("height"),sd_mm=r.get("sd"),
                             valid_px=r.get("solid_valid_px"),hole_fraction=r.get("hole_fraction"),
                             top_px=r.get("top_pixel_count"),confidence_ok=r["confidence_ok"]))
            details.append(dict(T_base_cam=cam,T_cam_part=r["pose"],T_base_part=part,fit=r))
        print(k,flush=True)
    metrics,public=summarize(rows)
    metrics.update(git=s["git"],lock=s["lock"],setup=s["setup"],
                   skipped_in_bursts=dict(gaps),nearest_feedback_ms=stats(pairing))
    for row,detail in zip(rows,details):
        detail["result"]=row
    (folder/"derived.json").write_text(json.dumps(details,default=lambda a:a.tolist(),allow_nan=False))
    return metrics,public


def export(folder,metrics,rows):
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt
    import cv2
    with (folder/"b33_errors.csv").open("w",newline="",encoding="utf8") as f:
        writer=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        writer.writeheader()
        writer.writerows(rows)
    d.v1.save(folder/"b33_metrics.json",metrics)
    for name in ("distribution","drift"):
        fig,axes=plt.subplots(2,2,figsize=(10,6),layout="constrained")
        for ax,a,u in zip(axes.flat,AXES,("cam_x_mm","cam_y_mm","yaw_deg","elapsed_s")):
            for mode in ("single","mean10","median10"):
                g=[r for r in rows if r["mode"]==mode and a in r and r["point"].startswith("P")]
                if not g:
                    continue
                y=[r[a] for r in g]
                if name=="distribution":
                    ax.step(np.sort(y),np.arange(1,len(y)+1)/len(y),label=mode,where="post")
                    ax.set(xlabel=a,ylabel="ECDF")
                else:
                    x=[r[u] for r in g]
                    ax.scatter(x,y,s=10,alpha=.45,label=mode)
                    if np.ptp(x)>1e-9:
                        bounds=[min(x),max(x)]
                        ax.plot(bounds,np.polyval(np.polyfit(x,y,1),bounds),lw=1)
                    ax.set(xlabel=u,ylabel=a)
            ax.grid(alpha=.2)
        if axes[0,0].lines:
            axes[0,0].legend()
        fig.suptitle("B3.3   /   relative consistency only")
        fig.canvas.draw()
        require(cv2.imwrite(str(folder/(name+".png")),cv2.cvtColor(np.asarray(fig.canvas.buffer_rgba()),
                cv2.COLOR_RGBA2BGR)),"Plot error")
        plt.close(fig)


if __name__=="__main__":
    verify()
    require(len(sys.argv)==2 and re.fullmatch(r"\d{8}T\d{6}Z",sys.argv[1]),"Specify local session ID")
    metrics,rows=process(grid.LOCAL/sys.argv[1])
    verify()
    export(OUT,metrics,rows)
