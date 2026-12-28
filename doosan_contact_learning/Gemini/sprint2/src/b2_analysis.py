"""Offline B2 metrics. Times in seconds, distances in mm, forces in base axes."""
import json
from pathlib import Path
import numpy as np


def series(t):
    t=np.asarray(t,float)
    if t.ndim!=1 or len(t)<3 or not np.isfinite(t).all() or np.min(np.diff(t))<=0:
        raise ValueError("invalid time sequence")
    return t


def timing(t):
    dt=np.diff(series(t))*1000
    return dict(zip(("p50","p95","p99","max"),np.percentile(dt,[50,95,99,100]).tolist()),
                over_25_fraction=float(np.mean(dt>25+1e-9)))


def delay(t,command,rx,actual,max_ms=500):
    """Normalized positive-lag correlation and signed 50% crossing latency.
    Unique native packet times only. No use of repeated polling timestamps.
    """
    t,rx=series(t),series(rx)
    x,y=np.asarray(command,float),np.asarray(actual,float)
    if (x.shape!=t.shape or y.shape!=rx.shape or not np.isfinite(x).all()
            or not np.isfinite(y).all() or min(np.ptp(x),np.ptp(y))<1):
        raise ValueError("insufficient excitation")
    grid=np.arange(max(t[0],rx[0]),min(t[-1],rx[-1]-max_ms*.001),.005)
    if len(grid)<200:
        raise ValueError("short record")
    u=np.interp(grid,t,x)
    u-=u.mean()
    def score(ms):
        v=np.interp(grid+ms*.001,rx,y)
        v-=v.mean()
        denom=np.linalg.norm(u)*np.linalg.norm(v)
        return float(u@v/denom) if denom>0 else -1.
    lag=max(range(max_ms+1),key=score)
    # Positive-going half amplitude crossings of the smooth steps.
    def crossings(a,b):
        level=(b.max()+b[0])/2
        k=np.where((b[:-1]<level)&(b[1:]>=level))[0]
        return a[k]+(level-b[k])*(a[k+1]-a[k])/(b[k+1]-b[k])
    edges=[]
    for tc in crossings(t,x):
        candidates=crossings(rx,y)-tc
        valid=candidates[(candidates>=-.02)&(candidates<=max_ms*.001)]
        if len(valid):
            edges.append(valid[0]*1000)
    edge=float(np.median(edges)) if edges else None
    return dict(correlation_ms=lag,d_steps=lag/20,correlation=score(lag),
                half_step_ms=edge,half_step_steps=None if edge is None else edge/20,
                boundary=lag in (0,max_ms),feedback_dt_ms=timing(rx))


def air(rows):
    # command time, xyz command, callback time, xyz actual
    a=np.asarray(rows,float)
    if a.ndim!=2 or a.shape[1]!=8 or not np.isfinite(a).all() or np.any(np.diff(a[:,4])<0):
        raise ValueError("bad air stream")
    unique=np.r_[True,np.diff(a[:,4])>0]
    return dict(dt_ms=timing(a[:,0]),**{name:delay(a[:,0],a[:,1+i],a[unique,4],a[unique,5+i])
                                        for name,i in (("X",0),("Z",2))})


def touch(samples,hold_start,hold_end):
    a=np.asarray(samples,float)
    if a.ndim!=2 or a.shape[1]!=7 or not np.isfinite(a).all():
        raise ValueError("bad wrench stream")
    t=series(a[:,0])
    if max(np.diff(t))>.040 or hold_end-hold_start<.999999:
        raise ValueError("bad hold span")
    hold=a[(t>=hold_start)&(t<=hold_end),:]
    if len(hold)<50 or hold[-1,0]-hold[0,0]<.92:
        raise ValueError("incomplete steady load")
    z=hold[:,3]
    if not np.any((a[:,3]>=2)&(t<=hold_start)):
        raise ValueError("missing trigger")
    active=a[(t>=t[np.where(a[:,3]>=2)[0][0]])&(t<=hold_end),3]
    # Count alternating excursions beyond the +/-0.25 N deadband.
    signs=np.sign((z-3.5)[abs(z-3.5)>.25])
    residual=hold[:,1:]-hold[:,1:].mean(0)
    avg=np.lib.stride_tricks.sliding_window_view(residual,50,axis=0).mean(-1)
    return dict(peak_N=float(a[:,3].max()),peak_norm_N=float(np.linalg.norm(a[:,1:4],axis=1).max()),
                steady_mean_N=float(z.mean()),steady_ptp_N=float(np.ptp(z)),
                bounce=bool(np.min(active)<1.),oscillation=bool(np.count_nonzero(np.diff(signs))>=4),
                windows_50=len(avg),demeaned_p995_50=[float(np.percentile(np.linalg.norm(v,axis=1),99.5))
                                                      for v in (avg[:,:3],avg[:,3:])])


def export(path,*,air_rows=None,trials=None,base_wrench=None):
    """Recompute only numeric aggregate fields, never copy metadata or filenames."""
    if (air_rows is None)==(trials is None):
        raise ValueError("one separately approved stage only")
    if trials is not None and len(trials)!=3:
        raise ValueError("three touches required")
    result={"air":air(air_rows)} if air_rows is not None else {"touch":[touch(*r) for r in trials]}
    if base_wrench is not None:
        w = np.asarray(base_wrench, float)
        if air_rows is None or w.shape != (len(air_rows), 6) or not np.isfinite(w).all():
            raise ValueError("invalid air force log")
        result["air"]["force_peak_N"] = float(np.linalg.norm(w[:, :3], axis=1).max())
        result["air"]["torque_peak_Nm"] = float(np.linalg.norm(w[:, 3:], axis=1).max())
    with Path(path).open("x",encoding="utf8") as f:
        f.write(json.dumps(result,allow_nan=False,indent=2)+"\n")
    return result
