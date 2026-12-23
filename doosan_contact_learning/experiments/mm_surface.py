"""Parameterise a sinusoidal path by arc length. Independent lateral and height perturbations."""
from math import sqrt
import numpy as np
from .mm_paired import CFG, PROTOCOL, record_run, save
from contact_sim.mm_v54 import noise

METHODS = ("vision","current","filtered","recover")


def design(cfg):
    for profile in cfg["profiles"]:
        for camera in cfg["camera_mm"]:
            for axis in ("height","lateral"):
                for b in range(8):
                    signed = (-1)**b*camera
                    yield dict(parent=f"S_{axis}_{profile}_{camera}_{b}",task="S",profile=profile,
                               camera_mm=camera,block=b,axis=axis,height_mm=signed if axis=="height" else 0,
                               lateral_mm=signed if axis=="lateral" else 0)


def follow(cfg,c,method):
    spec = cfg["S"]
    dt = cfg["dt_ms"]*.001
    sampling = round(cfg["sampling_ms"]/cfg["dt_ms"])
    delay = round(cfg["profiles"][c["profile"]]["delay_ms"]/cfg["dt_ms"])
    k,contact_k,mass = 1200.,3000.,spec["mass_kg"]
    length,radius,target = spec["stroke_mm"],spec["radius_mm"],spec["target_n"]
    # Integrate a true sinusoid once. Only the translated vision path reaches the servo.
    x = np.linspace(0,length,2001)
    phase = (c["block"]//2)*np.pi/2
    angle = 2*np.pi*x/length+phase
    h = spec["wave_mm"]*np.sin(angle)
    arc = np.r_[0,np.cumsum(np.hypot(np.diff(x),np.diff(h)))]
    count = round(length/(40*dt))
    s = np.linspace(0,length,count+1)
    height = np.interp(s,arc,h)*.001
    nz = np.interp(s,arc,1/np.sqrt(1+(spec["wave_mm"]*2*np.pi/length*np.cos(angle))**2))
    estimate = height+c["height_mm"]*.001
    nominal = estimate+(radius*.001-target/contact_k)/nz-target*nz/k
    z = initial = estimate[0]+radius*.001+.014
    v,trim,measured = 0.,0.,0.
    readings = noise(cfg,c)
    tr = np.zeros((round(5.2/dt)+1,12))
    valid = np.zeros(count,dtype=bool)
    forward = None
    previous = 0
    history = []
    back = None
    previous_h = height[0]
    for i,row in enumerate(tr):
        t = i*dt
        distance = max(0.,t-1.2)*40
        if back is not None:
            distance = length-max(0.,t-back)*40
        j = min(count,max(0,round(distance/(40*dt))))
        penetration = radius*.001-(z-height[j])*nz[j]
        speed = (v-(height[j]-previous_h)/dt)*nz[j]
        previous_h = height[j]
        f = max(0.,contact_k*penetration-12*speed) if penetration>0 else 0.
        if i%sampling==0 and i>=delay:
            measured = tr[i-delay,3]+readings[(i-delay)//sampling,2]
            history.append(measured)
            if len(history)==20:
                bias = np.mean(history)
            if method!="vision" and t>=.65:
                observed = measured if method=="current" else np.mean(history[-4:])
                trim = np.clip(trim+.008*(observed-bias-target)*dt*sampling,-.01,.01)
        ref = initial+np.clip((t-.15)/.5,0,1)*(nominal[j]-initial)+trim
        row[:] = t,distance,z,f,measured,ref,v,height[j],nz[j],trim,c["lateral_mm"],back is not None
        if f>cfg["controller"]["max_n"]:
            break
        if t>=1.2 and abs(f-target)<=1 and abs(c["lateral_mm"])<=spec["lateral_mm"]:
            valid[min(previous,j):max(previous,j)] = True
        previous = j
        if j==count and back is None:
            forward = valid.mean()
            # Fixed sweep for all starts. Hidden coverage must never decide continuation.
            if method=="recover":
                back = t
            else:
                break
        v += dt*(k*(ref-z)-26*v+f*nz[j])/mass
        z += dt*v
    tr = tr[:i+1]
    peak = tr[:,3].max()
    scan = tr[tr[:,0]>=1.2,3]
    ok = valid.mean()>=.95 and peak<=cfg["controller"]["max_n"] and forward is not None
    return tr,dict(method=method,completed=bool(ok),coverage=valid.mean(),peak_n=peak,
        time_s=t,impulse_ns=tr[:-1,3].sum()*dt,loss_s=(scan==0).sum()*dt,
        reason="load" if peak>cfg["controller"]["max_n"] else "ok" if ok else "coverage",
        rmse_n=np.mean((scan-target)**2)**.5 if len(scan) else None,backtrack=back is not None,forward=forward)


def run():
    with record_run("mm_surface",CFG) as rec:
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        rows = []
        for c in design(rec.parameters):
            for m in METHODS:
                t,r = follow(rec.parameters,c,m)
                np.savez_compressed(rec.path/(c["parent"]+"_"+m+".npz"),trace=t)
                rows.append(dict(**c,**r))
        save(rec.path/"episodes.csv",rows)
        rec.summary.update(episodes=len(rows),completed=sum(r["completed"] for r in rows))
    print(rec.path)


if __name__=="__main__":
    run()
