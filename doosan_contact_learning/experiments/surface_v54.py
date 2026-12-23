"""V5.4 surface pilot. Vertical effective-mass dynamics on a prescribed horizontal traverse."""
import numpy as np
from math import pi, sin, cos, sqrt
from .scale_v54 import CFG, PROTOCOL, design, save, record_run
from contact_sim.mm_v54 import noise


def follow(cfg,c,feedback):
    s = cfg["S"]
    p = cfg["profiles"][c["profile"]]
    dt = cfg["dt_ms"]*.001
    sample = round(cfg["sampling_ms"]*.001/dt)
    delay = round(p["delay_ms"]*.001/dt)
    err = c["camera_mm"]*(-1)**c["block"]+c["mount_y"]+c["track_y"]
    k,contact_k = 1200.,3000.
    target = s["target_n"]
    radius = s["radius_mm"]*.001
    length = s["stroke_mm"]*.001
    wave = s["wave_mm"]*.001
    phase = (c["block"]//2)*pi/2
    omega = 2*pi/length
    # Start in free space. Ramp to the estimated surface before traversing.
    z0 = wave*sin(phase)+radius+.012
    z,v,bias,trim = z0,0.,0.,0.
    readings = noise(cfg,c)
    tr = np.zeros((round(3.6/dt)+1,10))
    measured = 0.
    for i,row in enumerate(tr):
        t = i*dt
        x = min(length,max(0.,t-1.2)*length/2.4)
        h = wave*sin(x*omega+phase)
        slope = wave*omega*cos(x*omega+phase)
        nz = 1/sqrt(1+slope*slope)
        compression = radius-(z-h)*nz
        normal_speed = (v-(length/2.4*slope if t>=1.2 else 0))*nz
        force = max(0.,contact_k*compression-12*normal_speed) if compression>0 else 0.
        row[:4] = t,x,z,force
        if i%sample==0:
            measured = tr[max(0,i-delay),3]+readings[i//sample,2]
            if i<20*sample:
                bias += measured/20
            if feedback and t>=.65:
                trim = max(-.01,min(.01,trim+.008*(measured-bias-target)*dt*sample))
        nominal = h+(radius-target/contact_k)/nz-target*nz/k+err*.001
        ref = z0+min(1.,max(0.,(t-.15)/.5))*(nominal-z0)+trim
        row[4:] = measured,trim,ref,v,h,nz
        if force>cfg["controller"]["max_n"]:
            break
        v += dt*(k*(ref-z)-26*v+force*nz)/s["mass_kg"]
        z += dt*v
    tr = tr[:i+1]
    if not np.isfinite(tr).all():
        raise ValueError("nonfinite")
    scan = tr[(tr[:,0]>=1.2)&(tr[:,0]<3.6)]
    error = scan[:,3]-target
    coverage = np.sum(abs(error)<=1)*dt/2.4
    peak = tr[:,3].max()
    return tr,dict(completed=bool(coverage>=.95 and peak<=cfg["controller"]["max_n"] and t>=3.6),
                   coverage=coverage,peak_n=peak,time_s=t,impulse_ns=tr[:-1,3].sum()*dt,
                   loss_s=(scan[:,3]==0).sum()*dt,rmse_n=np.mean(error**2)**.5 if len(error) else None,
                   height_error_mm=err)


def run():
    with record_run("surface_v54",CFG) as rec:
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        rows = []
        for c in design(rec.parameters):
            if c["task"]!="S":
                continue
            for method in ("vision","force"):
                tr,r = follow(rec.parameters,c,method=="force")
                np.savez_compressed(rec.path/(c["parent"]+"_"+method+".npz"),trace=tr)
                rows.append(dict(**c,method=method,**r))
        save(rec.path/"episodes.csv",rows)
        rec.summary.update(episodes=len(rows),completed=sum(x["completed"] for x in rows))
    print(rec.path)


if __name__=="__main__":
    run()
