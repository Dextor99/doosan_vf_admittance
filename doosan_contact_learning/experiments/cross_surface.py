"""Transverse observability test. Normal reaction varies with slope on a concave guide."""
import numpy as np
from .cross_v54 import CFG,PROTOCOL,record_run,save,noise


def choose(method,history,second):
    if method=="vision":
        return 0
    if method=="revisit":
        return 0 if second is None or abs(second)<=2 else 4*int(np.sign(second))
    y = history[-1] if method=="current" else np.mean(history[-4:])
    return 0 if abs(y)<.45 else 4*int(np.sign(y))


def surface(cfg,c,kind,method):
    # Approach and sample at 1.2 s, then retract. New view arrives before re-contact.
    s = cfg["S"]
    transverse = c["lateral_mm"]
    radius = 20 if kind=="guide" else np.inf
    measured = noise(cfg,c)
    rng = np.random.default_rng([cfg["seed"],c["block"],c["camera_mm"],52])
    second = None if c["block"]%4==3 else -transverse+(-1)**(c["block"]//2)+rng.normal(0,1)
    # At the entrance the longitudinal tangent is horizontal.
    dt = .001
    z,v,trim = .024,0.,0.
    tr = np.zeros((2200,9))
    fy = []
    dy = 0
    for i,row in enumerate(tr):
        if i==1440:
            dy = choose(method,np.array(fy[220:238])-baseline_y,second)
        y = transverse+dy*np.clip((i-1440)/200,0,1)
        slope = y/radius
        nz = 1/np.sqrt(1+slope*slope)
        penetration = .01-(z-y*y/(2*radius)*.001)*nz
        f = max(0.,3000*penetration-12*v*nz) if penetration>0 else 0.
        row[:5] = i,y,z,-f*slope*nz,f*nz
        if i%5==0 and i>=10:
            fy.append(tr[i-10,3]+measured[(i-10)//5,1])
            if len(fy)==20:
                baseline_y = np.mean(fy)
                baseline_z = measured[:20,2].mean()
            if 650<=i<1200 or i>=1900:
                fz = tr[i-10,4]+measured[(i-10)//5,2]-baseline_z
                trim = np.clip(trim+.00004*(fz-3),-.01,.01)
        ramp = np.interp(i,[0,150,650,1200,1400,1640,1900],[0,0,1,1,0,0,1])
        ref = .024+ramp*(.0065+trim-.024)
        row[5:] = ref,trim,v,fy[-1] if fy else 0
        if f>cfg["controller"]["max_n"]:
            raise ValueError("unexpected approach load")
        v += dt*(1200*(ref-z)-26*v+f*nz)/s["mass_kg"]
        z += dt*v
    # Traverse sinusoidal track continuously from the new approach state.
    nominal_y = transverse+dy
    slope_y = nominal_y/radius
    phase = (c["block"]//2)*np.pi/2
    x = np.linspace(0,100,2001)
    height = 3*np.sin(2*np.pi*x/100+phase)
    arc = np.r_[0,np.cumsum(np.hypot(np.diff(x),np.diff(height)))]
    points = np.linspace(0,100,2501)
    h = np.interp(points,arc,height-height[0])*.001
    sx = np.interp(points,arc,3*2*np.pi/100*np.cos(2*np.pi*x/100+phase))
    scan = np.zeros((2500,8))
    for j,row in enumerate(scan):
        nz = 1/np.sqrt(1+sx[j]**2+slope_y**2)
        d = .01-(z-h[j]-nominal_y**2/(2*radius)*.001)*nz
        speed = (v-(h[j+1]-h[j])/dt)*nz
        f = max(0.,3000*d-12*speed) if d>0 else 0.
        row[:4] = points[j],z,f,f*nz
        if j%5==0:
            fz = (scan[j-10,3] if j>=10 else tr[j-10,4])+measured[(2190+j)//5,2]-baseline_z
            trim = np.clip(trim+.00004*(fz-3),-.01,.01)
        ref = h[j]+.0065+trim
        row[4:] = ref,v,trim,nominal_y
        if f>cfg["controller"]["max_n"]:
            scan = scan[:j+1]
            break
        v += dt*(1200*(ref-z)-26*v+f*nz)/s["mass_kg"]
        z += dt*v
    qualified = (abs(scan[:,2]-3)<=1)&(abs(nominal_y)<=2)
    peak = max(np.linalg.norm(tr[:,3:5],axis=1).max(),scan[:,2].max())
    result = dict(method=method,lateral_mm=transverse,dy_mm=dy,residual_mm=nominal_y,
                  second_mm=second,sample_ms=1360,arrival_ms=1420,decision_ms=1440,
                  fy_n=fy[237]-baseline_y,coverage=qualified.sum()/2500,
                  completed=bool(qualified.sum()>=2375 and peak<=12 and len(scan)==2500),
                  peak_n=peak,time_s=(2200+len(scan))*.001,
                  impulse_ns=(np.linalg.norm(tr[:,3:5],axis=1).sum()+scan[:,2].sum())*.001)
    return tr,scan,result


def run():
    with record_run("cross_surface",CFG) as rec:
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        rows = []
        for mm in rec.parameters["camera_mm"]:
            for b in range(8):
                case = dict(camera_mm=mm,block=b,profile="base",lateral_mm=mm*(-1)**b)
                for kind in ("uniform","guide"):
                    for method in ("vision","current","filtered","revisit"):
                        t,scan,r = surface(rec.parameters,case,kind,method)
                        key = f"{kind}_{mm}_{b}"
                        np.savez_compressed(rec.path/f"{key}_{method}.npz",trace=t,scan=scan)
                        rows.append(dict(parent=key,kind=kind,camera_mm=mm,block=b,**r))
        save(rec.path/"surface.csv",rows)
        rec.summary.update(rows=len(rows))
    print(rec.path)


if __name__=="__main__":
    run()
