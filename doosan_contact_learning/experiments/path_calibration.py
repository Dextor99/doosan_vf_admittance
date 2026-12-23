"""D1 system identification sanity check and field resolution inventory."""
import csv
import numpy as np
from contact_sim.pitch import inertia
from .path_v53 import CFG
from .biaxial_review import SOURCE
from .check_v53 import verify,read
from .records import ROOT,record_run
from .peg_dual import save


def identify(raw,mass,cols,dt=.00025):
    # Euler step with explicit position-servo damping, zero gravity.
    q,v,u = (raw[:,np.asarray(cols)+offset] for offset in (0,5,10))
    X = np.column_stack(((u-q)[:-1].ravel(),-v[:-1].ravel()))
    y = mass*np.diff(v,axis=0).ravel()/dt
    if np.linalg.matrix_rank(X)!=2:
        raise ValueError("unexcited axis")
    return np.linalg.lstsq(X,y,rcond=None)[0]


def field_check(rows):
    """Independent observations only. Time units SI, positions in metres."""
    out = []
    for r in rows:
        def f(k):
            v = float(r[k])
            if not np.isfinite(v):
                raise ValueError("missing measurement")
            return v
        t = [f(k) for k in ("sample","arrival","adoption","decision","effect")]
        err = f("position_error")+2*f("arm")*np.sin(abs(f("angle_error_rad"))/2)+f("execution_error")
        if min(f(k) for k in ("position_error","arm","execution_error"))<0 or abs(f("angle_error_rad"))>np.pi:
            raise ValueError("invalid measurement bounds")
        out.append(dict(block=r["block"],causal=t==sorted(t),lag_s=t[3]-t[0],
                        total_m=err,resolve_40=err<15.46e-6,resolve_80=err<24.54e-6))
    return out


def run():
    verify(SOURCE,"biaxial_v53")
    with record_run("path_calibration",CFG) as rec:
        mass = rec.parameters["mass_kg"]
        def trace(name):
            with np.load(SOURCE/(name+".npz")) as file:
                return file["trace"]
        fit = trace("d00_active")
        k,d = identify(fit,mass,[0,1,2])
        kt,dt = identify(trace("d34_active"),inertia(mass),[4])
        rec.summary.update(k=k,d=d,kt=kt,dt=dt,fit=["d00_active","d34_active"])
        rows = []
        for ep in read(SOURCE/"episodes.csv"):
            if ep["episode"] in rec.summary["fit"]:
                continue
            raw = trace(ep["episode"])
            step = .000125 if ep["variant"]=="fine" else .00025
            force = raw[:-1,15:18]
            free = np.linalg.norm(force,axis=1)==0
            predicted = mass*np.diff(raw[:,5:8],axis=0)/step-k*(raw[:-1,10:13]-raw[:-1,:3])+d*raw[:-1,5:8]
            # Quasi-static balance discards acceleration and velocity terms.
            static = k*(raw[:-1,:3]-raw[:-1,10:13])
            moment = raw[:-1,18:21]
            resist = np.linalg.norm(force[:,:2],axis=1)
            mask = resist>.003
            ratio = np.median(force[mask,2]/resist[mask]) if mask.any() else None
            axis = raw[:-1,3:5]
            # Angular spring torque balances contact about center. Shift to wrist in small-angle approximation.
            torque = kt*(axis-raw[:-1,13:15])+.012*static[:,[1,0]]*[1,-1]
            rows.append(dict(id=ep["episode"],variant=ep["variant"],mu=ep["friction"],
                force_ratio=ratio,free_max_n=np.max(abs(predicted[free])),
                dynamic_max_n=np.max(abs(predicted-force)),
                static_max_n=np.max(abs(static-force)),static_bend_max_nm=np.max(abs(torque-moment[:,:2])),
                static_peak_n=np.linalg.norm(static[:,:2],axis=1).max(),peak_n=resist.max(),
                angular_tracking_deg=np.degrees(np.linalg.norm(axis-raw[:-1,13:15],axis=1).max())))
        save(rec.path/"validation.csv",rows)
        static = read(ROOT/"outputs/measurability/20261222T115439_889718Z_c66c3683efc9/static.csv")
        save(rec.path/"resolution.csv",[dict(**s,comparison=value,
            gap_ratio=value/float(s["min_gap"]) if s["min_gap"] else None)
            for s,value in zip(static,[.00887,.00887,.00129,.000319,.000319,.000319])])
        rec.summary["verified_channels"] = sum(bool(r["verified_resolution"]) for r in read(ROOT/"docs/fixture_measurements.csv"))
        with (rec.path/"measurement_template.csv").open("w") as file:
            csv.writer(file).writerow("block sample arrival adoption decision effect position_error arm angle_error_rad execution_error".split())
        print(rec.summary)
    print(rec.path)


if __name__=="__main__":
    run()
