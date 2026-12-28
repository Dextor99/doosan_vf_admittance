"""Offline processing of a complete recorded B1.2 run. No hardware connection."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from b1_xjc_win import LOCAL, AXES
from b1_analysis import noise, compensated, means, quantiles, rho, rotation, PARAMS
from b12_run import OFFSETS, TRAIN, fit_poses, fk, posture, STANDBY, MOVING



def evaluate(blocks, block):
    model,q,y,res = fit_poses(blocks)
    model["training_ids"] = (np.flatnonzero(TRAIN)+1).tolist()
    model["held_out_ids"] = (np.flatnonzero(~TRAIN)+1).tolist()
    model["independent_gain_test"] = "deferred"
    model["basis"] = "10 new post-tare poses, static FC04, no further zero"
    result = noise(block, model, z_mm=-20.,radius_mm=35.,dz_mm=.5,mu=.18)
    result["geometry_status"] = "G4 nominal example only; actual contact geometry unavailable"
    result["method"] = "norm of overlapping vector means; gravity residual including bias"
    result["gain_verified"] = False
    values = compensated(block,model)
    z = values-values.mean(0)
    result["axis_sd"] = np.std(values,axis=0,ddof=1).tolist()
    result["slope_per_minute"] = (np.polyfit(block[:,0],values,1)[0]*60).tolist()
    for k,v in result["windows"].items():
        f,m = v["force_N"]["p995"],v["moment_Nm"]["p995"]
        v["eps_f_N"], v["eps_tau_Nm"] = f,m
        avg = means(z,int(k))
        v["demeaned_diagnostic_p995"] = [float(np.percentile(np.linalg.norm(a,axis=1),99.5))
                                          for a in (avg[:,:3],avg[:,3:])]
        v["illustrative_170mm_rho_mm"] = {str(a):rho(a,f,m,170.,35.,.5,.18)
                                           for a in (.5,2.,3.5,5.)}
    return model,q,y,res,result,values


def load_run(d):
    p = np.load(d/"park.npy")
    trace = np.load(d/"monitor.npy")
    if (p.shape!=(25,) or not np.isfinite(p).all() or trace.ndim!=2 or not len(trace) or trace.shape[1]!=26 or not np.isfinite(trace).all()
            or np.any(~np.isin(trace[:,17],[STANDBY,MOVING]))
            or not (trace[:,19:21]==1).all() or trace[-1,17]!=STANDBY
            or trace[:,24].max()>3 or trace[:,25].max()>25 or
            np.max(abs(p[:6]-trace[-1,1:7]))>.1):
        raise ValueError("invalid monitoring or return")
    blocks = [np.load(d/f"pose{i}.npy") for i in range(10)]
    block = np.load(d/"noise.npy")
    hover = np.load(d/"hover_monitor.npy")
    height = float(np.load(d/"height_mm.npy"))
    if (not np.isfinite(height) or hover.ndim!=2 or hover.shape!=(len(hover),26) or len(hover)<len(block)
            or not np.isfinite(hover).all() or not np.all(hover[:,17]==STANDBY)
            or hover[0,18] not in (4,12,14) or np.ptp(hover[:,18])!=0
            or np.max(abs(hover[:,13]-height))>1 or np.max(hover[:,22])>.1
            or np.max(abs(hover[:,1:7]-hover[0,1:7]))>.2
            or not np.allclose(hover[-len(block):,7:11],block[:,7:],rtol=0,atol=1e-9)):
        raise ValueError("invalid work-height servo monitoring")
    for b,ofs in zip(blocks,OFFSETS):
        expected = fk(posture(p[:6],ofs))[1]
        if np.degrees((expected.inv()*rotation(b[:,7:])).magnitude()).max()>1:
            raise ValueError("orientation does not match schedule")
    summary = dict(hover_tcp_height_mm=float(hover[:,13].mean()), target_height_mm=height,
                   park_deg=p[:6].tolist(), final_deg=trace[-1,1:7].tolist(),
                   park_tcp_height_mm=p[12], observed_peak_deg_s=trace[-1,24],
                   observed_tcp_mm_s=trace[-1,25], duration_s=trace[-1,0]-trace[0,0],
                   monitor_packets=int(trace[-1,21]-trace[0,21]+1))
    return blocks,block,summary


def export(d):
    if not (d/"poses_complete").is_file():
        raise ValueError("incomplete calibration")
    blocks,block,summary = load_run(d)
    model,q,y,res,result,values = evaluate(blocks,block)
    OUT = d/"review"
    OUT.mkdir(exist_ok=False)
    model["motion"] = summary
    for name,item in (("gravity_model",model),("noise_bounds",result)):
        (OUT/f"b1_{name}.json").write_text(json.dumps(item,indent=2,allow_nan=False)+"\n")
    with (OUT/"b1_gravity_poses.csv").open("w",newline="") as f:
        w = csv.writer(f,lineterminator="\n")
        w.writerow(["id","split","delta_j4_deg","delta_j5_deg","n","seconds",
                    "qx","qy","qz","qw",*AXES,*("residual_"+k for k in AXES)])
        for i,b in enumerate(blocks):
            w.writerow([i+1,"train" if TRAIN[i] else "valid",*OFFSETS[i],
                        len(b),b[-1,0],*q[i],*y[i],*res[i]])
    # Raw streams stay with the local session.
    header = "elapsed_s,Fx,Fy,Fz,Mx,My,Mz,qx,qy,qz,qw"
    np.savetxt(d/"b1_servo_trace.csv",block,delimiter=",",header=header,comments="",fmt="%.17g")
    with (d/"b1_pose_trace.csv").open("w",newline="") as f:
        w=csv.writer(f,lineterminator="\n")
        w.writerow(["id",*header.split(",")])
        for i,b in enumerate(blocks):
            w.writerows([i+1,*row] for row in b)
    print(json.dumps(model,indent=2))
    print(json.dumps(result,indent=2))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("session",type=Path)
    args = parser.parse_args()
    if args.session.resolve().parent != LOCAL.resolve() or not args.session.name.startswith("b12_"):
        parser.error("expected a local B1 session")
    export(args.session)
