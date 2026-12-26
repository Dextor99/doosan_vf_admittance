"""Replay the decision from archived observations and check physical outcomes."""
from pathlib import Path
from collections import Counter
import sys

import numpy as np
from scipy.optimize import linprog

from assembly_lab.design import Design
from assembly_lab.protocols import STORE
from assembly_lab.studies import load_report, table, file_hash
from assembly_lab.v7_joint import disturbance, inputs
from policy.v70_joint import select, additional, METHODS, RESIDUAL, ring
from .v70_sixd_geometry import sections, margins


def independent(states, actions, parts):
    """Enumerate vertices against the actual fixture, independent of menu support."""
    vertices,rim,_,_ = parts
    xy = states[:,None,:2]+actions[None,:,:2]
    a = np.radians(states[:,None,2]+actions[None,:,2])
    c,s = np.cos(a),np.sin(a)
    gap = 25*np.cos(np.pi/48)-22-np.linalg.norm(xy,axis=2)
    for x,y,_ in vertices[::2]:
        world = xy+np.stack((c*x-s*y,s*x+c*y),axis=-1)
        gap = np.minimum(gap,-(world@rim[:,:2].T+rim[:,2]).max(axis=-1))
    return gap


def lp_bounds(states,camera_yaw,parts):
    """Bracket maximum common planar slack with inscribed/circumscribed polygons."""
    vertices,rim,_,_ = parts
    normals = ring(1,96)
    normal = rim[:,:2]
    lo,hi = [],[]
    for residual in RESIDUAL:
        a = np.radians(states[:,2]+residual-camera_yaw)
        c,s = np.cos(a),np.sin(a)
        rot = np.stack((c,s,-s,c),axis=1).reshape(-1,2,2)
        points = vertices[::2,:2]@rot+states[:,None,:2]
        wall = -rim[:,2]-(points@normal.T).max(axis=(0,1))
        offsets = (states[:,:2]@normals.T).max(axis=0)
        for target,factor in ((lo,np.cos(np.pi/96)),(hi,1.)):
            matrix = np.vstack((np.c_[normal,np.ones(len(normal))],
                                np.c_[normals,np.full(len(normals),factor)],
                                np.c_[normals,np.zeros(len(normals))]))
            bounds = np.r_[wall,(25*np.cos(np.pi/48)-22)*factor-offsets,
                           np.full(len(normals),4*factor)]
            fit = linprog([0,0,-1],A_ub=matrix,b_ub=bounds,bounds=(None,None))
            if not fit.success:
                raise ValueError(fit.message)
            target.append(-fit.fun)
    return max(lo),max(hi)


def audit(i,folder,original=None):
    report = load_report(folder)
    meta = report["extra"]
    methods = METHODS if original is None else ("相容均值","连续平移")
    if i!=meta["parent"] or [r["title"] for r in report["rows"]]!=list(methods):
        raise ValueError(folder)
    fork = meta["fork"]
    xy,camera,error = inputs(i)
    parts = sections(Design.load(folder/"scene.json"))
    noise = disturbance(i)
    out = []
    with np.load(folder/"trial_001.npz") as f:
        prefix = f["raw"][:fork+1]
    np.testing.assert_allclose(prefix[0,1:3],xy,atol=1e-8)
    ticks = np.arange(fork-102,fork,20)
    samples = prefix[ticks][:,[9,10,11,13,14,15]]+noise[ticks]
    height = prefix[ticks[[0,-1]],3]
    choices,d = select(camera,samples,height)
    if original is not None:
        replay_v7 = choices["V7"] is not None
        choices = additional(camera,choices,d)
        with np.load(original/"trial_001.npz") as archive:
            initial = archive["raw"][:fork+21]
        np.testing.assert_array_equal(prefix,initial[:fork+1])
    if samples[0,2]<=.35 or choices!=meta["choices"] or (error in d["keep"])!=meta["covered"]:
        raise ValueError(("replay",i))
    with np.load(folder/"menu.npz") as menu:
        for key,x in dict(d,times=ticks,samples=samples,height=height).items():
            np.testing.assert_allclose(menu[key],x)
    actual = independent(np.vstack((camera,d["states"])),d["actions"],parts)
    np.testing.assert_allclose(actual,d["margins"],atol=2e-5)
    kept = d["states"][d["keep"]]
    lp = lp_bounds(kept,camera[2],parts) if len(kept) else (None,None)
    if len(kept) and np.max(d["worst"])>lp[1]+2e-5:
        raise ValueError(("LP",i))
    for trial in report["rows"]:
        m = trial["metrics"]
        method = trial["title"]
        j = choices[method]
        if m["goal"]!=j:
            raise ValueError("goal")
        if j is not None:
            np.testing.assert_allclose(d["actions"][j],[m["dx"],m["dy"],m["turn"]])
        with np.load(folder/(trial["tag"]+".npz")) as f:
            raw = f["raw"]
            if method=="连续平移" and replay_v7:
                with np.load(original/"trial_003.npz") as archive:
                    np.testing.assert_array_equal(raw,archive["raw"])
            np.testing.assert_array_equal(prefix,raw[:fork+1])
            np.testing.assert_allclose(raw[:,0],np.arange(len(raw))*.0005,atol=1e-9)
            np.testing.assert_allclose(f["obs_Fz_N"][ticks+2],samples[:,2])
            if j is not None:
                if method=="B4-A":
                    initial = raw[:fork+21]
                np.testing.assert_array_equal(initial,raw[:fork+21])
            r = m["release_index"]
            over = np.flatnonzero((np.linalg.norm(raw[:,9:12],axis=1)>12) |
                                  (np.linalg.norm(raw[:,13:16],axis=1)>.5))
            outer = inner = None
            if len(over):
                ok = False
                if over[0]!=len(raw)-1 or m["reason"]!="load":
                    raise ValueError("protection")
            elif r:
                q = f["qpos"][r-299:]
                if len(q)!=600 or not np.all(f["gate_min_N"][r-300:r+1:20]>.1):
                    raise ValueError("window")
                outer,inner = margins(q,parts)
                vertices = parts[0][::2]
                from scipy.spatial.transform import Rotation
                rot = Rotation.from_quat(q[:,[4,5,6,3]]).as_matrix()
                z = (vertices@rot.transpose(0,2,1))[:,:,2]+1000*q[:,None,2]
                ok = (min(outer,inner)>=.1 and abs(z).max()<=1 and
                      np.linalg.norm(q[300:,:3]-q[299,:3],axis=1).max()<=.001 and
                      f["floor_N"][r-299:r+1].min()>.1)
            else:
                ok = False
                if m["reason"] not in ("outside","no_candidate","timeout"):
                    raise ValueError("exit")
            out.append(dict(parent=i,stress=i%2,method=method,folder=folder.name,
                            report_sha256=file_hash(folder/"report.json"),**m,
                            checked=bool(ok),outer=outer,inner=inner,lp_lo=lp[0],lp_hi=lp[1],
                            selection_ms=meta["selection_ms"]))
    return out


def main(path,original=None):
    names = (path/"folders.txt").read_text().splitlines()
    if len(set(names))!=48 or len(names)!=48:
        raise ValueError("incomplete")
    if original is not None:
        refs = (original/"folders.txt").read_text().splitlines()
        rows = [r for i,name in enumerate(names) for r in audit(i,STORE/name,STORE/refs[i])]
        table(path/"summary.csv",rows)
        for j in range(2):
            print(rows[j]["method"],Counter(r["reason"] for r in rows[j::2]))
        print("LP additions",[(r["parent"],r["reason"],r["worst"]) for r in rows[1::2]
                              if r["goal"] is not None and r["goal"]>=651])
        print("disagreements",[(r["parent"],r["method"]) for r in rows if r["checked"]!=(r["reason"]=="ok")])
        return
    rows = [r for i,name in enumerate(names) for r in audit(i,STORE/name)]
    table(path/"summary.csv",rows)
    a = rows[::4]
    print("coverage",sum(r["covered"] for r in a),"states",Counter(r["states"] for r in a))
    print("selection ms",np.percentile([r["selection_ms"] for r in a],[50,95,100]))
    print("disagreements",[(r["parent"],r["method"]) for r in rows if r["checked"]!=(r["reason"]=="ok")])
    for j,name in enumerate(METHODS):
        group = rows[j::4]
        print(name,Counter(r["reason"] for r in group),
              "clean/noisy",*[sum(r["reason"]=="ok" for r in group[k::2]) for k in (0,1)])
        print("vs A",Counter((x["reason"]=="ok",y["reason"]=="ok") for x,y in zip(a,group)))
    print("V7 exits",[(r["parent"],r["lp_hi"]) for r in rows[2::4] if r["goal"] is None])


if __name__=="__main__":
    main(*map(Path,sys.argv[1:]))
