"""Read-only trajectory replay, cross-height grouping and independent seat checks."""
from collections import Counter
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from assembly_lab.design import Design
from assembly_lab.protocols import STORE
from assembly_lab.studies import load_report, table, file_hash
from assembly_lab.v7_height import METHODS, inputs, rank, disturbance
from .v70_sixd_geometry import sections, margins
from .v70_joint_audit import independent


def check(ok, label):
    if not ok:
        raise ValueError(label)


def verify(folder, i, h):
    report = load_report(folder)
    meta = report["extra"]
    check((i,h)==(meta["parent"],meta["height"]),folder)
    methods = METHODS+("槽口检查",) if i>=16 else METHODS
    check(tuple(r["title"] for r in report["rows"])==methods,folder)
    settings = report["study"]["params"]
    design = Design.load(folder/"scene.json")
    post = design.parts[2]
    check(post.size[1]==h and post.pos[2]==h/2,"pillar")
    parts = sections(design)
    xy,camera,err,outer = inputs(i)
    noise = disturbance(2*i+1)
    np.testing.assert_array_equal(camera,meta["camera"])
    fork = meta["fork"]
    with np.load(folder/"trial_001.npz") as f:
        prefix = f["raw"][:fork+1]
        onset = np.flatnonzero(prefix[:,12]>.2)
        first = int(onset[0]) if len(onset) else None
        speed = (prefix[first-1,3]-prefix[first,3])*2000 if first else None
        rim,post = (f[k][:fork+1] for k in ("rim_normal_N","post_normal_N"))
        source = "+".join(name for name,v in (("rim",rim),("post",post)) if v.max()>.2)
        peak = float(prefix[:,12].max())
    np.testing.assert_allclose(prefix[0,1:4],[*xy,65.],atol=1e-9)
    true = np.r_[xy,camera[2]+err]
    np.testing.assert_allclose(Rotation.from_quat(prefix[0,[5,6,7,4]]).as_euler("xyz",degrees=True)[2],true[2])
    choices = dict.fromkeys(methods)
    gap = None
    if not meta["stop"]:
        ticks = np.arange(fork-102,fork,20)
        samples = prefix[ticks][:,[9,10,11,13,14,15]]+noise[ticks]
        z = prefix[ticks[[0,-1]],3]
        choices,d,info = rank(camera,samples,z,h)
        if i>=16:
            chosen = ticks[1:][samples[1:,2]>.2] if info["stable"] else ticks[:1]
            rot = Rotation.from_quat(prefix[chosen][:,[5,6,7,4]])
            gap = min(rot[j].apply(parts[0][::2])[:,2].min()+prefix[t,3]-20
                      for j,t in enumerate(chosen))
            np.testing.assert_allclose(gap,meta["clearance"],atol=2e-5)
            choices["槽口检查"] = choices["按柱高辨向" if gap>1 else "B4-A"]
        check(samples[0,2]>.35 and choices==meta["choices"],"sensor replay")
        with np.load(folder/"menu.npz") as menu:
            for key,x in dict(d,times=ticks,samples=samples,height=z).items():
                np.testing.assert_allclose(x,menu[key])
        actual = independent(np.vstack((camera,d["states"])),d["actions"],parts)
        np.testing.assert_allclose(actual,d["margins"],atol=2e-5)
    result = []
    seen = {}
    for trial in report["rows"]:
        method,m = trial["title"],trial["metrics"]
        j = choices[method]
        delta = np.array([m["dx"],m["dy"]])
        real_gap = None
        direction = "exit"
        if j is not None:
            action = d["actions"][j]
            np.testing.assert_allclose(action,[*delta,m["turn"]])
            real_gap = float(independent(true[None],action[None],parts)[0,0])
            direction = ("zero" if not delta.any() else "wrong" if xy@delta>0 else "toward")
        with np.load(folder/(trial["tag"]+".npz")) as f:
            raw = f["raw"]
            np.testing.assert_array_equal(prefix,raw[:fork+1])
            if j in seen:
                np.testing.assert_array_equal(raw,seen[j])
            seen[j] = raw
            np.testing.assert_allclose(raw[:,0],np.arange(len(raw))*.0005,atol=1e-9)
            np.testing.assert_allclose(raw[:,1:4],1000*f["qpos"][:,:3])
            if not meta["stop"]:
                np.testing.assert_allclose(f["obs_Fz_N"][ticks+2],samples[:,2])
            if j is None:
                check(len(raw)==fork+1,"movement after exit")
            r = m["release_index"]
            if settings.get("lateral")=="启用" and j is not None:
                # Recreate delayed 1 ms blocks without using the logged gate or contact IDs.
                end = np.arange(40,len(raw),20)
                indices = end[:,None]-2-np.arange(0,20,2)
                force = raw[indices,9:12]+noise[indices,:3]
                residual = np.median(np.hypot(force[:,:,0],force[:,:,1])-.18*force[:,:,2],axis=1)
                np.testing.assert_allclose(residual,f["lateral_excess_N"][end],atol=1e-10)
                if r:
                    mask = (end<=r)&(end>r-320)
                    check(mask.sum()==16 and np.max(residual[mask])<=.2,"lateral release")
            over = np.flatnonzero((np.linalg.norm(raw[:,9:12],axis=1)>12) |
                                  (np.linalg.norm(raw[:,13:16],axis=1)>.5))
            wall = hole = None
            passed = False
            if len(over):
                check(over[0]==len(raw)-1 and m["reason"]=="load","stop")
            elif r:
                q = f["qpos"][r-299:]
                check(len(q)==600 and np.all(f["released"][r+1:]),"release")
                check(np.all(f["gate_min_N"][r-300:r+1:20]>.1),"release observation")
                wall,hole = margins(q,parts)
                rot = Rotation.from_quat(q[:,[4,5,6,3]]).as_matrix()
                z = (parts[0][::2]@rot.transpose(0,2,1))[:,:,2]+1000*q[:,None,2]
                passed = bool(min(wall,hole)>=.1 and abs(z).max()<=1 and
                              np.linalg.norm(q[300:,:3]-q[299,:3],axis=1).max()<=.001 and
                              f["floor_N"][r-299:r+1].min()>.1)
            else:
                check(m["reason"] in ("outside","no_candidate","timeout","no_trigger"),"failure")
            result.append(dict(parent=i,height=h,outer=outer,method=method,folder=folder.name,
                               digest=file_hash(folder/"report.json"),common=meta["stop"],
                               contact=source,first_index=first,speed_mm_s=speed,probe_peak=peak,
                               clearance=gap,direction=direction,uses_arm=meta.get("used"),target_gap=real_gap,
                               wall=wall,hole=hole,verified=passed,**m))
    return result


def main(path):
    names = (path/"folders.txt").read_text().splitlines()
    check(len(names)==len(set(names)) and len(names) in (16,48),"batch")
    heights = (20,) if len(names)==16 else (20,30,40)
    first = int(load_report(STORE/names[0])["extra"]["parent"])
    check(first in (0,16),"parent index")
    methods = METHODS+("槽口检查",) if first==16 else METHODS
    count = len(methods)
    rows = [r for k,name in enumerate(names) for r in verify(STORE/name,first+k//len(heights),heights[k%len(heights)])]
    table(path/"summary.csv",rows)
    print("disagreements",[(r["parent"],r["height"],r["method"]) for r in rows
                            if r["verified"]!=(r["reason"]=="ok")])
    for h in heights:
        group = [r for r in rows if r["height"]==h]
        print(h,"common",Counter(r["common"] for r in group[::count]),"source",Counter(r["contact"] for r in group[::count]))
        for j,name in enumerate(methods):
            sub = group[j::count]
            print(name,Counter(r["reason"] for r in sub),Counter(r["direction"] for r in sub))
    for j,name in enumerate(methods):
        sub = rows[j::count]
        print(name,Counter(r["reason"] for r in sub),"inner/outer",
              [sum(r["verified"] for r in sub if r["outer"]==flag) for flag in [0,1]])
    if count==5:
        print("guard vs height",Counter((x["verified"],y["verified"]) for x,y in zip(rows[3::count],rows[4::count])))
    for j in range(count):
        print("vs direct",methods[j],Counter((a["verified"],b["verified"]) for a,b in zip(rows[2::count],rows[j::count])))


if __name__=="__main__":
    main(Path(sys.argv[1]))
