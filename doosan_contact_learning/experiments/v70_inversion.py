"""A3 raw contact extraction and conditional inversion checks for D12."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
import numpy as np
from assembly_lab.v7_height import scene,disturbance
from assembly_lab.physics import Simulation
from assembly_lab import v7_contact as base
from assembly_lab.studies import table
from policy.v70_signature import classify
from policy.v70_wrench_bound import post_bound
from .v70_signature import OUT as D12

OUT = D12.parent/"inversion"


class Observer(Simulation):
    def __init__(self,design,ticks):
        self.ticks,self.logs = set(ticks),{}
        super().__init__(design,3)

    def record(self):
        super().record()
        tick = len(self.history)-1
        if tick in self.ticks:
            self.logs[tick] = np.array([[pt.other,pt.normal,*((pt.pos-self.origin)*1000),
                                          *pt.load.force,*pt.load.moment] for pt in self.points
                                         if pt.normal>1e-8]).reshape(-1,11)


def extract(case):
    i,h,ticks,w,poses = case
    design = scene(int(i),int(h),"H20 分段" if h==20 else "原轨迹")
    sim = Observer(design,ticks)
    noise = disturbance(2*int(i)+1)
    if base.probe(sim,noise) or len(sim.history)-1!=ticks[-1]+2:
        raise ValueError("probe mismatch")
    arr = np.array([sim.history[t][10:13]+sim.history[t][14:17] for t in ticks])
    np.testing.assert_array_equal(arr+noise[ticks],w)
    np.testing.assert_array_equal([sim.history[t][4:9] for t in ticks],poses)
    return [sim.logs[t] for t in ticks]


def angle(a,b):
    if np.linalg.norm(a)*np.linalg.norm(b)<1e-12:
        return None
    return np.degrees(np.arctan2(abs(a[0]*b[1]-a[1]*b[0]),a@b))


def main(refresh):
    with np.load(D12/"windows.npz") as f:
        cases = list(zip(*(f[k] for k in ("parent","height","ticks","samples","poses"))))
        truth = f["truth"]
    if refresh:
        with ProcessPoolExecutor(7) as pool:
            contacts = [pts for group in pool.map(extract,cases) for pts in group]
        np.savez_compressed(OUT/"contacts.npz",data=np.vstack(contacts),
                            indexes=np.cumsum([0]+list(map(len,contacts))))
    with np.load(OUT/"contacts.npz") as f:
        points,index = f["data"],f["indexes"]
    if len(cases)!=96 or len(index)!=577 or index[-1]!=len(points):
        raise ValueError("incomplete archive")
    rows,summary = [],[]
    for n,(i,h,ticks,w,poses) in enumerate(cases):
        noise = disturbance(2*int(i)+1)
        d,ix,_ = classify(w,poses,h)
        selected = []
        for j,(tick,measured,pose) in enumerate(zip(ticks,w,poses)):
            k = 6*n+j
            pts = points[index[k]:index[k+1]]
            bound,dz = post_bound(measured,pose)
            row = dict(parent=i,height=h,tick=tick,frame=j,accepted=d is not None,
                       selected=j in ix,points=len(pts),dz=dz)
            rows.append(row)
            if bound is not None:
                row.update(rho=bound["rho"],alpha=bound["alpha"],compatible=bound["compatible"])
            if not len(pts):
                continue
            force = pts[:,5:8].sum(axis=0)
            torque = (pts[:,8:11]+np.cross(pts[:,2:5]*.001,pts[:,5:8])).sum(axis=0)
            actual = measured-noise[tick]
            np.testing.assert_allclose(np.r_[force,torque],actual,atol=2e-7)
            row["only_post"] = bool((pts[:,0]==2).all())
            if force[2]<=0 or bound is None:
                continue
            point = np.average(pts[:,2:5],axis=0,weights=pts[:,7])
            tau_error = np.linalg.norm(measured[3:]-np.cross(point*.001,force))
            force_error = np.linalg.norm(measured[:3]-force)
            dist = np.linalg.norm(bound["center"]-point[:2])
            alpha = bound["alpha"]
            diff = angle(bound["center"],point[:2])
            valid = (row["only_post"] and abs(point[2]+20)<=dz and
                     22<=np.linalg.norm(point[:2])<=28 and force_error<=.18 and tau_error<=.006)
            if valid and (dist>bound["rho"]+1e-8 or
                          (alpha is not None and diff>alpha+1e-8) or not bound["compatible"]):
                raise ValueError("bound violation")
            row.update(force_error=force_error,tau_error=tau_error,valid=valid,
                       vertical_cone=np.linalg.norm(force[:2])<=.18*force[2]+1e-8,
                       point_error=dist,point_angle=diff,geometry_angle=angle(point[:2],-truth[n]),
                       correction_error=angle(bound["center"],-truth[n]))
            if d is not None and j in ix:
                selected.append(row)
        summary.append(dict(parent=i,height=h,accepted=d is not None,
                            old_error=angle(d,-truth[n]) if d is not None else None,
                            selected=len(ix),evaluated=len(selected),
                            single=sum(r["points"]==1 for r in selected),
                            valid_single=sum(r["points"]==1 and r["valid"] for r in selected),
                            max_geometry=max((r["geometry_angle"] for r in selected),default=None),
                            max_point_error=max((r["point_angle"] for r in selected),default=None)))
    table(OUT/"frames.csv",rows)
    table(OUT/"windows.csv",summary)
    for tilt in (False,True):
        sub = [r for r in rows if (r["parent"]>=16)==tilt and r["accepted"] and r["selected"]]
        valid = [r for r in sub if r.get("valid") and r["points"]==1]
        finite = [r for r in valid if r["alpha"] is not None]
        print("tilt",tilt,"frames",len(sub),"counts",Counter(r["points"] for r in sub),
              "valid single",len(valid),"finite angle",len(finite),
              "vertical cone",sum(r["vertical_cone"] for r in valid),
              "within correction",sum(r["correction_error"]<=r["alpha"] for r in finite))
    print(max((r for r in summary if r["accepted"]),key=lambda r:r["old_error"]))


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--extract",action="store_true")
    main(parser.parse_args().extract)
