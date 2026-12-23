"""Re-score archived samples and report timing, not just the terminal controller flag."""
import json
import numpy as np
from contact_sim.fixture import ChamferBore
from contact_sim.yaw_release import evaluate
from tasks.biaxial_geometry import R,direction,measure
from tasks.endpoints import SurfacePoint,surface
from policy.envelope import Bounds
from .fork_review import SOURCE,rules
from .route_b_fork import CONFIG,DT
from .records import ROOT,record_run
from .check_v53 import read,verify
from .peg_dual import save

PULSE = ROOT/"outputs/surface_pulse/20261223T062511_954808Z_854be8dea3f7"


def rescore(task,tr,ep,cfg):
    if task=="P":
        depth,valid,_,_ = measure(tr[:,:5],tr[:,-1],ChamferBore(bore_radius_m=.00545),ep["peg"])
        rim = depth-.001-R*np.linalg.norm(direction(tr[:,3:5])[:,:2],axis=1)
        w = tr[:,15:21]*[1,-1,-1,1,-1,-1]
        lim = Bounds(**cfg["envelope_v1"]["example_limits"])
        valid &= ((-w[:,2]>=lim.resistance_min_n)&(-w[:,2]<=lim.resistance_max_n)&
                  (np.linalg.norm(w[:,:2],axis=1)<=lim.lateral_max_n)&
                  (w[:,5]>=lim.torsion_min_nm)&(w[:,5]<=lim.torsion_max_nm)&
                  (np.linalg.norm(w[:,3:5],axis=1)<=lim.bending_max_nm))
        hit = (depth>=.005)&(rim>=cfg["path_v53"]["engage_m"])
        passed = len(hit)>=401 and hit[-401:].all() and valid.all() and (len(hit)-1)*DT<=8
        return passed,~valid,dict(end_depth_mm=depth[-1]*1000,end_rim_mm=rim[-1]*1000,
                                 vertical_peak_n=max(-w[:,2]))
    if task=="I":
        held,end,bad = evaluate(tr,cfg["placement"],ep["placement"])
        return end["completed"],bad,dict(pre_release=held["constrained"],yaw_rad=end["final_yaw_error_rad"],
                    released_s=end["release_hold_s"],slip_um=1e6*end["slip_m"] if end["release_hold_s"] else None)
    force = np.sum(tr[:,10:13]*tr[:,17:20],axis=1)
    bad = (force>cfg["surface"]["max_normal_n"])|(np.linalg.norm(tr[:,13:16],axis=1)>cfg["surface"]["max_moment_nm"])
    points = [SurfacePoint(r[16],r[2],tuple(r[17:20]),tuple(r[10:13]),bool(r[20])) for r in tr]
    end = surface(points,ep["surface"],DT)
    return end["completed"] and not bad.any(),bad,dict(coverage=end["ph"],end_arc_mm=tr[-1,16]*1000,
            outside_band_s=np.count_nonzero(abs(force[:-1]-.3)>.1)*DT,loss=end["loss_fraction"])


def figure(folder):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig,axes = plt.subplots(1,3,figsize=(12,3.6),layout="constrained")
    cases = [(SOURCE/"P_1_1_0",("plus","minus","admittance"),"P   Axial resistance (mN)"),
             (PULSE/"pulse_0_1_0",("maintain","press"),"S   Normal force (N)"),
             (SOURCE/"I_1_1_0",("maintain","minus"),"I   Yaw error (rad)")]
    for i,(folder_in,labels,title) in enumerate(cases):
        ax = axes[i]
        for label,color in zip(labels,("#ba4637","#007970","#4366ae")):
            with np.load(folder_in/(label+".npz")) as data:
                tr = data["trace"]
            if i==0:
                y = tr[:,17]*1000
            elif i==1:
                y = (tr[:,10:13]*tr[:,17:20]).sum(axis=1)
            else:
                y = abs(tr[:,3])
            ax.plot(np.arange(len(tr))*DT,y,label=label,c=color,lw=1.4)
        if i==1:
            ax.axhspan(.2,.4,color="#007970",alpha=.08)
        if i==2:
            ax.axvline(.62,ls=":",color="k",label="release")
        ax.axhline((100,.2,.02)[i],color="grey",ls="--",lw=.9)
        ax.set(title=title,xlabel="Time (s)")
        ax.legend(fontsize=8)
    fig.savefig(folder/"examples.png",dpi=160)
    plt.close(fig)


def run():
    cfg = {k:json.loads((SOURCE/(k+".json")).read_bytes()) for k in
           ("placement","surface","envelope_v1","path_v53","endpoints")}
    with record_run("fork_endpoints",CONFIG) as rec:
        rows = []
        for src,stage,total in ((SOURCE,"route_b_fork",88),(PULSE,"surface_pulse",24)):
            verify(src,stage)
            table = read(src/"branches.csv")
            if len(table)!=total:
                raise ValueError("missing branch")
            for r in table:
                task = r.get("task","S")
                path = src/r["name"]
                with np.load(path/(r["action"]+".npz")) as data:
                    tr = data["trace"]
                passed,bad,extra = rescore(task,tr,cfg["endpoints"],cfg)
                early = not bad[:int(r["first_end"])+int(task=="P")].any()
                if passed!=(r["completed"]=="True") or early!=(r["first_ok"]=="True"):
                    raise ValueError(r["name"]+r["action"])
                if stage=="surface_pulse":
                    chosen = rules("S",json.loads((path/"visible.json").read_bytes()))
                    if any(r[k]!=v for k,v in chosen.items()):
                        raise ValueError("changed selection")
                rows.append(dict(stage=stage,task=task,parent=r["name"],action=r["action"],
                    first_ok=early,completed=bool(passed),first_violation_s=bad.argmax()*DT if bad.any() else None,
                    first_end_s=int(r["first_end"])*DT,**extra))
        save(rec.path/"endpoints.csv",rows)
        figure(rec.path)
        rec.summary.update(checked=len(rows),first_ok=sum(int(r["first_ok"]) for r in rows))
    print(rec.path)


if __name__=="__main__":
    run()
