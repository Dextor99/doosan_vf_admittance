"""Offline consistency, signal separation under the specified simulator noise, and export."""
from math import erf,sqrt
import numpy as np
from .info_review import RUNS,CFG,ROOT,config,read,record_run,save,verify,json
from .measurability import LEGACY
from .recheck import rows
from .identify import checked
from .fork_endpoints import rescore
from .route_b_fork import yr,DT
from .info_surface import coverage
from tasks.endpoints import SlotPoint,placement


def accuracy(delta,sd):
    """Equal priors, known two means, Gaussian independent channels."""
    if sd<=0 or not np.isfinite(delta).all():
        raise ValueError("invalid observation model")
    d = np.linalg.norm(delta)/sd
    return .5*(1+erf(d/(2*sqrt(2))))


def separations():
    src = RUNS["info_offset"]
    result = []
    for level in range(5):
        for rep in range(2):
            samples = []
            for sign in (-1,1):
                folder = src/f"mount_{level}_{sign}_{rep}"
                v = json.loads((folder/"occluded.json").read_bytes())
                with np.load(folder/"maintain.npz") as data:
                    w = data["trace"][v["sample_steps"],12:18]
                samples.append((w,v))
            a,b = samples
            if a[1]["command"]!=b[1]["command"] or a[1]["tool_yaw"]!=b[1]["tool_yaw"]:
                raise ValueError("visible tool changed")
            delta = b[0]-a[0]
            np.testing.assert_allclose(np.array(b[1]["wrench"])-np.array(a[1]["wrench"]),delta,atol=1e-14)
            result.append(dict(level=level,rep=rep,force_norm_uN=np.linalg.norm(delta[:,:3])*1e6,
               force_oracle=accuracy(delta[:,:3],.001),last_force_oracle=accuracy(delta[-1,:3],.001),
               last_mx_oracle=accuracy(delta[-1,3:4],1e-6),mx_norm_uNm=np.linalg.norm(delta[:,3])*1e6))
    return result


def first_failure(tr,cfg,ep):
    # Find the first absorbing task failure by binary search on scored prefixes.
    _,result,bad = yr.evaluate(tr,cfg,ep)
    if not result["failure"]:
        return None
    pts = [SlotPoint((q[0],-q[1],-q[2]),-q[3],not violation,bool(q[19]),"constraint" if violation else "")
           for q,violation in zip(tr,bad)]
    lo,hi = 0,len(pts)
    while hi-lo>1:
        mid = (lo+hi)//2
        if placement(pts[:mid],ep,DT)["failure"]:
            hi = mid
        else:
            lo = mid
    return (hi-1)*DT


def run():
    with record_run("info_evidence",CFG) as rec:
        cfg = {k:config(k) for k in ("surface","path_v53","envelope_v1","placement")}
        ep = config("endpoints")
        records = []
        for stage,src in RUNS.items():
            verify(src,stage)
            for r in read(src/("episodes.csv" if stage=="info_geometry" else "branches.csv")):
                name = r.get("name",r.get("parent",r.get("id")))
                action = r.get("action","")
                folder = src/name
                task = r.get("task","S")
                if stage=="info_peg":
                    folder = folder/r["group"]
                if stage=="info_surface":
                    action += "_"+str(int(r["sweep"]=="True"))
                path = folder/(action+".npz")
                if stage=="info_geometry":
                    task,path = "P",src/(name+".npz")
                elif stage in ("info_slot","info_offset"):
                    task = "I"
                with np.load(path) as data:
                    tr = data["trace"]
                flags = {}
                when = None
                if task=="I":
                    held,result,bad = yr.evaluate(tr,cfg["placement"],ep["placement"])
                    passed = result["completed"]
                    when = first_failure(tr,cfg["placement"],ep["placement"])
                    k = int(r["first_end"])
                    flags.update(held=held["constrained"],residual_yaw=abs(tr[k,3]),
                        depth_mm=-tr[k,2]*1000,release_s=result["release_hold_s"])
                    if tr[tr[:,19]>0,8:12].any():
                        raise ValueError("grasp still active")
                else:
                    settings = ep if stage!="info_surface" else dict(ep,surface=dict(ep["surface"],deadline_s=.45))
                    passed,bad,stats = rescore(task,tr,settings,cfg)
                    if task=="S":
                        flags.update(coverage(tr,ep["surface"]))
                        when = flags["bound_s"]
                        if not np.isclose(flags["final_mm"],10*stats["coverage"]):
                            raise ValueError("union mismatch")
                    elif bad.any():
                        when = bad.argmax()*DT
                    if task=="P":
                        flags.update(stats)
                if passed!=(r.get("qualified",r.get("completed"))=="True"):
                    raise ValueError(str(path))
                records.append(dict(stage=stage,parent=name,action=action,trace=str(path.relative_to(src)),task=task,
                                    completed=passed,absorbing_or_path_bound_s=when,**flags))
        save(rec.path/"checks.csv",records)
        save(rec.path/"separation.csv",separations())
        key = "results/offset_baseline_20261112.csv"
        source = checked(LEGACY/key,config("measurability")["history"][key])
        static = np.array([[float(r[k]) for k in ("fx_n","fy_n","fz_n","mx_nm","my_nm","mz_nm")]
                           for r in rows(source) if r["group"]=="baseline"])
        centered = static-static.mean(axis=0)
        rec.summary.update(checked=len(records),static_frames=len(static),
            static_norm_above_3mN=int((np.linalg.norm(centered[:,:3],axis=1)>=.003).sum()),
            static_mx_levels=len(np.unique(static[:,3].round(6))),training=False,formal=False)
        print(rec.summary)
    print(rec.path)


if __name__=="__main__":
    run()
