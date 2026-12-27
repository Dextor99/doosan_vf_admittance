"""S1-A6 paired native rollouts. Simulation and offline auditing stay outside Policy."""
import argparse
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from scipy.spatial.transform import Rotation

from .a2_geometry import score, geometry
from .a3_theorem import polygon_distance
from .a5_protocol import save
from .a6_gsp import (ALL, CERTIFIED, Decision, EXIT, GSP, Policy, PRIOR)
from .a6_protocol import LOCAL, checksum, clone, insert, jobs, key, probe, setup
from .a6_set_carving import carve, event, volume

ZERO = (0.,0.,0.)


def contains(parts, pose):
    return any(p.lo-1e-7<=pose[2]<=p.hi+1e-7 and
               polygon_distance(p.polygon,pose[:2])<=1e-7 for p in parts)


def diagnostic(v, truth, action, sim):
    # The reference pose is the leveled high pose. A loaded body can move relative to it.
    r = sim.history[-1]
    yaw,pitch,roll = Rotation.from_quat([*r[6:9],r[5]]).as_euler("xyz",degrees=True)[::-1]
    local = np.subtract([*r[2:4],yaw],action)
    rot = Rotation.from_euler("z",[truth[2]+action[2]],degrees=True).as_matrix()
    xyz = np.array([[*np.add(truth[:2],action[:2]),20.]])
    gap = geometry(v.fixture,xyz,rot)[0]
    return dict(reference_gap_mm=gap, elastic_mm=np.linalg.norm(local[:2]-truth[:2]),
                yaw_delta=local[2]-truth[2], tilt_deg=np.hypot(pitch,roll)),local


def trace_row(method, state, truth, scale):
    valid = method in GSP or method==PRIOR
    return dict(status=state.status, parts=len(state.parts) if valid else None,
                area_ratio=volume(state.parts)/scale if valid else None,
                truth_retained=contains(state.parts,truth) if valid else None,
                margin_mm=state.margin, decision_ms=state.ms)


def outcome(sim, fixture, stop):
    result = score(sim,fixture,stop)
    if result["release_step"]:
        rows = list(sim.history)[result["release_step"]-299:]
        xyz = np.array([r[2:5] for r in rows])
        rot = Rotation.from_quat([[*r[6:9],r[5]] for r in rows]).as_matrix()
        result.update(pre_mm=geometry(fixture,xyz[:300],rot[:300])[0],
                      post_mm=geometry(fixture,xyz[300:],rot[300:])[0])
    return dict(result,trajectory=checksum(sim),time_ms=result["steps"]*.5)


def simulate(job):
    root,noise,v,truth = setup(job)
    prefix = checksum(root)
    rows,traces = [],[]
    # Cache only identical full action histories, never keyed by scores.
    cache,results = {},{}
    for method in ALL:
        policy = Policy(v,method)
        d = policy.decide()
        scale = volume(d.parts) if d.parts else 1.
        steps = [dict(k=0,**trace_row(method,d,truth,scale))]
        sim,previous,commands = root,ZERO,()
        stop = ""
        while d.status=="probe":
            action = tuple(d.action)
            commands += (action,)
            if commands not in cache:
                branch = clone(sim)
                obs = probe(branch,noise,previous,action,v.bevel)
                cache[commands] = branch,obs
            sim,obs = cache[commands]
            previous = action
            stop = obs.stop
            before = d
            if stop:
                d = Decision("probe_stop",action,before.parts)
            else:
                d = policy.decide(before,obs.signal)
            row = dict(k=len(commands),ux=action[0],uy=action[1],phi=action[2],
                       fork=obs.fork,sample=obs.sample,count=obs.count,probe_peak_N=obs.peak,
                       **trace_row(method,d,truth,scale))
            params,local = diagnostic(v,truth,action,sim)
            row.update(params)
            if obs.signal:
                w = obs.signal.wrench
                kind = event(v,obs.signal)
                row.update(kind=kind,z_mm=obs.signal.z,depth_mm=obs.signal.depth,
                           fx=w[0],fy=w[1],fz=w[2],mx=w[3],my=w[4],mz=w[5])
                if method in GSP:
                    row["loaded_pose_retained"] = contains(d.parts,local)
                    if kind=="bevel":
                        bands = carve(v,before.parts,action,obs.signal,False,all_bands=True)
                        row["all_bands_ratio"] = volume(bands)/scale
                        row["all_bands_retained"] = contains(bands,truth)
            else:
                row["kind"] = stop
            steps.append(row)
        in_place = d.status in ("entered","blind_bevel")
        token = (commands,tuple(d.action),in_place,stop)
        if token not in results:
            final = clone(sim)
            reason = stop or insert(final,noise,previous,d.action,in_place)
            results[token] = outcome(final,v.fixture,reason)
        result = results[token]
        issued = d.status not in (EXIT,"probe_stop")
        cert = d.status in CERTIFIED
        row = dict(case=key(job),mode=job[0],fixture=v.fixture.key,method=method,prefix=prefix,
                   radius=v.radius,angle=v.yaw_error,bevel=v.bevel,camera_x=v.camera[0],
                   camera_y=v.camera[1],camera_yaw=v.camera[2],cap=policy.cap,
                   probes_used=len(commands),decision=d.status,certified=cert,issued=issued,
                   fallback=d.status==EXIT,ux=d.action[0],uy=d.action[1],phi=d.action[2],
                   truth_retained_all_steps=all(t["truth_retained"] for t in steps)
                   if method in GSP else None,**result)
        rows.append(row)
        traces.extend(dict(case=key(job),mode=job[0],fixture=v.fixture.key,method=method,**t)
                      for t in steps)
    save(LOCAL/(key(job)+".json"),dict(summary=rows,trace=traces))
    return key(job)


def run(workers, resume):
    LOCAL.mkdir(exist_ok=True,parents=True)
    todo = [job for job in jobs() if not resume or not (LOCAL/(key(job)+".json")).exists()]
    with ProcessPoolExecutor(workers) as pool:
        for i,case in enumerate(pool.map(simulate,todo),1):
            if i%8==0 or i==len(todo):
                print(i,len(todo),case,flush=True)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers",type=int,default=8)
    parser.add_argument("--resume",action="store_true")
    args = parser.parse_args()
    run(args.workers,args.resume)
