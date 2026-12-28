"""B04: only the eight preregistered development parents and their loose budgets."""
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from hashlib import sha256
import csv
import json
import math
from pathlib import Path
import platform
import sys
from time import perf_counter
import mujoco
import numpy as np

from contact_sim.observation_queue import project
from contact_sim.recovery_world import RecoveryWorld
from policy.recovery_baselines import Rules, choose
from .independent_endpoint import nominal_d
from .v60_design import ROOT, CONFIG, matrix
from .v60_replay import camera, records, require
from . import yaw_sequence as old

PLAN = ROOT/'outputs/v60/20261224_b01_01/planned.csv'
PRIOR = ROOT/'outputs/v60/20261224_b023_02/summary.json'
SLOT = 5
LOOSE = 5000


def peak_kib():
    if sys.platform == "win32":
        import psutil
        return psutil.Process().memory_info().peak_wset // 1024
    import resource
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss


def pilot(plan=PLAN):
    design = json.loads(CONFIG.read_text())
    expected = [{k:str(v) for k,v in r.items()} for r in matrix(design)]
    require(records(plan)==expected,'B01 design changed')
    groups = defaultdict(list)
    for r in expected:
        if r['pilot']=='1':
            groups[r['parent']].append(r)
            if r['budget_ms']=='4200':
                groups[r['parent']].append(dict(r,budget_ms=str(LOOSE)))
    require(len(groups)==8 and all(len(g)==48 for g in groups.values()),'pilot size')
    return groups


def make_case(r):
    a = math.radians(float(r['direction_deg']))
    radius = float(r['camera_mm'])
    return dict(task='I',profile='base',chamfer_mm=0,block=int(r['family'][1:]),
                error_x=radius*math.cos(a),error_y=radius*math.sin(a),camera_mm=radius,
                mu=float(r['mu']),yaw_deg=int(r['yaw_deg']),yaw=math.radians(int(r['yaw_deg'])),
                seed=int(r['noise']))


def execute(w, row, rules, ages, *, decision_fn=choose):
    policy = row['policy']
    budget = int(row['budget_ms'])
    w.branch(budget)
    frames = [camera(w.tr,w.c,w.cam[0],1120,1180,'both','A')]
    events = []

    def decide(stage):
        if w.stop or w.i+SLOT > budget:
            if not w.stop:
                w.hold(budget-w.i)
                w.stop = w.stop or 'timeout'
            return None
        use = w.i
        begin = perf_counter()
        event = project(tuple(frames),stage=stage,now_ms=use,deadline_ms=budget,
                        max_age_ms=ages,blind=policy=='W')
        action = decision_fn(policy,replace(event,remaining_ms=event.remaining_ms-SLOT),rules)
        elapsed = (perf_counter()-begin)*1000
        w.hold(SLOT)
        events.append(dict(stage=stage,use=use,commit=None if w.stop else w.i,
                           cpu_wall_ms=elapsed,readings=[asdict(f) for f in event.readings],
                           **asdict(action)))
        return None if w.stop else action

    a = decide('A')
    b = c = None
    arrival = sample = 0
    if a and a.kind=='probe':
        w.move_z(-2,rules.travel_ms)
        if not w.stop:
            frames.extend(w.force_frames())
            b = decide('B')
            if b and b.kind=='retreat':
                w.move_z(6,rules.travel_ms)
            elif b and b.kind=='exit':
                w.stop = 'exit'
    if not w.stop and ((a and a.kind=='look') or (b and b.kind=='retreat')):
        w.hold(rules.settle_ms)
        if not w.stop:
            sample = w.i
            w.hold(int(row['revisit_latency_ms']))
            if not w.stop:
                arrival = w.i
                frames.append(camera(w.tr,w.c,w.cam[1],sample,arrival,'both','C'))
                c = decide('C')
                if c and c.kind=='correct':
                    x,y,deg = c.delta
                    w.move(w.cmd+[x,y,0,math.radians(deg)],rules.correction_ms)
    end = w.insert() if not w.stop else 0
    truth = w.truth()
    reason = nominal_d(truth,end,budget,stop=w.stop)
    raw = np.column_stack((w.tr[:w.i],truth))
    digest = sha256(raw.tobytes()).hexdigest()
    f = np.linalg.norm(raw[:,8:11],axis=1)
    result = dict(row,A=a.kind if a else '',B=b.kind if b else '',C=c.kind if c else '',
                  sample=sample,arrival=arrival,end_ms=end,elapsed_ms=w.i,stop=w.stop,reason=reason,
                  peak_n=float(max(f)),impulse_ns=float(f.sum()*.001),digest=digest)
    return result,events,raw


def parent(job):
    out,rows,prior = job
    start = perf_counter()
    name = rows[0]['parent']
    rules = Rules(**json.loads(prior.read_text())['rules'])
    ages = json.loads(CONFIG.read_text())['max_age_ms']
    cfg = json.loads(old.CFG.read_text())
    case = make_case(rows[0])
    w = RecoveryWorld(cfg,case,int(rows[0]['shift_mm']))
    m = w.m
    params = dict(case=case,dt=m.opt.timestep,friction=m.geom_friction.tolist(),
                  solref=m.geom_solref.tolist(),solimp=m.geom_solimp.tolist(),
                  rules=asdict(rules),ages=ages,controller=w.ctl)
    results,traces,log = [],{},[]
    for r in rows:
        result,events,raw = execute(w,r,rules,ages)
        results.append(result)
        traces[result['digest']] = raw
        log.append(dict(row=r,events=events))
    np.savez_compressed(out/(name+'.npz'),**traces)
    (out/(name+'.json')).write_text(json.dumps(dict(params=params,log=log),allow_nan=False))
    return results,dict(parent=name,seconds=perf_counter()-start,
                        worker_peak_kib=peak_kib())


def run(out, *, plan=PLAN, prior=PRIOR):
    groups = pilot(plan)
    out.mkdir(parents=True,exist_ok=False)
    files = [plan,prior,CONFIG,old.CFG,ROOT/'docs/V60/work/B04_protocol.md',
             ROOT/'docs/V60/work/B023.md',ROOT/'policy/recovery_baselines.py']
    files.extend(ROOT/'contact_sim'/f'{k}.py' for k in
                 ('recovery_world','observation_queue','mm_v54','paired_v54','placement','yaw_release'))
    files.extend(ROOT/'experiments'/f'{k}.py' for k in
                 ('v60_pilot','v60_design','v60_replay','yaw_sequence','cross_v54','independent_endpoint'))
    with (out/'inputs.sha256').open('x') as f:
        for p in files:
            print(sha256(p.read_bytes()).hexdigest(),p.relative_to(ROOT),sep='  ',file=f)
    start = perf_counter()
    rows,metrics = [],[]
    with ProcessPoolExecutor(max_workers=4) as pool:
        for batch,metric in pool.map(parent,[(out,g,prior) for g in groups.values()]):
            rows.extend(batch)
            metrics.append(metric)
            print(metric,flush=True)
    with (out/'episodes.csv').open('x',newline='') as f:
        writer = csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    info = dict(seconds=perf_counter()-start,parents=metrics,workers=4,slot_ms=SLOT,
                python=platform.python_version(),mujoco=mujoco.__version__,numpy=np.__version__)
    (out/'resources.json').write_text(json.dumps(info,indent=2))


if __name__=='__main__':
    run(Path(sys.argv[1]))
