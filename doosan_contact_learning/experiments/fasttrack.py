"""One-pass FastTrack development simulation. Excludes discovery parents and holdouts."""
import sys
import json
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from hashlib import sha256
from dataclasses import asdict
from time import perf_counter
import numpy as np
import mujoco
from policy.fasttrack import Prefix, stratum, margin
from .v60_b04_audit import history_rules, intervention, table, dump
from .v60_pilot import ROOT, CONFIG, old, matrix, make_case, execute, RecoveryWorld, require, choose
from .v60_pilot_review import passed

EXTRA = ('high_prop','probe_prop')
WORK = ROOT/'docs/V60/work'


def groups():
    result = defaultdict(list)
    for row in matrix(json.loads(CONFIG.read_text())):
        if row['pilot']:
            continue
        result[row['parent']].append({k:str(v) for k,v in row.items()})
    require(len(result)==136 and all(len(g)==36 for g in result.values()),'plan')
    return result


def expand(rows):
    expanded = list(rows)
    expanded.extend(dict(r,budget_ms='5000') for r in rows if r['budget_ms']=='4200')
    extra = [dict(r,policy=p) for r in expanded if r['policy']=='B5' for p in EXTRA]
    return expanded+extra


def prefix(w):
    # Controller observation and encoder following error, no slot pose or hidden offsets.
    obs = old.observe(w.tr[1120],w.c,w.cam[0])
    err = w.post[1399]*[1000,1000,1000,1]-w.tr[1399,4:8]
    return Prefix(tuple(map(float,obs)),(float(err[0]),float(err[1]),float(np.degrees(err[3]))))


def worker(job):
    out,rows = job
    name = rows[0]['parent']
    cfg = json.loads(old.CFG.read_text())
    rules = history_rules()
    ages = json.loads(CONFIG.read_text())['max_age_ms']
    w = RecoveryWorld(cfg,make_case(rows[0]),int(rows[0]['shift_mm']))
    obs = prefix(w)
    outcomes,events,traces = [],[],{}
    for row in expand(rows):
        method = row['policy']
        fn = intervention(method) if method in EXTRA else choose
        r,log,raw = execute(w,row,rules,ages,decision_fn=fn)
        require(passed(raw,r,w.ctl)==(r['reason']=='ok'),(name,method,'score'))
        require(np.array_equal(raw[:1400,:19],w.prefix[0]),'shared prefix')
        r.update(peak_nm=float(np.linalg.norm(raw[:,11:14],axis=1).max()),
                 margin_mm=margin(obs),layer=stratum(obs))
        outcomes.append(r)
        events.append(log)
        traces[r['digest']] = raw
    index = {(r['budget_ms'],r['revisit_latency_ms'],r['policy']):r for r in outcomes}
    require(len(index)==64,'conditions')
    for (b,t,p),r in index.items():
        if p=='B5':
            target = 'high_prop' if r['A']=='look' else 'probe_prop'
            require(index[b,t,target]['digest']==r['digest'],'B5 continuation')
        if p=='retry':
            blind = index[b,t,'W']
            cut = r['arrival']+5 if r['arrival'] else r['elapsed_ms']
            require(r['arrival']==blind['arrival'] and np.array_equal(
                traces[r['digest']][:cut],traces[blind['digest']][:cut]),'W/V')
        if b=='4200':
            require(r['digest']==index['5000',t,p]['digest'],'loose budget')
    np.savez_compressed(out/(name+'.npz'),**traces)
    dump(out/(name+'.json'),dict(prefix=asdict(obs),events=events,rows=outcomes,
        dt=w.m.opt.timestep,friction=w.m.geom_friction[0].tolist(),
        solref=w.m.geom_solref[0].tolist(),solimp=w.m.geom_solimp[0].tolist()))
    return outcomes


def run(out):
    plan = groups()
    out.mkdir(parents=True,exist_ok=False)
    paths = [CONFIG,old.CFG,WORK/'fasttrack_scope.md',WORK/'fasttrack_theory.md',
             WORK.parent/'Doosan_V60_FastTrack.md',ROOT/'docs/evidence/sequence/episodes.csv']
    for folder in ['experiments','policy','contact_sim','tests']:
        paths += sorted((ROOT/folder).glob('*.py'))
    paths.append(WORK.parent/'Doosan_V60_Research_Kit/audit_doosan_v54.py')
    with (out/'inputs.sha256').open('x') as f:
        for path in paths:
            print(sha256(path.read_bytes()).hexdigest(),path.relative_to(ROOT),sep='  ',file=f)
    dump(out/'settings.json',dict(rules=asdict(history_rules()),workers=8,slot_ms=5,
        mujoco=mujoco.__version__,numpy=np.__version__,python=sys.version))
    table(out/'plan.csv',[r for g in plan.values() for r in expand(g)])
    start = perf_counter()
    rows = []
    with ProcessPoolExecutor(max_workers=8) as pool:
        for i,part in enumerate(pool.map(worker,[(out,g) for g in plan.values()]),1):
            rows.extend(part)
            if i%8==0:
                print(i,'/ 136',round(perf_counter()-start,1),'s',flush=True)
    table(out/'episodes.csv',rows)
    dump(out/'runtime.json',dict(seconds=perf_counter()-start,rows=len(rows)))


if __name__=='__main__':
    run(Path(sys.argv[1]))
