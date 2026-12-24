"""Read-only V5.4 archive replay through V6 decision inputs. No physics steps."""
import csv
import json
from collections import defaultdict
from dataclasses import asdict
from hashlib import sha256
from itertools import product
from pathlib import Path
import sys
import numpy as np
from contact_sim.observation_queue import Frame, project
from policy.recovery_baselines import choose, Rules, delay_quantile
from . import yaw_sequence as old
from .recovery_forks import split_view
from .v60_design import CONFIG, ROOT

BASE = ROOT/'docs/evidence/sequence'
STRICT = ROOT/'outputs/v60/20261224_e0_02/raw/conditions.csv'


def records(path):
    with path.open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def key(r):
    return int(r['cost']),r['view'],r['policy']


def require(ok, what):
    if not ok:
        raise ValueError(what)


def camera(tr, c, cam, sample, arrival, view, stage):
    x,y,yaw = map(float,old.observe(tr[sample],c,cam))
    if view not in ('xy','both'):
        x = y = None
    if view not in ('yaw','both'):
        yaw = None
    return Frame('vision',sample,sample,arrival,(x,y,yaw),stage)


def force(tr, err):
    zero = (tr[:100:5,8:14]+err[:20]).mean(axis=0)
    return [Frame('wrench',i//5,i,i+10,tuple(map(float,tr[i,8:14]+err[i//5]-zero)),'B')
            for i in range(1770,1790,5)]


def audit_parent(c, name, rows, strict, archive, rules, ages, cfg):
    require(set(rows)==set(product(old.COSTS,old.VIEWS,old.POLICIES)),name)
    with np.load(archive/(name+'.npz'),allow_pickle=False) as f:
        traces = {h:f[h] for h in f.files}
    for h,tr in traces.items():
        require(sha256(tr.tobytes()).hexdigest()==h,name)
    err = old.noise(dict(cfg,seed=c['seed']),c)
    cam = old.errors(c)
    checks, pairs = [], []
    first = traces[rows[60,'both','once']['digest']]
    start = camera(first,c,cam[0],1120,1180,'both','A')
    for k,r in rows.items():
        cost,view,policy = k
        tr = traces[r['digest']]
        require(len(tr)==int(r['time_ms']) and np.array_equal(tr[:1400],first[:1400]),name)
        require(strict[k]['digest']==r['digest'] and strict[k]['reason']==r['reason'],name)
        a = choose(policy,project([start],stage='A',now_ms=1400,deadline_ms=3800,max_age_ms=ages),rules)
        b = action = None
        frames = [start]
        sample = arrival = 0
        if a.kind == 'look':
            sample = 1480
        elif a.kind == 'probe' and len(tr)>1800:
            frames += force(tr,err)
            event = project(frames,stage='B',now_ms=1800,deadline_ms=3800,max_age_ms=ages)
            b = choose(policy,event,rules)
            require(abs(sum(v.values[2] for v in event.recent_wrench())/4-float(r['fz']))<1e-12,name)
            if b.kind=='retreat':
                sample = 2280
        if sample and r['reason']=='load' and len(tr)<=sample:
            sample = 0
        require(sample==int(r['sample'] or 0), (name,k,'sample'))
        if sample:
            arrival = sample+cost
            require(arrival==int(r['arrival']) and arrival<=len(tr),name)
            frames.append(camera(tr,c,cam[1],sample,arrival,view,'C'))
            event = project(frames,stage='C',now_ms=arrival,deadline_ms=3800,max_age_ms=ages)
            action = choose(policy,event,rules)
        delta = action.delta if action else (0.,0.,0.)
        require(np.allclose(delta,[float(r[x]) for x in ('dx','dy','turn')],atol=1e-12,rtol=0),
                (name,k,'delta'))
        require(bool(action and action.kind=='exit')==(r['reason']=='exit'),name)
        checks.append(dict(parent=name,cost=cost,view=view,policy=policy,A=a.kind,
                           B=b.kind if b else '',C=action.kind if action else '',
                           sample=sample,arrival=arrival,dx=delta[0],dy=delta[1],turn=delta[2]))
    for cost in old.COSTS:
        keys = [(cost,'both','once'),(cost,'none','retry'),(cost,'both','retry')]
        _,w,v = [rows[k] for k in keys]
        tw,tv = (traces[r['digest']] for r in (w,v))
        sample,arrival = int(v['sample'] or 0),int(v['arrival'] or 0)
        require((w['sample'],w['arrival'])==(v['sample'],v['arrival']),name)
        if sample:
            require(np.array_equal(tw[:arrival],tv[:arrival]),(name,'W/V prefix'))
            frames = [start,*force(tv,err),camera(tv,c,cam[1],sample,arrival,'both','C')]
            forks = split_view(frames,arrival,3800,ages,rules)
            require(forks==split_view(frames,arrival,3800,ages,rules,reverse=True),name)
            for method,r in [('W',w),('retry',v)]:
                require(np.allclose(forks[method][1].delta,[float(r[x]) for x in ('dx','dy','turn')],
                                    rtol=0,atol=1e-12),name)
        else:
            require(w['digest']==v['digest'],name)
        pair = dict(parent=name,cost=cost,arrival=arrival,
                    changed=int(w['digest']!=v['digest']),v_reason=v['reason'],
                    prefix=sha256(tv[:arrival].tobytes()).hexdigest() if arrival else v['digest'])
        for field in ('recorded_ok','strict_ok'):
            for tag,k in zip('DWV',keys):
                pair[field+'_'+tag] = int(strict[k][field])
        pairs.append(pair)
    return checks,pairs


def run(out):
    out.mkdir(parents=True,exist_ok=False)
    cfg = json.loads(old.CFG.read_text())
    ages = json.loads(CONFIG.read_text())['max_age_ms']
    archive = ROOT/'outputs/yaw_sequence'/json.loads((BASE/'index.json').read_text())['run']
    groups, strict = defaultdict(dict),defaultdict(dict)
    for path,target in [(BASE/'episodes.csv',groups),(STRICT,strict)]:
        for r in records(path):
            require(key(r) not in target[r['parent']],'duplicate')
            target[r['parent']][key(r)] = r
    # Historical high-view delays, one per parent and assigned latency level.
    delays = [int(r['arrival'])-int(r['sample']) for g in groups.values()
              for (_,view,p),r in g.items() if p=='look' and view=='both']
    rules = Rules(delay_quantile(delays))
    checks,pairs = [],[]
    for c in old.design(cfg):
        for shift in (0,1,-1):
            name = old.identity(c,shift)
            a,b = audit_parent(c,name,groups[name],strict[name],archive,rules,ages,cfg)
            checks.extend(a)
            pairs.extend(b)
    require(len(checks)==9216 and len(groups)==len(strict)==288,'archive size')
    for filename,data in [('decisions',checks),('pairs',pairs)]:
        with (out/(filename+'.csv')).open('x',newline='') as f:
            w = csv.DictWriter(f,fieldnames=list(data[0]))
            w.writeheader()
            w.writerows(data)
    summary = dict(rules=asdict(rules),ages=ages,history_n=len(delays),checks=len(checks),groups=[])
    for cost,field in product(old.COSTS,('recorded_ok','strict_ok')):
        subset = [p for p in pairs if p['cost']==cost]
        d,w,v = np.array([[p[field+'_'+k] for k in 'DWV'] for p in subset]).T
        summary['groups'].append(dict(cost=cost,endpoint=field,n=len(subset),
            revisits=sum(bool(p['arrival']) for p in subset),changed=sum(p['changed'] for p in subset),
            D=int(d.sum()),W=int(w.sum()),V=int(v.sum()),dw_flips=int((d!=w).sum()),
            v_timeout=sum(p['v_reason']=='timeout' for p in subset),rescued=int((v>w).sum()),lost=int((v<w).sum()),
            wait_and_motion=int((w-d).sum()),image=int((v-w).sum())))
    slow = {p['parent']:p for p in pairs if p['cost']==240}
    gained = [p for p in pairs if p['cost']==60 and p['strict_ok_V']>p['strict_ok_W']]
    summary['fast_gains_slow_timeouts'] = sum(slow[p['parent']]['v_reason']=='timeout' for p in gained)
    result = json.dumps(summary,indent=2)
    (out/'summary.json').write_text(result+'\n')
    print(result)


if __name__ == '__main__':
    run(Path(sys.argv[1]))
