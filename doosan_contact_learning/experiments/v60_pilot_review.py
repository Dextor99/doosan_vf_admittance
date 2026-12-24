"""Independent raw checks and paired B04 summaries. No dynamics."""
from collections import Counter, defaultdict
from hashlib import sha256
import json
from pathlib import Path
import sys
import numpy as np
from docs.V60.Doosan_V60_Research_Kit.audit_doosan_v54 import excess
from .v60_pilot import SLOT, LOOSE, pilot, records, require, make_case


def passed(raw, r, cfg):
    # Independent angular support, using post-integration state at elapsed ms.
    n = len(raw)
    require(n==int(r['elapsed_ms']) and raw.shape==(n,24) and np.isfinite(raw).all(),'trace')
    require(sha256(raw.tobytes()).hexdigest()==r['digest'],'digest')
    budget,end = int(r['budget_ms']),int(r['end_ms'])
    require(n<=budget,'deadline')
    c = make_case(r)
    np.testing.assert_allclose(raw[:-1,19:23],raw[1:,:4]*[1000,1000,1000,1]+
                               [c['error_x'],c['error_y'],0,c['yaw']],rtol=0,atol=1e-10)
    require(np.array_equal(raw[:,15],raw[:,23]),'release column')
    load = ((np.linalg.norm(raw[:,8:11],axis=1)>cfg['max_n']) |
            (np.linalg.norm(raw[:,11:14],axis=1)>cfg['max_nm']))
    require(not load[:-1].any() and load[-1]==(r['stop']=='load'),'load priority')
    if r['stop']=='timeout':
        require(n==budget,'early timeout')
    x,y,z,theta,free = raw[:,19:].T
    active = z < -1
    legal = not active.any() or excess(x[active],y[active],theta[active]).max()<=1e-9
    return bool(not r['stop'] and end>0 and n==end+300 and legal
                and (z[end:]<=-9).all() and (np.hypot(x[end:],y[end:])<=2).all()
                and not free[:end+150].any() and (free[-150:]==1).all())


def review(root, *, plan=None):
    rows = records(root/'episodes.csv')
    groups = pilot() if plan is None else pilot(plan)
    expected = [r for g in groups.values() for r in g]
    require([{k:r[k] for k in expected[0]} for r in rows]==expected,'plan mismatch')
    timed,stats,pairs = [],defaultdict(Counter),defaultdict(Counter)
    action_flips = []
    for name,plan in groups.items():
        data = json.loads((root/(name+'.json')).read_text())
        require([x['row'] for x in data['log']]==plan,'events')
        require(data['params']['dt']==.001,'step')
        with np.load(root/(name+'.npz'),allow_pickle=False) as f:
            traces = {k:f[k] for k in f.files}
        table,logs = {},{}
        for r,item in zip([r for r in rows if r['parent']==name],data['log']):
            budget,delay,method = int(r['budget_ms']),int(r['revisit_latency_ms']),r['policy']
            raw = traces[r['digest']]
            ok = passed(raw,r,data['params']['controller'])
            require(ok==(r['reason']=='ok'),(name,method,'endpoint'))
            for e in item['events']:
                timed.append(e['cpu_wall_ms'])
                require(e['commit'] is None or e['commit']==e['use']+SLOT,'submit')
                for frame in e['readings']:
                    require(frame['sample_ms']<=frame['arrival_ms']<=e['use'],'future')
                    require(not (method=='W' and frame['source']=='vision' and
                                 frame['stage']=='C'),'mask')
            if int(r['arrival']):
                require(int(r['arrival'])==int(r['sample'])+delay,'arrival')
            if method in ('B4','B5'):
                require(r['A']==('look' if budget<3875 else 'probe'),'reservation')
            if r['B']=='retreat' and r['C']=='correct':
                require(not ok or int(r['elapsed_ms'])==3630+delay+3*SLOT,'full chain')
                require(not (budget==3800 and delay==240 and ok),'timing prediction')
            logs[budget,delay,method] = item['events']
            table[budget,delay,method] = (raw,r,ok)
            stats[budget,delay,method][r['reason']] += 1
        base = next(iter(table.values()))[0]
        for (budget,delay,method),(raw,r,ok) in table.items():
            require(np.array_equal(base[:1400],raw[:1400]),'A fork')
            long,rl,ol = table[LOOSE,delay,method]
            if method in ('once','retry','look','W') or budget==4200:
                require(np.array_equal(long[:len(raw)],raw),'loose prefix')
                if r['reason']!='timeout':
                    require(np.array_equal(long,raw),'unexplained budget change')
            if method=='B4':
                alt,r5,o5 = table[budget,delay,'B5']
                e4,e5 = [logs[budget,delay,m] for m in ('B4','B5')]
                def signature(events):
                    return [(e['stage'],e['use'],e['commit'],e['readings']) for e in events]
                require(signature(e4)==signature(e5),'B4/B5 observations')
                cut = int(r['arrival'])+SLOT if int(r['arrival']) else max(len(raw),len(alt))
                require(np.array_equal(raw[:cut],alt[:cut]),'B4/B5 prefix')
                if ok != o5:
                    action_flips.append(dict(parent=name,budget=budget,delay=delay,
                                             B4=r['reason'],B5=r5['reason'],
                                             delta4=e4[-1]['delta'],delta5=e5[-1]['delta']))
            if method!='retry':
                continue
            blind,rw,ow = table[budget,delay,'W']
            od = table[budget,delay,'once'][2]
            require(r['arrival']==rw['arrival'],'W/V timing')
            cut = int(r['arrival'])+SLOT if int(r['arrival']) else max(len(raw),len(blind))
            require(np.array_equal(raw[:cut],blind[:cut]),'W/V prefix')
            pairs[budget,delay].update(dict(D=int(od),W=int(ow),V=int(ok),
                rescued=int(ok and not ow),lost=int(ow and not ok),
                revisit=int(bool(int(r['arrival']))),correct=int(r['C']=='correct'),
                timeout_to_ok=int(r['reason']=='timeout' and ol),
                timeout_to_failure=int(r['reason']=='timeout' and not ol)))
    result = dict(action_flips=action_flips,n=len(rows),parents=len(groups),decisions=len(timed),
                  wall_ms_p50_p95_p99_max=np.percentile(timed,[50,95,99,100]).tolist(),
                  overrun=sum(t>SLOT for t in timed),
                  distinct=len({r['digest'] for r in rows}),
                  pairs=[dict(budget=b,delay=d,**v) for (b,d),v in sorted(pairs.items())],
                  strata=[dict(budget=b,delay=d,policy=p,**v) for (b,d,p),v in sorted(stats.items())])
    return result


if __name__=='__main__':
    print(json.dumps(review(Path(sys.argv[1])),indent=2))
