"""Cross-fit on development families only. Reuse verified route outcomes."""
from collections import defaultdict
from dataclasses import asdict
from pathlib import Path
from statistics import mean
from time import perf_counter
import json
import sys
from contact_sim.observation_queue import Decision, Reading
from policy.fasttrack import Prefix, select, fit, stratum
from .fasttrack import EXTRA, history_rules, groups, expand, require, dump, table, WORK
from .v60_replay import records


def discovery():
    rows = records(WORK/'b04_evidence/diagnostics.csv')
    pairs = defaultdict(dict)
    for r in rows:
        if r['mode'] in EXTRA and r['budget_ms']!='5000':
            pairs[r['parent'],r['budget_ms'],r['revisit_latency_ms']][r['mode']] = r
    require(len(pairs)==48,'discovery pairs')
    totals = []
    for (_,b,_),g in pairs.items():
        a,p = (g[k] for k in EXTRA)
        require(a['reason']=='ok','reference failure')
        h = int(a['elapsed_ms'])
        best = min(h,int(p['elapsed_ms'])) if p['reason']=='ok' else h
        totals.append((h,best,best if int(b)>=3885 else h))
    return [mean(col) for col in zip(*totals)]


def event(log,budget):
    readings = tuple(Reading(**dict(v,values=tuple(v['values']))) for v in log['readings'])
    return Decision(log['stage'],log['use'],budget-log['use']-5,readings)


def compare(root,out):
    out.mkdir(parents=True,exist_ok=False)
    rows = records(root/'episodes.csv')
    plan = [r for g in groups().values() for r in expand(g)]
    require([{k:r[k] for k in plan[0]} for r in rows]==plan,'plan drift')
    index = defaultdict(dict)
    for r in rows:
        index[r['parent'],int(r['budget_ms']),int(r['revisit_latency_ms'])][r['policy']] = r
    rules = history_rules()
    models = {}
    for family in sorted({r['family'] for r in rows}):
        train = defaultdict(list)
        for (_,budget,_),methods in index.items():
            h,p = (methods[k] for k in EXTRA)
            if h['family']!=family and budget==4200:
                train[h['layer']].append((h,p))
        models[family] = {k:fit(v) for k,v in train.items()}
    dump(out/'models.json',models)
    result,paired = [],[]
    for name in groups():
        data = json.loads((root/(name+'.json')).read_text())
        obs = Prefix(**data['prefix'])
        logs = {(int(r['budget_ms']),int(r['revisit_latency_ms']),r['policy']):events
                for r,events in zip(data['rows'],data['events'])}
        family = data['rows'][0]['family']
        model = models[family]
        for b,t in [(b,t) for b in (3600,3800,4200,5000) for t in (60,240)]:
            source = index[name,b,t]
            first = event(logs[b,t,'high_prop'][0],b)
            start = perf_counter()
            decision = select(first,obs,model,rules)
            cost = 1000*(perf_counter()-start)
            require(decision.kind in ('look','probe'),'unexpected exit')
            mode = EXTRA[int(decision.kind=='probe')]
            chosen = source[mode]
            require(stratum(obs)==chosen['layer'],'layer')
            for item in logs[b,t,mode]:
                action = select(event(item,b),obs,model,rules)
                require(action.kind==item['kind'] and tuple(item['delta'])==action.delta,'continuation')
            methods = dict(A=source['high_prop'],B=source['B5'],C=chosen,
                           direct=source['once'],probe=source['probe_prop'])
            for k,r in methods.items():
                result.append(dict(r,method=k,decision=decision.reason if k=='C' else '',
                                   route_ms=cost if k=='C' else ''))
            for k in ('A','B'):
                ref = methods[k]
                paired.append(dict(parent=name,family=family,budget=b,delay=t,reference=k,
                    different=int(ref['A']!=decision.kind),layer=chosen['layer'],
                    reference_ok=int(ref['reason']=='ok'),candidate_ok=int(chosen['reason']=='ok'),
                    time_diff=int(chosen['elapsed_ms'])-int(ref['elapsed_ms']),
                    both_ok=int(ref['reason']==chosen['reason']=='ok')))
    table(out/'methods.csv',result)
    table(out/'pairs.csv',paired)
    dump(out/'discovery.json',discovery())


if __name__=='__main__':
    compare(Path(sys.argv[1]),Path(sys.argv[2]))
