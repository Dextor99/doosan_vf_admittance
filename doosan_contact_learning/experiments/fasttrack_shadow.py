"""Offline decision replay from logged measurements. No simulator or device libraries."""
from collections import Counter
import csv
import json
from pathlib import Path
import sys
from contact_sim.observation_queue import Frame, project
from policy.fasttrack import Prefix, SLOT, select
from policy.recovery_baselines import Rules


def replay(obs, model, rules, budget, ages, logs):
    """Fail closed on an invalid record. Return labels for audit only."""
    last = -1
    sequence = []
    for record in logs:
        stage,use = record['stage'],record['use']
        if use <= last or use+SLOT > budget or stage not in ('A','B','C'):
            raise ValueError('clock or phase')
        if not sequence and stage!='A':
            raise ValueError('missing start')
        if sequence and {'probe':'B','look':'C','retreat':'C'}.get(sequence[-1])!=stage:
            raise ValueError('unexpected transition')
        frames = []
        for j,r in enumerate(record['readings']):
            if r['arrival_ms']>use:
                raise ValueError('future reading')
            frames.append(Frame(r['source'],j,r['sample_ms'],r['arrival_ms'],
                                tuple(r['values']),r['stage']))
        event = project(frames,stage=stage,now_ms=use,deadline_ms=budget-SLOT,max_age_ms=ages)
        if not event or len(event.readings)!=len(frames):
            raise ValueError('unavailable reading')
        if stage=='A' and (len(frames)!=1 or frames[0].source!='vision'
                           or tuple(obs.vision)!=frames[0].values):
            raise ValueError('prefix does not match camera')
        if stage=='B' and not event.recent_wrench():
            raise ValueError('missing force history')
        if stage=='C' and not any(f.source=='vision' and f.stage=='C' for f in frames):
            raise ValueError('missing second image')
        label = select(event,obs,model,rules)
        if record['commit'] is None:
            if record is not logs[-1]:
                raise ValueError('event after stop')
            return sequence+['stopped']
        if record['commit']!=use+SLOT or label.kind!=record['kind'] or label.delta!=tuple(record['delta']):
            raise ValueError('decision or commit mismatch')
        sequence.append(label.kind)
        last = record['commit']
    if not sequence:
        raise ValueError('empty record')
    return sequence


def audit(root):
    models = json.loads((root/'analysis/models.json').read_text())
    rules = Rules(**json.loads((root/'settings.json').read_text())['rules'])
    ages = json.loads(Path('configs/recovery_v60.json').read_text())['max_age_ms']
    with (root/'analysis/methods.csv').open() as f:
        cases = [r for r in csv.DictReader(f) if r['method']=='C']
    histories,counts = {},Counter()
    name = None
    for row in cases:
        if row['parent']!=name:
            name = row['parent']
            data = json.loads((root/(name+'.json')).read_text())
            events = {(r['budget_ms'],r['revisit_latency_ms'],r['policy']):seq
                      for r,seq in zip(data['rows'],data['events'])}
        b,t,p = (row[k] for k in ('budget_ms','revisit_latency_ms','policy'))
        seq = events[b,t,p]
        obs = Prefix(**data['prefix'])
        labels = replay(obs,models[row['family']],rules,int(b),ages,seq)
        if labels[-1] in ('probe','look','retreat','stopped') and not row['stop']:
            raise ValueError('incomplete event log')
        if histories.setdefault((name,b),labels[0])!=labels[0]:
            raise ValueError('route depended on future latency')
        counts[labels[0]] += 1
    if len(histories)!=544 or len(cases)!=1088:
        raise ValueError('incomplete C replay')
    return dict(cases=len(cases),matched_latency_pairs=len(histories),routes=counts)


if __name__=='__main__':
    print(json.dumps(audit(Path(sys.argv[1])),indent=2))
