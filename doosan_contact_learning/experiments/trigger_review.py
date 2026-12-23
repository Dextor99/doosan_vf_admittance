"""Paired trigger outcomes with fixed four-frame direction."""
import argparse
from collections import defaultdict
import csv
import json
from statistics import mean

import numpy as np

from contact_sim.paired_v54 import direction
from .direction_review import FACTORS, OBS, audit_menu, review_tables
from .peg_trigger import CFG, OLD, PROTOCOL, ROOT, RULES, grid, methods, previous

OUT = ROOT/'docs/evidence/trigger'


def audit(group,c,old,raw):
    first = next(iter(group.values()))
    frames = np.array([float(first[k]) for k in OBS]).reshape(4,6)
    # Independent check using the established moment gate, including exact thresholds.
    last = direction(frames,'moment').any()
    avg = frames.mean(axis=0,keepdims=True)
    filtered = direction(avg,'moment').any()
    avg[0,2] = frames[-1,2]
    rescue = last or direction(avg,'moment').any()
    expected = {k:'mean4' if x else 'vision' for k,x in zip(RULES,(last,filtered,rescue))}
    if c['batch']!='confirm' and expected['last'] not in old:
        raise ValueError('missing direction baseline')
    for method,r in group.items():
        if (r['sample_force_n']!=first['sample_force_n'] or
                not np.isfinite(float(r['sample_force_n'])) or float(r['sample_force_n'])<0 or
                r['reused']!=str(method in old)):
            raise ValueError('contact or reuse mismatch')
    actions = audit_menu(group,c,old,raw,methods)
    if {k:r['method'] for k,r in actions.items()}!=expected:
        raise ValueError('trigger mismatch')
    return actions


def compare(c,actions):
    base = actions['last']
    base_ok = base['reason']=='ok'
    active = base['method']=='mean4'
    for rule in RULES:
        r = actions[rule]
        ok = r['reason']=='ok'
        fire = r['method']=='mean4'
        both = base_ok and ok
        yield dict(parent=c['parent'],batch=c['batch'],**{k:c[k] for k in FACTORS},
                   rule=rule,method=r['method'],reason=r['reason'],completed=ok,
                   stop=r['reason'] in ('load','timeout'),fire=fire,added=fire and not active,
                   removed=active and not fire,no_contact=fire and float(r['sample_force_n'])==0,
                   small=c['camera_mm']<=1,miss=not active and not base_ok,
                   win=ok and not base_ok,loss=base_ok and not ok,both=both,
                   delta_ns=r['impulse_ns']-base['impulse_ns'] if both else '',
                   delta_s=r['time_s']-base['time_s'] if both else '')


def read(path,raw=None):
    groups = defaultdict(dict)
    with path.open() as f:
        for r in csv.DictReader(f):
            group = groups[r['parent']]
            if r['method'] in group:
                raise ValueError('duplicate branch')
            group[r['method']] = r
    expected = {c['parent']:c for c in grid(json.loads(CFG.read_bytes()))}
    _,old = previous()
    if groups.keys()!=expected.keys() or old.keys()!={n for n,c in expected.items() if c['batch']!='confirm'}:
        raise ValueError('grid mismatch')
    pairs = []
    for name,c in expected.items():
        actions = audit(groups[name],c,old.get(name,{}),raw)
        pairs.extend(compare(c,actions))
    return pairs


def summarize(pairs):
    bins = defaultdict(list)
    for r in pairs:
        key = r['batch'],r['rule']
        bins[key+('all','all')].append(r)
        for k in FACTORS:
            bins[key+(k,r[k])].append(r)
        for k in ('small','miss','added','removed'):
            if r[k]:
                bins[key+('subset',k)].append(r)
    rows = []
    for key,group in bins.items():
        row = dict(zip(('batch','rule','factor','level'),key),n=len(group))
        for k in ('completed','stop','fire','added','removed','no_contact','win','loss','both'):
            row[k] = sum(r[k] for r in group)
        for k in ('delta_ns','delta_s'):
            row[k] = mean(r[k] for r in group if r['both']) if row['both'] else ''
        rows.append(row)
    return rows


def review(export=None,raw=False):
    review_tables(export,raw,stage='peg_trigger',out=OUT,protocol=PROTOCOL,
                  prior=OLD,read=read,summarize=summarize)


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--export')
    parser.add_argument('--raw',action='store_true')
    review(**vars(parser.parse_args()))
