"""Read-only pairing checks for either the compact tables or a local B04 rerun."""
from collections import Counter
import csv
import json
from pathlib import Path
from statistics import mean
import sys

BASE = ('once', 'look', 'W', 'retry', 'B4', 'B5')
EXTRA = ('high_prop', 'probe_prop')
CROSS = ('44', '45', '54', '55')
CONTROL = ('visible_hold', 'neutral_200', 'wait_only')
BUDGETS = (3600, 3800, 4200, 5000)
EVIDENCE = Path(__file__).resolve().parents[1]/'docs/V60/work/b04_evidence'


def read(file):
    with file.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def ensure(ok, name):
    if not ok:
        raise ValueError(name)


def stats(items):
    return dict(n=len(items), ok=sum(i['reason'] == 'ok' for i in items),
                reasons=dict(Counter(r['reason'] for r in items)),
                **{k: round(mean(float(i[k]) for i in items), 6)
                   for k in ('elapsed_ms', 'peak_n', 'impulse_ns')})


def summary(root):
    original = read(root/'pilot/episodes.csv')
    probes = read(root/'diagnostics.csv')
    groups = {}
    for r in original + probes:
        k = r['parent'], int(r['budget_ms']), int(r['revisit_latency_ms'])
        g = groups.setdefault(k, {})
        m = r.get('mode', r.get('policy'))
        ensure(m not in g and m is not None, 'duplicate')
        g[m] = r
    parents = {k[0] for k in groups}
    ensure(len(parents) == 8 and set(groups) ==
           {(p, b, d) for p in parents for b in BUDGETS for d in (60, 240)}, 'parent cells')
    flip, active = [], []
    for k, g in groups.items():
        required = set(BASE + EXTRA)
        if g['retry']['C']:
            active.append(k)
            required.update(CONTROL)
            ensure(g['visible_hold']['digest'] == g['W']['digest'], 'W mismatch')
        if (g['B4']['reason'] == 'ok') != (g['B5']['reason'] == 'ok'):
            flip.append(k)
            required.update(CROSS)
            for m in ('4', '5'):
                ensure(g[m+m]['digest'] == g['B'+m]['digest'], 'cross corner')
            for c in CROSS:
                ensure(all(g[c][a] == g[c[0]*2][a] for a in ('dx', 'dy')) and
                       g[c]['turn_deg'] == g[c[1]*2]['turn_deg'], 'mixed action')
            ensure(len({g[c]['commit_ms'] for c in CROSS}) == 1, 'different submission')
        ensure(set(g) == required, ('methods', k))
    gaps = read(root/'static_gaps.csv')
    ensure(len(gaps) == len({i['group'] for i in gaps}) == 96, 'triples')
    def bucket(keys):
        return {m: stats([groups[k][m] for k in keys]) for m in BASE+EXTRA}
    aggregate = {'planned': bucket([k for k in groups if k[1] != 5000]),
                 'all': bucket(list(groups))}
    strata = [dict(budget_ms=b, latency_ms=d, methods=bucket([k for k in groups if k[1:] == (b,d)]))
              for b in BUDGETS for d in (60, 240)]
    return dict(parents=sorted(parents), baseline_rows=len(original),
                unique_baseline_traces=len({r['digest'] for r in original}),
                diagnostic_rows=len(probes), aggregate=aggregate,
                active={m: stats([groups[k][m] for k in active])
                        for m in ('once', 'retry', 'W')+CONTROL},
                cross={p: {m: stats([groups[k][m] for k in flip if k[0] == p]) for m in CROSS}
                       for p in sorted({k[0] for k in flip})},
                triples=dict(n=len(gaps), nonidentical=sum(float(i['radius_nm'])>0 for i in gaps),
                             oracle_improves=sum(float(i['gap_state'])>1e-7 for i in gaps),
                             max_abs_gap=max(abs(float(i['gap_state'])) for i in gaps)),
                strata=strata)


if __name__ == '__main__':
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else EVIDENCE
    print(json.dumps(summary(path), indent=2, ensure_ascii=False, allow_nan=False))
