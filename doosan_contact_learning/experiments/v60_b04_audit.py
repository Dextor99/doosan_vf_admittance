"""Reconstruct B04 from tracked inputs, then perform paired offline diagnostics.

Run from doosan_contact_learning. No device access. New run IDs only.
"""
import argparse
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
import csv
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from contact_sim.recovery_world import RecoveryWorld
from policy.recovery_baselines import Action, Rules, choose, delay_quantile
from . import v60_pilot as pilot
from .independent_endpoint import nominal_d
from .v60_design import ROOT, CONFIG, register
from .v60_pilot_review import passed, review
from .v60_replay import BASE, records, require

TRIPLES = ROOT / 'outputs/v60/20261224_static_01/probe_groups.csv'
FIELDS = ('parent', 'budget_ms', 'revisit_latency_ms')
METRICS = ('reason', 'elapsed_ms', 'peak_n', 'impulse_ns', 'digest')


def dump(path, obj):
    with path.open('x') as f:
        json.dump(obj, f, ensure_ascii=False, allow_nan=False, indent=2)
        f.write('\n')


def table(path, rows):
    with path.open('x', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def history_rules():
    history = [r for r in records(BASE / 'episodes.csv')
               if r['policy'] == 'look' and r['view'] == 'both']
    keys = {(r['parent'], r['cost']) for r in history}
    require(len(history) == len(keys) == 576, 'look/both history')
    delays = [int(r['arrival']) - int(r['sample']) for r in history]
    require(Counter(delays) == {60: 288, 240: 288}, 'latency schedule')
    return Rules(delay_quantile(delays))


def static_gaps(rows):
    """Compare blind, exact moment and full-state worst costs inside each triple."""
    groups = defaultdict(dict)
    for r in rows:
        members = r['members'].split(',')
        group = members[0].rsplit('_', 1)[0]
        subset = frozenset(members)
        require(len(subset) == len(members) == int(r['size']), 'members')
        require(all(m.rsplit('_', 1)[0] == group for m in subset), 'mixed family')
        require(subset not in groups[group], 'duplicate subset')
        rho, cost = float(r['moment_box_radius_nm']), float(r['proxy_beta'])
        require(np.isfinite([rho, cost]).all() and rho >= 0 and cost >= 1, 'proxy')
        require(len(subset) > 1 or rho == 0, 'singleton radius')
        groups[group][subset] = (rho, cost)
    result = []
    for key, g in sorted(groups.items()):
        full = frozenset(key + '_' + s for s in ('-1', '0', '1'))
        require(len(g) == 7 and all(s <= full for s in g), 'incomplete triple')
        rad, blind = g[full]
        state = max(v for s, (_, v) in g.items() if len(s) == 1)
        moment = max(v for r, v in g.values() if r == 0)
        require(state <= moment + 1e-7 and moment <= blind + 1e-7, 'nonmonotone costs')
        result.append(dict(group=key, radius_nm=rad, blind=blind, moment=moment,
                           state=state, gap_state=blind-state, gap_moment=blind-moment))
    return result


def intervention(mode):
    """Selector uses only the same observed Decision as B4/B5."""
    def select(policy, event, rules):
        if mode in ('44', '45', '54', '55'):
            a4 = choose('B4', event, rules)
            a5 = choose('B5', event, rules)
            if event.stage != 'C':
                require(a4 == a5, 'route mismatch')
                return a4
            require(a4.kind == a5.kind == 'correct', 'expected two correction actions')
            d = {'4': a4.delta, '5': a5.delta}
            return Action('correct', 'cross', d[mode[0]][:2] + d[mode[1]][2:])
        if mode in ('high_prop', 'probe_prop'):
            if event.stage == 'C':
                return choose('B5', event, rules)
            return choose('look' if mode == 'high_prop' else 'retry', event, rules)
        require(mode in ('visible_hold', 'neutral_200'), 'unknown intervention')
        if event.stage == 'C':
            require(any(r.stage == 'C' and r.source == 'vision' for r in event.readings),
                    'missing visible image')
            return Action('hold' if mode == 'visible_hold' else 'correct', mode)
        return choose('retry', event, rules)
    return select


def wait_only(world, budget, cut):
    """Ex-post control: stay high until the observed retry submission, no probe."""
    world.branch(budget)
    require(world.i <= cut < budget, 'wait window')
    world.hold(cut-world.i)
    require(not world.stop and world.i == cut, 'unexpected stop during wait')
    end = world.insert()
    truth = world.truth()
    raw = np.column_stack((world.tr[:world.i], truth))
    force = np.linalg.norm(raw[:, 8:11], axis=1)
    return dict(reason=nominal_d(truth, end, budget, stop=world.stop),
                elapsed_ms=world.i, end_ms=end, stop=world.stop,
                peak_n=float(force.max()), impulse_ns=float(force.sum()*.001),
                digest=sha256(raw.tobytes()).hexdigest()), raw


def key(row):
    return tuple(row[k] for k in FIELDS)


def diagnostics(job):
    folder, name, rows = job
    src = folder / 'pilot'
    log = json.loads((src / (name+'.json')).read_text())
    params = log['params']
    rules = Rules(**params['rules'])
    world = RecoveryWorld(json.loads(pilot.old.CFG.read_text()),
                          pilot.make_case(rows[0]), int(rows[0]['shift_mm']))
    runs = defaultdict(dict)
    for r, event in zip(rows, log['log'], strict=True):
        runs[key(r)][r['policy']] = r, event['events']
    require(len(runs) == 8, 'strata count')
    audit, traces, actions = [], {}, []
    with np.load(src/(name+'.npz'), allow_pickle=False) as archive:
        for k, group in runs.items():
            r4, e4 = group['B4']
            r5, _ = group['B5']
            rv, ev = group['retry']
            methods = ['high_prop', 'probe_prop']
            flip = (r4['reason'] == 'ok') != (r5['reason'] == 'ok')
            if flip:
                methods.extend(('44', '45', '54', '55'))
            if rv['C']:
                require(rv['C'] == 'correct', 'unexpected retry action')
                methods.extend(('wait_only', 'visible_hold', 'neutral_200'))
            for mode in methods:
                fixed = mode in ('44', '45', '54', '55')
                ref, events = (r4, e4) if fixed else (rv, ev)
                cut = events[-1]['commit']
                if mode == 'wait_only':
                    result, raw = wait_only(world, int(k[1]), cut)
                    log_events = []
                else:
                    result, log_events, raw = pilot.execute(
                        world, ref, rules, params['ages'], decision_fn=intervention(mode))
                ok = passed(raw, dict(ref, **result), params['controller'])
                require(ok == (result['reason'] == 'ok'), 'independent endpoint')
                if fixed or mode in ('visible_hold', 'neutral_200'):
                    def signature(seq):
                        return [(e['stage'], e['use'], e['commit'], json.dumps(e['readings'], sort_keys=True)) for e in seq]
                    require(signature(log_events) == signature(events), 'decision history')
                    np.testing.assert_array_equal(raw[:cut], archive[ref['digest']][:cut])
                if mode == 'wait_only':
                    np.testing.assert_array_equal(raw[:1400], archive[rv['digest']][:1400])
                control = {'44': 'B4', '55': 'B5', 'visible_hold': 'W'}.get(mode)
                if mode == ('high_prop' if r5['A'] == 'look' else 'probe_prop'):
                    control = 'B5'
                if control:
                    require(result['digest'] == group[control][0]['digest'], 'reference mismatch')
                delta = log_events[-1]['delta'] if log_events else (0., 0., 0.)
                item = dict(zip(FIELDS, k))
                item.update(mode=mode, commit_ms=(log_events[-1]['commit'] if log_events else cut),
                            dx=delta[0], dy=delta[1], turn_deg=delta[2],
                            **{f: result[f] for f in METRICS})
                audit.append(item)
                traces[result['digest']] = raw
                actions.append(dict(row=item, events=log_events))
    np.savez_compressed(folder/(name+'.npz'), **traces)
    dump(folder/(name+'.json'), actions)
    return audit


def run(out):
    out = out.resolve()
    require(out.parent == (ROOT/'outputs/v60').resolve(), 'use outputs/v60/NEW_ID')
    out.mkdir(parents=True, exist_ok=False)
    register(out/'plan')
    plan, prior = out/'plan/planned.csv', out/'reconstructed.json'
    dump(prior, dict(source='Reconstructed from tracked look/both history and Rules',
                     rules=asdict(history_rules())))
    static = static_gaps(records(TRIPLES))
    require(len(static) == 96, 'old triples')
    table(out/'static_gaps.csv', static)
    pilot.run(out/'pilot', plan=plan, prior=prior)
    result = review(out/'pilot', plan=plan)
    dump(out/'pilot/verified.json', result)
    groups = defaultdict(list)
    for row in records(out/'pilot/episodes.csv'):
        groups[row['parent']].append(row)
    with ProcessPoolExecutor(max_workers=4) as pool:
        batches = list(pool.map(diagnostics, [(out, n, g) for n, g in groups.items()]))
    rows = [r for batch in batches for r in batch]
    table(out/'diagnostics.csv', rows)
    table(out/'cross.csv', [r for r in rows if r['mode'] in ('44', '45', '54', '55')])
    counts = Counter((r['mode'], r['reason']) for r in rows)
    print('baseline:', result['n'], result['distinct'], result['decisions'])
    print('diagnostic cells:', len(rows), sorted(counts.items()))
    inputs = [Path(__file__), TRIPLES, BASE/'episodes.csv', ROOT/'experiments/v60_pilot_review.py',
              ROOT/'docs/V60/work/B04_audit_protocol.md', ROOT/'docs/V60/Doosan_V60_Research_Kit/audit_doosan_v54.py']
    with (out/'audit_inputs.sha256').open('x') as f:
        for path in inputs:
            print(sha256(path.read_bytes()).hexdigest(), path.relative_to(ROOT), sep='  ', file=f)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    run(parser.parse_args().out)
