"""Register S1 development conditions only. Does not step a simulator."""
import argparse
import csv
import hashlib
import itertools
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT/'configs/recovery_v60.json'


def previous():
    from .placement import design, CONFIG as placement
    angles, seeds = set(), set()
    for name, step in [('joint/parents', 0), ('sequence/episodes', 0.5)]:
        with (ROOT/f'docs/evidence/{name}.csv').open(encoding='utf-8-sig') as f:
            for row in csv.DictReader(f):
                angles.add(45*(int(row['block'])+step))
                seeds.add(int(row['seed']))
    if not {22.5*i for i in range(16)} <= angles:
        raise ValueError('missing historical D directions')
    for row in design(json.loads(placement.read_text())):
        seeds.add(row['seed'])
        angles.add(math.degrees(math.atan2(row['y_m'], row['x_m'])) % 360)
    return angles, seeds


def matrix(cfg):
    angles, seeds = previous()
    dims = ('direction_deg','yaw_deg','mu','shift_mm','noise','budget_ms',
            'revisit_latency_ms','policies')
    if cfg['scope'] != 'development_only' or any(
            len(cfg[k]) != n or len(set(cfg[k])) != n
            for k,n in zip(dims,(4,3,2,3,2,3,2,6))):
        raise ValueError('unexpected S1 design')
    if seeds.intersection(cfg['noise']):
        raise ValueError('reused seed')
    for a in cfg['direction_deg']:
        if not 0 <= a < 360 or any(abs(math.remainder(a-b,360)) < 1e-7 for b in angles):
            raise ValueError('reused direction')
    for i,(angle,yaw,mu,shift,seed) in enumerate(itertools.product(*(cfg[k] for k in dims[:5]))):
        direction = cfg['direction_deg'].index(angle)
        rep = cfg['noise'].index(seed)
        # One pilot parent per direction and noise replica, with balanced friction.
        j = 2*direction+rep
        pilot = (yaw,mu,shift) == (cfg['yaw_deg'][j%3],cfg['mu'][rep ^ (direction%2)],
                                   cfg['shift_mm'][(direction+rep)%3])
        for budget,delay,policy in itertools.product(*(cfg[k] for k in dims[5:])):
            yield dict(parent=f'S1_{i:03}', family=f'D{direction}', pilot=int(pilot),
                       direction_deg=angle, camera_mm=cfg['camera_mm'], yaw_deg=yaw,
                       mu=mu, shift_mm=shift, noise=seed, budget_ms=budget,
                       revisit_latency_ms=delay, policy=policy)


def register(out):
    rows = list(matrix(json.loads(CONFIG.read_text())))
    out.mkdir(parents=True, exist_ok=False)
    with (out/'planned.csv').open('x', newline='') as f:
        w = csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    files = [CONFIG, Path(__file__).resolve(), ROOT/'contact_sim/observation_queue.py',
             ROOT/'docs/V60/work/B01.md', ROOT/'tests/test_v60_design.py',
             ROOT/'docs/evidence/joint/parents.csv', ROOT/'docs/evidence/sequence/episodes.csv',
             ROOT/'experiments/placement.py', ROOT/'configs/placement.json']
    with (out/'inputs.sha256').open('x') as f:
        for path in files:
            print(hashlib.sha256(path.read_bytes()).hexdigest(), path.relative_to(ROOT), sep='  ',file=f)
    print('planned',len(rows),'parents',len({r['parent'] for r in rows}),
          'pilot parents',len({r['parent'] for r in rows if r['pilot']}),'executed',0)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out',type=Path)
    register(parser.parse_args().out)
