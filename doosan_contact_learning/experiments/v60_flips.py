"""Summarize the independent kit's raw S0 audit without changing historical rows."""
import csv
import sys
from pathlib import Path
from collections import Counter

def report(root):
    with (root/'raw/conditions.csv').open(encoding='utf-8-sig') as f:
        rows = list(csv.DictReader(f))
    if Counter(Counter(r['parent'] for r in rows).values()) != {32:288}:
        raise ValueError('parent counts')
    flips = []
    for r in rows:
        if r['legacy_check'] != r['recorded_ok']:
            raise ValueError(r)
        if r['recorded_ok'] != r['strict_ok']:
            if r['strict_ok'] != '0' or not 1e-9 < float(r['peak_excess_mm']) <= 1:
                raise ValueError(r)
            flips.append(dict(r, cause='nominal_wall_exceeded'))
    with (root/'flips.csv').open('x', newline='') as f:
        w = csv.DictWriter(f, fieldnames=[*rows[0], 'cause'])
        w.writeheader()
        w.writerows(flips)
    print('lost, unique traces, complete at deadline', len(flips),
          len({r['digest'] for r in flips}), sum(int(r['release_window_at_limit']) for r in rows))
    print('cost policy old nominal lost gained peak_all peak_old_success')
    for cost, policy in sorted({(r['cost'],r['policy']) for r in rows}):
        group = [r for r in rows if (r['cost'],r['policy']) == (cost,policy)]
        old = [r for r in group if int(r['recorded_ok'])]
        new = [r for r in group if int(r['strict_ok'])]
        print(cost,policy,len(old),len(new),len(old)-len(new),0,
              *(max(float(r['peak_excess_mm']) for r in g if r['peak_excess_mm']) for g in (group,old)))
    print('worst flip', max(flips,key=lambda r:float(r['peak_excess_mm']), default=None))

if __name__ == '__main__':
    report(Path(sys.argv[1]))
