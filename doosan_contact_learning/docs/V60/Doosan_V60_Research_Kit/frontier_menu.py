"""Exact offline check for a finite action table and axis-aligned observation boxes.
No simulator, network or hardware dependency. Run with --help. Python 3.10+.
Inputs describe one history and one observation plan, never mixed time units.
"""
import argparse,itertools,json,math
from pathlib import Path

def number(x):
    return type(x) in (int,float) and math.isfinite(x)
def require(x):
    if not x: raise ValueError('Invalid input. Check the example and README.')
def solve(data,max_cells=100000):
    rows=data['states']
    actions=data['actions']
    n=len(actions)
    require(n>0 and len(set(actions))==n and len(rows)>0)
    require(all(isinstance(x,str) and x for x in actions))
    require(len({r['id'] for r in rows})==len(rows))
    c=data['sensing_cost']
    budget=data['budget']
    require(number(c) and c>=0 and number(budget) and budget>=0)
    d=len(rows[0]['box'])
    for r in rows:
        require(len(r['box'])==d and len(r['costs'])==n)
        for a,b in r['box']:
            require(number(a) and number(b) and a<=b)
        for z in r['costs']:
            require(z is None or z=='fail' or (number(z) and z>=0))
    # Endpoints alone suffice for the worst cost: the compatible set at
    # any point is contained in that at a corner of its box intersection.
    axes=[sorted({b[0] for r in rows for b in [r['box'][i]]}) for i in range(d)]
    cells=math.prod(map(len,axes))
    if cells>max_cells:
        return dict(status='UNKNOWN',reason='cell_limit',corners=cells)
    combos={}
    for z in itertools.product(*axes):
        members=tuple(i for i,r in enumerate(rows) if all(a<=t<=b for (a,b),t in zip(r['box'],z)))
        if members: combos.setdefault(members,z)
    def bound(unknown_cost):
        def value(x):
            if x is None: return unknown_cost
            return math.inf if x=='fail' else x
        worst=-1
        for ids,z in combos.items():
            vals=[max(value(rows[i]['costs'][k]) for i in ids) for k in range(n)]
            k=min(range(n),key=vals.__getitem__)
            result=c+vals[k]
            if result>worst:
                worst=result
                record=dict(states=[rows[i]['id'] for i in ids],observation=list(z),
                            action=None if math.isinf(worst) else actions[k])
        record['total']='infeasible' if math.isinf(worst) else worst
        return worst,record
    lo,lr=bound(0.)
    hi,hr=bound(math.inf)
    status='FEASIBLE' if hi<=budget else 'INFEASIBLE' if lo>budget else 'UNKNOWN'
    return dict(status=status,units=data['units'],budget=budget,corners=cells,groups=len(combos),
                optimistic=lr,conservative=hr)
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('input',type=Path)
    p.add_argument('--max-cells',type=int,default=100000)
    a=p.parse_args()
    print(json.dumps(solve(json.loads(a.input.read_text(encoding='utf-8')),a.max_cells),
                     indent=2,ensure_ascii=False,allow_nan=False))
if __name__=='__main__':
    main()
