"""D-only offline cross-check. Run export with project Python, verify with kit Python."""
import csv
import itertools as it
import json
import math
from pathlib import Path
import sys
import numpy as np


def export(path):
    from contact_sim.placement import outline, walls
    spec = json.loads(Path('configs/peg_factorial.json').read_text())['I']
    p = outline(dict(arc_segments=24, radius_m=spec['radius_mm']/1000))*1000
    n, _, d = walls(p)
    with path.open('x') as f:
        json.dump([a.tolist() for a in (p, n, d+spec['clearance_mm'])], f)


def clip(poly, n, b):
    out = []
    for x, y in zip(poly, poly[1:]+poly[:1]):
        dx, dy = x@n-b, y@n-b
        if dx <= 0:
            out.append(x)
        if (dx <= 0) != (dy <= 0):
            out.append(x+(y-x)*(dx/(dx-dy)))
    return out


def rotate(p, degrees):
    t = math.radians(degrees)
    c, s = math.cos(t), math.sin(t)
    return p @ [[c,s],[-s,c]]


def reference(shape, states, phi):
    # For these small translations the slot bounds the whole feasible polygon.
    p, n, d = shape
    poly = list(np.array([[-128.,-128.],[128.,-128.],[128.,128.],[-128.,128.]]))
    origin = True
    for x,y,a,w in states:
        if w != 0:
            raise ValueError('point states only')
        rhs = d-((rotate(p,a+phi)+[x,y])@n.T).max(axis=0)
        origin &= bool(np.all(rhs >= 0))
        for normal, b in zip(n,rhs):
            poly = clip(poly, normal, b)
            if not poly:
                return math.inf
    if origin:
        return 1.
    # On each edge the infinity norm is piecewise affine, changing at x=±y.
    candidates = poly.copy()
    for v in ([1.,1.],[1.,-1.]):
        candidates.extend(clip(poly, np.array(v), 0))
    return 1+min(abs(x).max() for x in candidates)


def worst(shape, states, g, r, phis):
    # Every nonempty box intersection contains its lower corner.
    groups = set()
    for z in it.product(*(g-r).T):
        ids = tuple(np.flatnonzero((abs(g-z) <= np.asarray(r)+1e-12).all(axis=1)))
        if ids:
            groups.add(ids)
    return max(min(reference(shape,[states[i] for i in ids],p) for p in phis)
               for ids in groups)


def verify(root):
    from docs.V60.Doosan_V60_Research_Kit import verify_v60 as kit
    shape = p,n,d = list(map(np.array,json.loads((root/'shape.json').read_text())))
    for actual, expected in zip(shape,(kit.P, np.roll(kit.N,-1,axis=0),np.roll(kit.D,-1))):
        np.testing.assert_allclose(actual, expected, rtol=0, atol=1e-10)
    rows = []

    def check(name, expected, actual):
        if not math.isclose(expected,actual,abs_tol=1e-7,rel_tol=0):
            raise AssertionError((name,expected,actual))
        rows.append((name,expected,actual))

    rotated = [rotate(p,t)@n.T for t in np.linspace(-6,6,1201)]
    support = np.max(rotated,axis=(0,1))
    lo, hi = kit.A, kit.L/kit.C
    for s in [0,1,kit.S,2]+[x+h for x in (lo,hi) for h in (-1e-5,0,1e-5)]:
        check(f'shift {s}',min(s-lo,kit.L-kit.C*s),min(d-support+n[:,0]*s))
    for delta in (-1e-5,0,1e-5):
        # The adverse disk translation along each normal attains its bound.
        check(f'disk {delta}',-delta,min(d-support+n[:,0]*kit.S-(kit.G+delta)*(n*n).sum(1)))
    for radius in (2,2.01,2.15):
        t = radius*n[[24,6,17]]
        slack = d-(p@n.T).max(0)-(t@n.T).max(0)
        weights = np.array([-2*math.cos(math.radians(125)),1,1])
        check(f'triple upper {radius}',2-radius,np.average(slack[[24,6,17]],weights=weights))
        check(f'triple lower {radius}',2-radius,min(slack))
        for i,j in it.combinations(range(3),2):
            if min(d-(p@n.T).max(0)-abs((t[i]-t[j])@n.T)/2) < 0:
                raise AssertionError('midpoint infeasible')
    states = [(x,y,0,0) for x,y in t]
    g = t@np.array([[1, math.cos(math.radians(62.5))],[0,math.sin(math.radians(62.5))]])
    for cols in ([],[0],[1],[0,1]):
        check(f'mask {cols}',kit.box_cost(states,g[:,cols],.25,[0]),worst(shape,states,g[:,cols],.25,[0]))
    for x,y in it.product((-1e-5,0,1e-5),repeat=2):
        b = worst(shape,states,g,np.ptp(g,axis=0)/2+[x,y],[0])
        for budget, pred in [(1.2,x<0 and y<0),(1.3,x<0),(1.32,x<0 or y<0)]:
            check(f'VM {x} {y} {budget}',int(pred),int(b<=budget))
    rng = np.random.default_rng(20261223)
    for k,phis in enumerate(([0],[-4,4],[-4,0,4]),1):
        for case in range(12):
            count = 3*k+1
            scale = [.5,1.6,3.2][case%3]
            states = [(*rng.uniform(-scale,scale,2),rng.uniform(-4,4),0) for _ in range(count)]
            g = rng.uniform(-1.5,1.5,(count,2 if k==3 else 1))
            r = [.15,.42,1.1][case%3]
            check(f'random {k} {case}',kit.box_cost(states,g,r,phis),worst(shape,states,g,r,phis))
    with (root/'independent.csv').open('x',newline='') as f:
        w = csv.writer(f)
        w.writerow(['case','prediction_or_lp','vertex_or_clip'])
        w.writerows(rows)
    print(len(rows),'comparisons passed')


if __name__ == '__main__':
    command, directory = sys.argv[1:]
    root = Path(directory)
    if command == 'export':
        export(root/'shape.json')
    elif command == 'verify':
        verify(root)
    else:
        raise SystemExit('expected export or verify')
