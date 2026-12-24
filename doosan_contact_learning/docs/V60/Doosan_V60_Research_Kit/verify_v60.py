"""V6.0 offline verification. Units mm and degrees. Proxy costs are dimensionless.
No project, simulation, network, or robot interface. Requires numpy and scipy.
"""
import argparse,csv,json,math,platform,itertools as it
from pathlib import Path
import numpy as np
import scipy
from scipy.optimize import linprog

def dirs(a):
    a=np.deg2rad(a)
    return np.column_stack([np.cos(a),np.sin(a)])
def chk(a,b):
    np.testing.assert_allclose(a,b,atol=1e-8,rtol=0)
angles=np.linspace(60,300,25)
normals=np.r_[0.,np.arange(65.,296.,10.)]
P=25*dirs(angles)
N=dirs(normals)
D=(N@P.T).max(1)+2
C=math.cos(math.radians(5))
A=25*math.cos(math.radians(54))-14.5
L=25*C-23
S=(A+L)/(1+C)
G=S-A
T=2.15*dirs([0,125,235])
ST=[(x,y,0,0) for x,y in T]

def support(center,width):
    delta=normals[:,None]-angles[None,:]-center
    dist=np.abs((delta+180)%360-180)
    return (25*np.cos(np.deg2rad(np.maximum(0,dist-width)))).max(1)
def lp(obj,m,rhs,bounds):
    sol=linprog(obj,A_ub=m,b_ub=rhs,bounds=bounds,method='highs')
    if sol.status==2:
        return None
    if not sol.success:
        raise RuntimeError(sol.message)
    return sol.x
def limits(states,phi):
    return np.min([D-support(a+phi,w)-N@[x,y] for x,y,a,w in states],axis=0)
def margin(states,phi=0):
    return lp([0,0,-1],np.column_stack([N,np.ones(len(N))]),
              limits(states,phi),[(None,None)]*3)
def beta(states,phi=0):
    m=np.vstack([np.column_stack([N,np.zeros(len(N))]),
                 [1,0,-1],[-1,0,-1],[0,1,-1],[0,-1,-1]])
    u=lp([0,0,1],m,np.r_[limits(states,phi),np.zeros(4)],[(None,None)]*2+[(0,None)])
    return math.inf if u is None else 1+u[2]
def check_d():
    a=np.deg2rad(np.linspace(-6,6,1201))
    rot=np.stack([np.cos(a),np.sin(a),-np.sin(a),np.cos(a)],axis=1).reshape(-1,2,2)
    out=(P@rot@N.T).max(axis=(0,1))
    chk(out,support(0,6))
    chk(margin([(0,0,0,6)]),[-S,0,G])
    rows=[]
    for s in (0,A,1,S,L/C,2):
        exact=min(s-A,L-C*s)
        brute=float(np.min(D-out+N[:,0]*s))
        chk(exact,brute)
        rows.append(dict(shift_minus_x_mm=s,analytic_mm=exact,vertex_scan_mm=brute))
    return rows

def subsets(n,k):
    for size in range(1,min(n,k)+1):
        yield from it.combinations(range(n),size)
def printable(x):
    return x if math.isfinite(x) else 'infeasible'
def three():
    rows=[]
    for ids in subsets(3,3):
        states=[ST[j] for j in ids]
        b=beta(states)
        # Acute triangle with the origin in its convex hull.
        r=2.15 if len(ids)==3 else np.linalg.norm(T[ids[0]]-T[ids[-1]])/2
        v=margin(states)[2]
        if (v>0)!=(len(ids)<3) or math.isfinite(b)!=(len(ids)<3):
            raise AssertionError('common translation')
        rows.append(dict(states=''.join('ABC'[j] for j in ids),ambiguity_radius_mm=float(r),
                         margin_mm=v,beta_units=printable(b)))
    chk(rows[-1]['margin_mm'],-.15)
    return rows
def box_cost(states,g,r,phis):
    result=0.
    for ids in subsets(len(states),3*len(phis)):
        if g.shape[1] and np.any(np.ptp(g[list(ids)],axis=0)>2*np.asarray(r)+1e-12):
            continue
        result=max(result,min(beta([states[i] for i in ids],p) for p in phis))
    return result
def cues():
    # Abstract one-dimensional signatures. The second is NOT a measured moment.
    g=T@dirs([0,62.5]).T
    chk(g[1,0],g[2,0])
    chk(g[0,1],g[1,1])
    rv=abs(g[0,0]-g[1,0])/2
    rm=abs(g[0,1]-g[2,1])/2
    vals={}
    for name,cols in [('none',[]),('V',[0]),('M',[1]),('VM',[0,1])]:
        c=box_cost(ST,g[:,cols],.25,[0])
        if (c<=1.2)!=(name=='VM'):
            raise AssertionError('complementarity')
        vals[name]=printable(c)
    for x,y in it.product([-1e-5,0,1e-5],repeat=2):
        for budget in (1.2,1.30,1.32):
            actual=box_cost(ST,g,[rv+x,rm+y],[0])<=budget
            pred=(x<0 and y<0) if budget==1.2 else (x<0 if budget==1.30 else (x<0 or y<0))
            if actual!=pred:
                raise AssertionError((x,y,budget))
    return dict(signatures=g.tolist(),V_cut=rv,M_cut=rm,beta=vals,frontier_tests=27)
def randomized(seed=20261223):
    rng=np.random.default_rng(seed)
    counts={'finite':0,'infeasible':0}
    for k in (1,2):
        phis=[0] if k==1 else [-4,4]
        for case in range(12):
            n=4 if k==1 else 7
            scale=[.5,1.6,3.2][case%3]
            states=[(*rng.uniform(-scale,scale,2),rng.uniform(-4,4),0) for _ in range(n)]
            g=rng.uniform(-1.5,1.5,(n,1))
            r=[.15,.42,1.1][case%3]
            v=box_cost(states,g,r,phis)
            # Closed interval endpoints, plus one point per open cell.
            cuts=np.unique(np.r_[g.ravel()-r,g.ravel()+r])
            cells=np.r_[cuts,(cuts[:-1]+cuts[1:])/2]
            ref=0.
            for z in cells:
                cell=[states[j] for j in range(n) if abs(g[j,0]-z)<=r+1e-12]
                if cell:
                    ref=max(ref,min(beta(cell,p) for p in phis))
            if not math.isclose(ref,v,abs_tol=1e-7,rel_tol=1e-8):
                raise AssertionError((case,ref,v))
            counts['finite' if math.isfinite(v) else 'infeasible']+=1
    return dict(seed=seed,trials=sum(counts.values()),**counts)
def save(path,rows):
    with path.open('w',encoding='utf-8',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',required=True,type=Path)
    root=p.parse_args().out
    if root.exists():
        p.error('Choose a fresh directory')
    d=check_d()
    t=three()
    obj=dict(scope='Static D cross-section and synthetic signatures only',
             python=platform.python_version(),numpy=np.__version__,scipy=scipy.__version__,
             offset_mm=S,worst_margin_mm=G,angles_scanned=1201,triple=t,
             projections=cues(),witness_vs_cells=randomized())
    root.mkdir(parents=True,exist_ok=False)
    save(root/'d_margin.csv',d)
    save(root/'conflicts.csv',t)
    s=json.dumps(obj,indent=2,allow_nan=False)
    (root/'summary.json').write_text(s+'\n',encoding='utf-8')
    print(s)
if __name__=='__main__':
    main()
