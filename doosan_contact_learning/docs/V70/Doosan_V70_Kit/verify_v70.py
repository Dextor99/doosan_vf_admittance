"""Offline examples for Doosan V7.0. No robot or network interface.
Run python verify_v70.py with numpy and scipy. Results are synthetic.
"""
import math
import json
import numpy as np
from scipy.optimize import linprog
from scipy.stats import binom

def lml_test():
    rng = np.random.default_rng(701)
    F = rng.normal(size=(19, 96))
    F[-1] = 1.0
    Y = rng.normal(size=(6, 19)) @ F + .03*rng.normal(size=(6, 96))
    G0 = rng.normal(size=(6, 19))
    P0 = np.diag(np.linspace(.2, 1.2, 19))
    G, P = G0.copy(), P0.copy()
    for f,y in zip(F.T, Y.T):
        yhat = G @ f
        K = P @ f / (1.0 + f @ P @ f)
        G = G + np.outer(y - yhat, K)
        B = np.eye(19) - np.outer(K, f)
        P = B @ P @ B.T + np.outer(K, K)
    D = np.diag(1/np.diag(P0))
    batch = np.linalg.solve(F @ F.T + D, (Y @ F.T + G0 @ D).T).T
    error = np.abs(G-batch).max()
    assert error < 1.e-10 and np.linalg.eigvalsh(P).min() > 0
    return {"seed":701, "input_shape":list(F.shape),"outputs":6,
            "Q":0,"max_abs_error":float(error)}

def toy_cost():
    a = np.arange(-1600, 101) / 1000.
    cost = a*a+(1+a)**2
    def pick(feasible):
        i=np.argmin(np.where(feasible,cost,np.inf))
        return [float(a[i]),float(cost[i])]
    rows=[pick(np.ones_like(a,dtype=bool)),pick(abs(1+a)<=.4+1e-12),
          pick(np.maximum(abs(1.1+a),abs(.9+a))<=.35+1e-12)]
    assert np.allclose(rows,[[-.5,.5],[-.6,.52],[-.75,.625]])
    return dict(zip(["nominal_objective","nominal_geometry","robust_geometry"],rows))

def synergy():
    a=np.arange(-2500,2501)/1000.
    X=np.array([0., 2.4, -2.4])
    out={}
    for name, keep in [("V",[0,1]),("W",[0,2]),("J",[0])]:
        t=X[keep]
        r=abs(a[:,None]+t[None,:]).max(axis=1)+.1
        center=-(t.min()+t.max())/2
        critical=.1+(t.max()-t.min())/2
        assert np.allclose([a[r.argmin()], r.min()],[center,critical])
        out[name]={"best_mm":float(center),"critical_c_mm":float(critical),
                   "margin_at_0.8mm":float(.8-critical)}
    assert np.allclose([out[x]["margin_at_0.8mm"] for x in "VWJ"],[-.5,-.5,.7])
    lo=out["J"]["critical_c_mm"]+.1
    hi=min(out[x]["critical_c_mm"] for x in "VW")-.1
    assert np.allclose([lo,hi],[.2,1.2])
    out["protected_closed_open_mm"]=[lo,hi]
    return out

def halfplanes(poly):
    # convex counterclockwise straight-edged polygon
    edge=np.roll(poly,-1,axis=0)-poly
    n=np.column_stack((edge[:,1],-edge[:,0]))
    n=n/np.linalg.norm(n,axis=1)[:,None]
    b=(poly*n).sum(axis=1)
    if np.any(n@poly.T > b[:,None]+1e-9):
        raise ValueError("Expected counterclockwise convex polygon")
    return n,b

def solve_public_margin(P,N,b,states,angles,bounds):
    """Static LP only. All points in mm, angles in rad. No path or hardware approval."""
    if not states or not angles:
        raise ValueError("empty compatible group or angle menu")
    A=np.tile(np.column_stack((N,np.ones(len(N)))),(len(states),1))
    records=[]
    for phi in angles:
        rhs=[]
        for x,y,theta in states:
            d=theta+phi
            R=np.array([[math.cos(d),-math.sin(d)],[math.sin(d),math.cos(d)]])
            rhs.append(b-N@np.array([x,y])-(N@R@P.T).max(axis=1))
        opt=linprog([0.,0.,-1.], A_ub=A, b_ub=np.concatenate(rhs),
                    bounds=[*bounds,(None,None)],method="highs")
        if not opt.success:
            raise RuntimeError(opt.message)
        u=opt.x[:2]
        # Independent evaluation using complex rotations of every vertex.
        point=P[:,0]+1j*P[:,1]
        normals=N[:,0]+1j*N[:,1]
        check=min(float((b[:,None]-(normals.conj()[:,None]*(
            point*np.exp(1j*(theta+phi)) + x + u[0]+1j*(y + u[1]))).real).min())
            for x,y,theta in states)
        assert abs(check-opt.x[2])<1.e-7
        records.append((check,float(phi),u.tolist()))
    return max(records,key=lambda z:z[0])

def polygons():
    # Explicit synthetic polygons, not the project's fixture_v2 CAD.
    rect=np.array([[-20.,-10.],[20.,-10.],[20.,10.],[-20.,10.]])
    cut=np.array([[-20.,-10.],[20.,-10.],[20.,4.],[14.,10.],[-20.,10.]])
    theta=np.deg2rad(np.linspace(60,300,25))
    D=np.column_stack([25*np.cos(theta),25*np.sin(theta)])
    six=np.arange(6)*np.pi/3
    hexagon=np.column_stack([18*np.cos(six),18*np.sin(six)])
    out={}
    for tag,p in [("D_polygon",D),("rectangle",rect),("cut_rectangle",cut),("hexagon",hexagon)]:
        n,b=halfplanes(p)
        zero=solve_public_margin(p,n,b+2.,[(0,0,0)],[0],[(-6,6)]*2)
        assert np.isclose(zero[0],2.)
        states=[(0,0,math.radians(6)),(0,0,math.radians(-6))]
        fixed=solve_public_margin(p,n,b+2.,states,[0],[(-6,6)]*2)
        shifted=solve_public_margin(p,n,b+2.25,states,[0],[(-6,6)]*2)
        assert abs(shifted[0]-fixed[0]-.25)<1e-7
        out[tag]={"aligned_mm":zero[0],"endpoints_pm6_fixed_yaw_mm":fixed[0],
                  "increase_after_0.25mm_offset":shifted[0]-fixed[0]}
    # For this 25-vertex D only: extrema over [-6,6] are at its endpoints or ±5 degrees.
    n,b=halfplanes(D)
    active=[(0,0,math.radians(t)) for t in (-6,-5,5,6)]
    full=solve_public_margin(D,n,b+2.,active,[0],[(-6,6)]*2)
    assert abs(full[0]-.857119187)<1e-7 and abs(full[2][0]+1.051750494)<1e-7
    assert abs(out["D_polygon"]["endpoints_pm6_fixed_yaw_mm"]-.8590266263)<1e-7
    out["D_polygon"].update({"interval_minus6_to6_mm":full[0],"interval_best_shift_mm":full[2]})
    return out

def paired_n(p10,p01,alpha=.05,target=.80,cap=1000):
    """Two-sided, doubled smaller exact conditional binomial tail. Independent pairs only."""
    r=p10+p01
    if not 0<r<=1 or min(p10,p01)<0:
        raise ValueError("invalid discordance probabilities")
    m=np.arange(cap+1)
    cut=binom.ppf(alpha/2,m,.5).astype(int)
    cut-=(binom.cdf(cut,m,.5)>alpha/2+1e-14).astype(int)
    alt=p10/r
    rej=binom.cdf(cut,m,alt)+binom.sf(m-cut-1,m,alt)
    for n in range(1,cap+1):
        power=float(binom.pmf(m[:n+1],n,r)@rej[:n+1])
        if power>=target:
            return {"p10":p10,"p01":p01,"n_pairs":n,"power":round(power,6)}
    raise ValueError("increase cap for this effect")

if __name__=="__main__":
    result={"scope":"synthetic arithmetic and static geometry only",
            "lml":lml_test(),"cost":toy_cost(),"complementarity":synergy(),
            "geometry":polygons(),"illustrative_power":[paired_n(a,b) for a,b in [(.25,.05),(.20,.05),(.15,.05)]]}
    print(json.dumps(result,indent=2,ensure_ascii=False))
