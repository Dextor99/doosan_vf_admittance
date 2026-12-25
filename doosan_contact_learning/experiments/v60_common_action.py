"""Offline convex-section common action LP. Millimetres, degrees, fixed angles."""
import itertools
import json
import math
import numpy as np
from scipy.optimize import linprog
from scipy.spatial import ConvexHull


def geometry(points):
    p = np.asarray(points, dtype=float)
    if p.ndim != 2 or p.shape[1] != 2 or len(p)<3 or not np.isfinite(p).all():
        raise ValueError('finite Nx2 vertices required')
    hull = ConvexHull(p)
    if len(hull.vertices) != len(p):
        raise ValueError('vertices must describe a strictly convex polygon')
    # Hull equations are unit normals and n*x <= -offset.
    return p, hull.equations[:,:2], -hull.equations[:,2]


def solve(points, offset, states, angles, limit=10., radius=0.):
    p,n,d = geometry(points)
    if not states or not angles or limit <= 0 or radius < 0:
        raise ValueError('nonempty states/angles and valid bounds required')
    rows=[]
    for angle in angles:
        rhs=[]; mat=[]; labels=[]
        for idx,(x,y,yaw) in enumerate(states):
            t=math.radians(yaw+angle)
            rot=np.array([[math.cos(t),-math.sin(t)],[math.sin(t),math.cos(t)]])
            for edge,(normal,base) in enumerate(zip(n,d)):
                rhs.append(base+offset-normal@np.array([x,y])-max((p@rot.T)@normal)-radius)
                mat.append([*normal,1.]); labels.append((idx,edge))
        result=linprog([0,0,-1],A_ub=mat,b_ub=rhs,
                       bounds=[(-limit,limit),(-limit,limit),(None,None)],method='highs')
        if not result.success: raise RuntimeError(result.message)
        u=result.x[:2]; gamma=result.x[2]
        slack=np.array(rhs)-np.array(mat)@result.x
        rows.append(dict(angle_deg=angle, translation_mm=u.tolist(),margin_mm=gamma,
                         active=[dict(state=labels[i][0],edge=labels[i][1],normal=n[labels[i][1]].tolist())
                                 for i in range(len(slack)) if abs(slack[i])<1e-7]))
    return max(rows,key=lambda v:v['margin_mm'])


def angle_grid_bounds(points, offset, states, angles, limit=10., radius=0.):
    """Bound continuous angle optimum over [first,last] with a uniform LP domain.

    Only the outer wall is considered. Endpoints must bracket the intended domain.
    """
    ordered = sorted(set(angles))
    if len(ordered) < 2 or ordered[-1]-ordered[0] > 180:
        raise ValueError('grid needs at least two angles over at most 180 degrees')
    result = solve(points,offset,states,ordered,limit,radius)
    gap = max(b-a for a,b in zip(ordered,ordered[1:]))
    rho = max(np.linalg.norm(v) for v in points)
    error = 2*rho*math.sin(math.radians(gap)/4)
    return dict(lower_mm=result['margin_mm'],upper_mm=result['margin_mm']+error,
                max_step_deg=gap, error_mm=error, action=result)


def run():
    a=np.radians(np.linspace(60,300,25))
    old=np.column_stack([25*np.cos(a),25*np.sin(a)])
    pair=[(0,0,-6),(0,0,6)]
    old_endpoints=solve(old,2,pair,[0])
    # ±5° include the active edge alignment within the full ±6° interval.
    old_pair=solve(old,2,[(0,0,a) for a in (-6,-5,0,5,6)],[0])
    states=[(2.15*math.cos(math.radians(a)),2.15*math.sin(math.radians(a)),0) for a in (0,125,235)]
    old_triple=solve(old,2,states,[0])
    old_pairs=[solve(old,2,list(pair),[0]) for pair in itertools.combinations(states,2)]
    rect=[(-20,-10),(20,-10),(20,10),(-20,10)]
    rstates=[(0,0,-3),(0,0,3)]; angles=[-3,0,3]
    vf=solve(rect,0,rstates,angles,radius=.2)
    vfm=[solve(rect,0,[s],angles,radius=.2) for s in rstates]
    return dict(scope='outer-wall section only, square translation bounds, discrete angles; no bore, paths or real observations',
                old_pair_interval=old_pair,old_pair_endpoints=old_endpoints,old_three=old_triple,old_two_each=old_pairs,
                rectangle=dict(vf=vf,vfm=vfm, c_vf=-vf['margin_mm'],c_vfm=-min(x['margin_mm'] for x in vfm),delta=.1))


if __name__=='__main__':
    print(json.dumps(run(),ensure_ascii=False,indent=2,allow_nan=False))
