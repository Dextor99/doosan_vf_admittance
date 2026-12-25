"""Section bounds for a circular bore, coaxial post, common fixed-angle correction.

No contact motion, force model, real observations, or device access.
"""
import json
import math
from pathlib import Path
import numpy as np
from scipy.optimize import linprog
from .v60_common_action import geometry

ROOT = Path(__file__).resolve().parents[1]
PART = json.loads((ROOT/'configs/d_outer_62x86_v1.json').read_text())
FIXTURE = json.loads((ROOT/'configs/d_fixture_concept_v2.json').read_text())


def solve_angle(points, offset, states, angle, bore_clearance, limit=10., radius=0., sides=64):
    """Inscribed/circumscribed polygon LP bounds and exact lower-bound witness.

    States (x,y,yaw_deg) share action (ux,uy,angle_deg), bore centred at
    the rotation reference. Isotropic radius independently affects x/y in each
    state. Bore and outer-wall constraints refer to final rigid cross sections.
    """
    p,n,d=geometry(points)
    if not states or sides<4 or sides%2 or not np.isfinite([offset,angle,bore_clearance,limit,radius]).all() or limit<=0 or radius<0:
        raise ValueError('invalid states, polygon sides, or bounds')
    v=np.arange(sides)*2*math.pi/sides
    circle=np.column_stack([np.cos(v),np.sin(v)])
    coshalf=math.cos(math.pi/sides)
    wall=[]; rhs=[]
    for x,y,yaw in states:
        if not np.isfinite([x,y,yaw]).all(): raise ValueError('nonfinite state')
        a=math.radians(yaw+angle)
        rot=np.array([[math.cos(a),-math.sin(a)],[math.sin(a),math.cos(a)]])
        wall.extend(np.column_stack([n,np.ones(len(n))]))
        rhs.extend(d+offset - n@np.array([x,y]) - (p@rot.T@n.T).max(axis=0)-radius)
    def optimize(inner):
        rows=list(wall); b=list(rhs)
        for x,y,_ in states:
            for direction in circle:
                rows.append([*direction,coshalf if inner else 1.])
                b.append((coshalf if inner else 1.)*(bore_clearance-radius)-direction@np.array([x,y]))
        result=linprog([0,0,-1],A_ub=rows,b_ub=b,
                       bounds=[(-limit,limit),(-limit,limit),(None,None)],method='highs')
        if not result.success: raise RuntimeError(result.message)
        return result.x
    upper_sol=optimize(False)
    inner_sol=optimize(True)
    def actual(sol):
        u=sol[:2]
        outer=min(np.array(rhs)-np.array(wall)[:,:2]@u)
        bore=min(bore_clearance-radius-math.hypot(x+u[0],y+u[1]) for x,y,_ in states)
        return float(min(outer,bore)),float(outer),float(bore)
    candidates=[(actual(s),s) for s in (upper_sol,inner_sol)]
    best,sol=max(candidates,key=lambda z:z[0][0])
    return dict(angle_deg=float(angle),lower_mm=best[0],upper_mm=float(upper_sol[2]),
                action_xy_mm=sol[:2].tolist(),wall_margin_mm=best[1],bore_margin_mm=best[2],
                sides=sides)


def solve_grid(points, offset, states, angles, bore_clearance, limit=10., radius=0., sides=64):
    angles=sorted(set(float(x) for x in angles))
    if len(angles)<2 or not np.isfinite(angles).all() or angles[-1]-angles[0]>180:
        raise ValueError('angle grid requires endpoints and range at most 180 degrees')
    rows=[solve_angle(points,offset,states,a,bore_clearance,limit,radius,sides) for a in angles]
    best=max(rows,key=lambda r:r['lower_mm'])
    gap=max(b-a for a,b in zip(angles,angles[1:]))
    rho=max(np.linalg.norm(v) for v in points)
    error=2*rho*math.sin(math.radians(gap)/4)
    upper=max(row['upper_mm'] for row in rows)+error
    return dict(lower_mm=best['lower_mm'],upper_mm=upper,angle_error_mm=error,
                angle_range_deg=[angles[0],angles[-1]],max_step_deg=gap,best=best,
                status='positive' if best['lower_mm']>1e-7 else 'negative' if upper< -1e-7 else 'unknown')


def run():
    p=PART['outline_xy_mm']; gap=FIXTURE['wall_normal_offset']
    bore=PART['bore_vertex_radius_mm']-FIXTURE['post_diameter']/2
    grid=[i/10 for i in range(-20,21)]
    cases={'shared_yaw_5':[ (0,0,-5),(0,0,5) ],
           'shared_yaw_5p4':[(0,0,-5.4),(0,0,5.4)],
           'single_yaw_plus_5p4':[(0,0,5.4)],
           'single_yaw_minus_5p4':[(0,0,-5.4)],
           'shared_opposite_shift_4':[(-4,0,0),(4,0,0)],
           'separated_shift_4':[(-4,0,0)]}
    results={key:solve_grid(p,gap,states,grid,bore,limit=2) for key,states in cases.items()}
    # An inscribed disk is contained in the nominal regular 48-sided opening.
    loss=PART['bore_vertex_radius_mm']*(1-math.cos(math.pi/48))
    for row in results.values():
        row['regular_48gon_inscribed_disk_lower_mm']=row['lower_mm']-loss
    return dict(model='ideal circular bore centred on yaw axis, outer straight wall, fixed common net correction',
                inscribed_disk_loss_mm=loss,
                offset_mm=gap,bore_clearance_mm=bore,translation_limit_mm=2,
                assumptions='geometric final section; no seating path, force, sensing or robot',
                cases=results,
                fixed_post_gap_sweep=[dict(outer_gap_mm=c, **solve_angle(p,c,[(0,0,0)],0,bore,limit=2))
                                      for c in (0,1,2,3,4,5)])

if __name__=='__main__': print(json.dumps(run(),indent=2,allow_nan=False))
