"""Static V2 section diagnostics, normalized frictionless reactions only."""
import json
import math
from . import d_fixture as f

# Net corrections about the bore centre, in slot coordinates. No motion model.
MENU = {'hold':(0,0), 'x-':(-2,0), 'x+':(2,0),
        'yaw-':(0,-2), 'yaw+':(0,2)}


def yaw_pair(angle):
    t = math.radians(angle)
    c, s = math.cos(t), math.sin(t)
    left = 31*(c-1)+43*s
    right = 31*(c-1)+26*s
    shift = (left-right)/2
    bound = f.G-(left+right)/2
    # Opposite wall bound must be attained on ALL edges and the bore.
    for sign in (-1,1):
        if not math.isclose(min(f.margins(shift,0,sign*angle)),bound,abs_tol=1e-10):
            raise ValueError('other constraints active')
    return dict(x_interval_mm=[left-f.G,f.G-right], best_shift_mm=shift,
                best_margin_mm=bound)


def case(x,a):
    wall, bore = f.margins(x,0,a)
    z = fx = mz = None
    if bore < 0:
        if a or bore <= -f.C:
            raise ValueError('requires isolated post chamfer')
        z = f.H-f.C-bore
        fx = -math.copysign(1,x)
        mz = 0.
    elif wall < 0:
        if x or wall <= -f.LIP:
            raise ValueError('requires isolated rim chamfer')
        t = math.radians(a)
        y = math.copysign(43,a)*math.cos(t)-31*math.sin(t)
        left = 31*math.cos(t)+43*abs(math.sin(t))-31
        if not math.isclose(f.G-left,wall,abs_tol=1e-10):
            raise ValueError('left wall not active')
        z, fx, mz = f.Z-f.LIP-wall, 1., -y
    scores = {k:min(f.margins(x+dx,0,a+da)) for k,(dx,da) in MENU.items()}
    return dict(x_mm=x,yaw_deg=a,first_contact_z_mm=z,fx_per_fz=fx,
                mz_per_fz_mm=mz,margin_mm=scores,
                feasible=[k for k,v in scores.items() if v>=0])


def report():
    if f.VERSION != 2 or f.CFG['action_release']:
        raise ValueError('requires offline D_FIXTURE_VERSION=2')
    lo, hi = 5., 5.4
    for _ in range(45):
        mid = (lo+hi)/2
        if yaw_pair(mid)["best_margin_mm"] >= 0:
            lo = mid
        else:
            hi = mid
    return dict(translation_limit_deg=lo, model='V2 nominal, single frictionless 45 degree contact, slot axes',
                menu_dx_mm_dyaw_deg=MENU,
                yaw_pairs={str(a):yaw_pair(a) for a in (5,5.4)},
                cases=[case(x*s,a*s) for x,a in [(2,0),(4,0),(0,5),(0,5.4)]
                       for s in (-1,1)])


if __name__=='__main__':
    print(json.dumps(report(),indent=2,allow_nan=False))
