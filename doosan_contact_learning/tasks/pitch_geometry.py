"""Finite, world-Y tilted solid cylinder inside the two slabs of a chamfered plate."""
from math import cos, sin, tan, pi
import numpy as np

from contact_sim.fixture import PEG_HALF_LENGTH_M as H, PEG_RADIUS as R


def axis(theta):
    return np.array([sin(theta),0.,cos(theta)])


def pivot(center, before, after, arm):
    """Keep the signed axial point arm fixed. Positive arm points to the wrist."""
    return np.asarray(center)+arm*(axis(before)-axis(after))


def required_gap(offset, angle, overlap, travel):
    """Ideal coplanar full sections only. Angle follows increasing depth."""
    if not np.isfinite([offset,angle,overlap,travel]).all() or abs(angle)>=pi/2 or min(overlap,travel)<0:
        raise ValueError("invalid section")
    drift = overlap*tan(angle)
    return abs(drift)/2+max(0.,abs(offset+drift/2)-travel)+R*(1/cos(angle)-1)


def slab(q,fixture,lo,hi,slope,*,azimuth=None,per_face=False):
    """Max face excess in lo<=z<=hi. Empty intersection gives minus infinity.

    The extrema of a linear functional over the clipped cylinder occur at
    original disk supports or at either clipping plane. In local coordinates
    x=x0+c*u+s*t, z=z0-s*u+c*t, u²+v²<=R², |t|<=H.
    """
    x,y,z,angle = q.T[:,:,None]
    c,s = np.cos(angle),np.sin(angle)
    phi = np.arange(fixture.segments)*2*pi/fixture.segments+fixture.rotation_rad
    if azimuth is not None:
        # Rotate face normals into each cylinder's tilt plane. q is already local.
        phi = phi-np.asarray(azimuth)[:,None]
    a,b = np.cos(phi),np.sin(phi)
    best = np.full((len(q),fixture.segments),-np.inf)
    base = x*a+y*b-fixture.bore_radius_m
    for t in (-H,H):
        p = a*c+slope*s
        u = R*p/np.hypot(p,b)
        world_z = z-s*u+c*t
        value = base+a*s*t-slope*(z+c*t-lo)+R*np.hypot(p,b)
        best = np.maximum(best,np.where((world_z>=lo)&(world_z<=hi),value,-np.inf))
    for height in (lo,hi):
        dz = height-z
        # At a fixed world height, t=(dz+s*u)/c.
        safe = np.where(s==0,1.,s)
        p0,p1 = (-H*c-dz)/safe,(H*c-dz)/safe
        lower = np.maximum(-R,np.minimum(p0,p1))
        upper = np.minimum(R,np.maximum(p0,p1))
        lower = np.where(s==0,-R,lower)
        upper = np.where(s==0,R,upper)
        valid = (lower<=upper)&((s!=0)|(abs(dz)<=H))
        p = a/c
        u = np.clip(R*p/np.hypot(p,b),lower,upper)
        value = base+a*s*dz/c-slope*(height-lo)+p*u+abs(b)*np.sqrt(np.maximum(0.,R*R-u*u))
        best = np.maximum(best,np.where(valid,value,-np.inf))
    return best if per_face else best.max(axis=1)


def excess(q,fixture):
    q = np.asarray(q,float)
    if q.ndim!=2 or q.shape[1]!=4 or not np.isfinite(q).all() or np.any(abs(q[:,3])>=pi/2):
        raise ValueError("expected finite upright XYZ and Ry")
    top = fixture.plate_thickness_m/2
    neck = top-fixture.axial_m
    result = np.full(len(q),-np.inf)
    active = np.flatnonzero(abs(q[:,2])<=top+H*np.cos(q[:,3])+R*abs(np.sin(q[:,3])))
    for start in range(0,len(active),512):
        ix = active[start:start+512]
        result[ix] = np.maximum(slab(q[ix],fixture,-top,neck,0.),
                                slab(q[ix],fixture,neck,top,fixture.radial_m/fixture.axial_m))
    return result


def measure(q,penetration,fixture,cfg):
    q = np.asarray(q,float)
    penetration = np.asarray(penetration,float)
    if (not len(q) or penetration.shape!=(len(q),) or not np.isfinite(penetration).all()
            or min(penetration)<0 or fixture.peg_radius_m!=R or fixture.peg_length_m!=2*H):
        raise ValueError("invalid pitch trace or cylinder")
    gap = excess(q,fixture)
    depth = fixture.plate_thickness_m/2-q[:,2]+H*np.cos(q[:,3])
    valid = (gap<=cfg["tolerance_m"]) & (penetration<=cfg["tolerance_m"])
    return depth,valid,gap


def score(depth,valid,dt,cfg):
    if len(depth)!=len(valid) or not len(depth) or not np.isfinite(depth).all() or not dt>0:
        raise ValueError("invalid time series")
    reached = (depth>=cfg["target_m"]) & valid
    first = int(np.argmax(reached)) if reached.any() else None
    last_miss = np.flatnonzero(~reached)
    start = int(last_miss[-1])+1 if len(last_miss) else 0
    held = max(0,len(depth)-1-start)*dt
    reason = ""
    if not valid.all():
        reason = "outside_or_penetration"
    elif first is not None and not reached[first:].all():
        reason = "withdrawn"
    elif held+1e-12>=cfg["hold_s"]:
        reason = "completed"
    return dict(terminal=reason,final_depth_m=float(depth[-1]),hold_s=held,
                first_reach_s=None if first is None else first*dt,
                best_m=float(np.max(np.where(valid,np.maximum(depth,0),0))))
