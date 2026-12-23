"""Finite cylinder in a polygonal chamfer. World frame, local Rx then Ry."""
import numpy as np
from .pitch_geometry import H,R,slab


def direction(angles):
    a,b = np.moveaxis(np.asarray(angles,float),-1,0)
    return np.stack([np.sin(b),-np.sin(a)*np.cos(b),np.cos(a)*np.cos(b)],axis=-1)


def normals(f):
    p = f.rotation_rad+np.arange(f.segments)*2*np.pi/f.segments
    return np.column_stack((np.cos(p),np.sin(p)))


def face_excess(q,f):
    q = np.asarray(q,float)
    if (q.ndim!=2 or q.shape[1]!=5 or not np.isfinite(q).all() or
            f.peg_radius_m!=R or f.peg_length_m!=2*H or np.any(abs(q[:,3:])>=np.pi/2)):
        raise ValueError("expected upright finite XYZ, Rx, Ry and C1 cylinder")
    n = direction(q[:,3:])
    az = np.arctan2(n[:,1],n[:,0])
    theta = np.arctan2(np.hypot(n[:,0],n[:,1]),n[:,2])
    x,y,z = q[:,:3].T
    c,s = np.cos(az),np.sin(az)
    local = np.column_stack((c*x+s*y,c*y-s*x,z,theta))
    top = f.plate_thickness_m/2
    neck = top-f.axial_m
    return np.maximum(slab(local,f,-top,neck,0.,azimuth=az,per_face=True),
                      slab(local,f,neck,top,f.radial_m/f.axial_m,azimuth=az,per_face=True))


def measure(q,pen,f,cfg):
    q,pen = np.asarray(q,float),np.asarray(pen,float)
    if not len(q) or pen.shape!=(len(q),) or not np.isfinite(pen).all() or min(pen)<0:
        raise ValueError("invalid measurement")
    gap = np.concatenate([face_excess(q[i:i+400],f).max(axis=1) for i in range(0,len(q),400)])
    n = direction(q[:,3:])
    z = q[:,2]
    radius_z = R*np.hypot(n[:,0],n[:,1])
    half_span = H*n[:,2]+radius_z
    top = f.plate_thickness_m/2
    # Projection of the finite solid onto the straight section, including both rims.
    overlap = np.maximum(0.,np.minimum(top-f.axial_m,z+half_span)-np.maximum(-top,z-half_span))
    depth = top-z+H*n[:,2]
    tol = cfg["tolerance_m"]
    return depth,(gap<=tol)&(pen<=tol),gap,overlap


def least_shift(faces,limits):
    """Project the origin onto a convex polygon A u <= b with unit normals."""
    if not np.isfinite(limits).all() or not np.isfinite(faces).all():
        raise ValueError("nonfinite constraints")
    if min(limits)>=0:
        return np.zeros(2)
    i,j = np.triu_indices(len(faces),1)
    det = faces[i,0]*faces[j,1]-faces[i,1]*faces[j,0]
    good = abs(det)>1e-12
    i,j,det = i[good],j[good],det[good]
    intersections = (limits[i,None]*faces[j]-limits[j,None]*faces[i])/det[:,None]
    points = np.vstack((limits[:,None]*faces,intersections[:,::-1]*[1,-1]))
    feasible = points[np.all(points@faces.T<=limits+1e-13,axis=1)]
    if not len(feasible):
        return None
    return feasible[np.argmin(np.linalg.norm(feasible,axis=1))]
