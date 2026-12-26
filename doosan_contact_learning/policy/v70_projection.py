"""D13 diagnostic. Continuous XY feasibility at fixed yaw, with angular bracketing."""
from itertools import combinations
import numpy as np
from assembly_lab.geometry import offset,profile
from .v70_continuous import BORE, RESERVE, bounds

TOL = 1e-9
STEP = .05


def project(point,n,b,centers,radii):
    """Euclidean projection onto half-planes and two disks by active boundaries."""
    if min(radii)<0:
        return None
    candidates = [point,*centers]
    for i,j in combinations(range(len(n)),2):
        pair = n[[i,j]]
        if abs(np.linalg.det(pair))>1e-12:
            candidates.append(np.linalg.solve(pair,b[[i,j]]))
    for c,r in zip(centers,radii):
        size = np.linalg.norm(point-c)
        if size>0:
            candidates.append(c+(point-c)*r/size)
        for normal,limit in zip(n,b):
            shift = limit-normal@c
            if abs(shift)<=r+TOL:
                base = c+shift*normal
                ortho = np.sqrt(max(0,r*r-shift*shift))*np.array([-normal[1],normal[0]])
                candidates.extend((base+ortho,base-ortho))
    for normal,limit in zip(n,b):
        candidates.append(point+normal*(limit-normal@point))
    a,c = centers
    r,s = radii
    d = np.linalg.norm(c-a)
    if d>0 and abs(r-s)-TOL<=d<=r+s+TOL:
        axis = (c-a)/d
        length = (r*r-s*s+d*d)/(2*d)
        middle = a+length*axis
        orth = np.sqrt(max(0,r*r-length*length))*np.array([-axis[1],axis[0]])
        candidates.extend((middle+orth,middle-orth))
    pts = np.array(candidates)
    valid = (pts@n.T<=b+TOL).all(axis=1)
    for c,r in zip(centers,radii):
        valid &= np.linalg.norm(pts-c,axis=1)<=r+TOL
    if not valid.any():
        return None
    pts = pts[valid]
    return pts[np.argmin(np.sum((pts-point)**2,axis=1))]


def walls(camera,yaw):
    n,b = profile()
    v = offset(0)
    phase = np.arctan2(n[:,1],n[:,0])[:,None]-np.arctan2(v[:,1],v[:,0])
    diff = (np.degrees(phase)-camera[2]-yaw[:,None,None]+180)%360-180
    support = np.linalg.norm(v,axis=1)*np.cos(np.radians(np.maximum(0,abs(diff)-1.25)))
    return b+3-1.25-RESERVE-n@camera[:2]-support.max(axis=2)


def diagnose(camera,original):
    """Specific to the registered fresh camera and fixed D geometry."""
    if (np.shape(camera)!=(3,) or np.shape(original)!=(3,) or
            not np.isfinite([camera,original]).all()):
        raise ValueError("invalid observation")
    n,_ = profile()
    radii = (4.,BORE-1.25-RESERVE)
    centers = (np.zeros(2),-camera[:2])
    if np.linalg.norm(camera[:2])>sum(radii)+TOL:
        return "bore_limit",None
    grid = np.linspace(-6,6,round(12/STEP)+1)
    for mode,yaws in (("xy",np.array([-6,-5,-4,0,4,5,6])),("yaw",grid)):
        candidates = []
        for yaw,right in zip(yaws,walls(camera,yaws)):
            p = project(original[:2],n,right,centers,radii)
            if p is not None:
                candidates.append(np.r_[p,yaw])
        if candidates:
            cost = np.sum(((np.array(candidates)-original)*[1,1,25*np.pi/180])**2,axis=1)
            action = candidates[np.argmin(cost)]
            if bounds(camera,action[None],1.25,1.25)[0][0]<RESERVE-1e-8:
                raise ValueError("projection outside uncertainty bound")
            return mode,action
    slack = np.linalg.norm(offset(0),axis=1).max()*np.radians(STEP/2)
    for right in walls(camera,grid):
        if project(original[:2],n,right+slack,centers,radii) is not None:
            return "unresolved",None
    return "joint_limit",None
