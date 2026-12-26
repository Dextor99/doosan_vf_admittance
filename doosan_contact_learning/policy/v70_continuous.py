"""V2 planar target bounds for a continuous translation disk and yaw interval."""
import numpy as np
from assembly_lab.geometry import profile, offset

BORE = 25*np.cos(np.pi/48)-22
RESERVE = .1


def bounds(camera, actions, radius, span):
    """Return lower bounds and a support witness per target, mm and degrees."""
    camera, actions = np.asarray(camera,float), np.asarray(actions,float)
    if (camera.shape!=(3,) or actions.ndim!=2 or actions.shape[1]!=3 or not len(actions)
            or not np.isfinite(camera).all() or not np.isfinite(actions).all()
            or not np.isfinite([radius,span]).all() or radius<0 or not 0<=span<=180):
        raise ValueError("invalid V2 uncertainty or targets")
    n,b = profile()
    vertices = offset(0)
    preferred = np.degrees(np.arctan2(n[:,1],n[:,0])[:,None]-
                           np.arctan2(vertices[:,1],vertices[:,0]))
    target = actions+camera
    angles, ids = np.unique(target[:,2], return_inverse=True)
    diff = (preferred-angles[:,None,None]+180)%360-180
    delta = np.clip(diff,-span,span)
    proj = np.linalg.norm(vertices,axis=1)*np.cos(np.radians(diff-delta))
    walls = b+3-proj.max(axis=2)[ids]-target[:,:2]@n.T
    length = np.linalg.norm(target[:,:2],axis=1)
    gaps = np.column_stack((walls,BORE-length))
    edge = gaps.argmin(axis=1)
    radial = edge==len(n)
    wall = edge%len(n)
    vertex = proj[ids,wall].argmax(axis=1)
    yaw = delta[ids,wall,vertex]
    yaw[radial] = 0
    direction = n[wall].copy()
    valid = radial & (length>0)
    direction[valid] = target[valid,:2]/length[valid,None]
    return gaps.min(axis=1)-radius,edge,np.column_stack((direction*radius,yaw))


def choose(camera,actions,cost,radius,span):
    """Identical ranking for unrestricted, nominal and robust selection."""
    actions = np.asarray(actions,float)
    cost = np.asarray(cost,float)
    if cost.shape!=(len(actions),) or not np.isfinite(cost).all():
        raise ValueError("one finite cost per action required")
    nominal = bounds(camera,actions,0.,0.)[0]
    robust,edge,witness = bounds(camera,actions,radius,span)
    size = np.sum((actions*[1.,1.,25*np.pi/180])**2,axis=1)
    order = np.lexsort((np.arange(len(cost)),size,cost))
    def first(values):
        subset = order[values[order]>=RESERVE]
        return int(subset[0]) if subset.size else None
    return (dict(A=int(order[0]),N=first(nominal),C=first(robust)),
            dict(nominal=nominal,robust=robust,edge=edge,witness=witness,order=order))
