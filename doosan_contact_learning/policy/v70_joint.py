"""Finite camera and force hypotheses for the native V2 six-DOF diagnostic."""
import numpy as np
from assembly_lab.geometry import offset, profile


def ring(radius, n):
    angles = np.arange(n)*2*np.pi/n
    return np.round(radius*np.column_stack((np.cos(angles),np.sin(angles))),12)


ERRORS = np.array([[x,y,a] for x,y in ring(3,8) for a in (-1.5,1.5)])
LATERAL = np.unique(np.vstack((ring(4,24), [[x/2,y/2] for x in range(-8,9)
                                         for y in range(-8,9) if x*x+y*y<=64])),axis=0)
RESIDUAL = np.array([-1.5,0.,1.5])
METHODS = ("B4-A","B5-N","V7","首触方向")


def signature(samples, height):
    """Estimate corrective bearing from the settled window or its trigger."""
    loaded = samples[1:][samples[1:,2]>.2]
    settled = len(loaded)>=3
    value = np.median(loaded,axis=0) if settled else samples[0]
    fx,fy,fz,mx,my = value[:5]
    if height[int(settled)]<45 or fz<=.2:
        return None
    arm = np.array([-my-.02*fx,mx-.02*fy])*1000/fz
    size = np.linalg.norm(arm)
    return arm/size if size>=8 else None


def compatible(camera, bearing):
    states = camera-ERRORS
    if bearing is None:
        return states,np.arange(len(states))
    xy = states[:,:2]
    distance = np.linalg.norm(xy,axis=1)
    keep = ((distance>=2.5)&(distance<=6.5)&
            (xy@(-bearing)>=distance*np.cos(np.radians(25))))
    return states,np.flatnonzero(keep)


def margins(states, actions):
    """Return signed margins [state, action], using a bore incircle bound."""
    n,b = profile()
    points = offset(0)
    xy = states[:,None,:2]+actions[None,:,:2]
    angles,ids = np.unique(np.round(states[:,None,2]+actions[None,:,2],10),return_inverse=True)
    c,s = np.cos(np.radians(angles)),np.sin(np.radians(angles))
    rot = np.stack((c,s,-s,c),axis=1).reshape(-1,2,2)
    support = ((points@rot)@n.T).max(axis=1)
    rim = (b+3-support[ids.reshape(xy.shape[:2])]-xy@n.T).min(axis=2)
    inner = 25*np.cos(np.pi/48)-22-np.linalg.norm(xy,axis=2)
    return np.minimum(rim,inner)


def select(camera, samples, height):
    bearing = signature(samples,height)
    states,keep = compatible(camera,bearing)
    actions = np.array([[x,y,a-camera[2]] for x,y in LATERAL for a in RESIDUAL])
    scale = np.array([1.,1.,25*np.pi/180])
    size = np.sum((actions*scale)**2,axis=1)
    cost = np.sum(((actions+camera)*scale)**2,axis=1)+.001*size
    order = np.lexsort((np.arange(len(size)),size,cost))
    values = margins(np.vstack((camera,states)),actions)
    nominal = values[0]
    worst = values[1+keep].min(axis=0) if len(keep) else np.full(len(actions),np.nan)

    def first(bounds):
        valid = order[bounds[order]>=.1]
        return int(valid[0]) if valid.size else None

    target = np.zeros(2) if bearing is None else 4*bearing
    direct = np.sum(((actions-np.r_[target,-camera[2]])*scale)**2,axis=1)
    choices = dict(zip(METHODS,[int(order[0]),first(nominal),first(worst),int(direct.argmin())]))
    return choices,dict(actions=actions,cost=cost,nominal=nominal,worst=worst,
                        margins=values,states=states,keep=keep,
                        bearing=np.zeros(2) if bearing is None else bearing)


def continuous(states, camera_yaw):
    """Inscribed 96-gon LP for a conservative grid-exit diagnostic."""
    from scipy.optimize import linprog
    if not len(states):
        return None
    normals = ring(1,96)
    apothem = np.cos(np.pi/96)
    n,b = profile()
    matrix = np.vstack((np.c_[n,np.ones(len(n))],
                        np.c_[normals,np.full(len(normals),apothem)],
                        np.c_[normals,np.zeros(len(normals))]))
    bore = (25*np.cos(np.pi/48)-22)*apothem-(states[:,:2]@normals.T).max(axis=0)
    best, action = .1, None
    for turn in RESIDUAL-camera_yaw:
        a = np.radians(states[:,2]+turn)
        c,s = np.cos(a),np.sin(a)
        rot = np.stack((c,s,-s,c),axis=1).reshape(-1,2,2)
        points = offset(0)@rot+states[:,None,:2]
        wall = b+3-(points@n.T).max(axis=(0,1))
        solution = linprog([0,0,-1],A_ub=matrix,
                           b_ub=np.r_[wall,bore,np.full(len(normals),4*apothem)],
                           bounds=(None,None))
        if not solution.success:
            raise ValueError(solution.message)
        candidate = np.r_[solution.x[:2],turn]
        value = float(margins(states,candidate[None]).min())
        if np.linalg.norm(candidate[:2])<=4+1e-9 and value>=best:
            best, action = value, candidate
    return action


def additional(camera, choices, data):
    """Compare an unfiltered fused estimate and a grid-exit LP."""
    kept = data["states"][data["keep"]]
    actions = data["actions"]
    if not len(kept):
        return {"相容均值":None,"连续平移":None}
    scale = np.array([1.,1.,25*np.pi/180])
    size = np.sum((actions*scale)**2,axis=1)
    cost = np.sum(((actions+kept.mean(axis=0))*scale)**2,axis=1)+.001*size
    mean = int(np.lexsort((np.arange(len(size)),size,cost))[0])
    j = choices["V7"]
    if j is None:
        candidate = continuous(kept,camera[2])
        if candidate is not None:
            j = len(actions)
            data["actions"] = np.vstack((actions,candidate))
            v = margins(np.vstack((camera,data["states"])),candidate[None])
            data["margins"] = np.column_stack((data["margins"],v))
            data["nominal"] = np.r_[data["nominal"],v[0,0]]
            data["worst"] = np.r_[data["worst"],v[1+data["keep"]].min()]
            value = np.sum(((candidate+camera)*scale)**2)+.001*np.sum((candidate*scale)**2)
            data["cost"] = np.r_[data["cost"],value]
    return {"相容均值":mean,"连续平移":j}
