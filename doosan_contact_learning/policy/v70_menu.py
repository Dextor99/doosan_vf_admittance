"""Development comparison at a common probe. Distances mm, angles rad."""
import numpy as np
from contact_sim.v70_fixture import P,N,W,BN,BB,POST,D,H
from .v70_b4r import axial_target

GRID = np.array([(x,y,np.radians(a)) for x in range(-6,7) for y in range(-6,7)
                 if x*x+y*y<=36 for a in range(-8,9)],float)


def margin(states):
    """Worst signed containment of both polygon pairs at the straight walls."""
    x,y,t = np.asarray(states).T
    c,s = np.cos(t),np.sin(t)
    # Transform part vertices into the fixture and post vertices into the part.
    outer = np.full(len(x),np.inf)
    for (nx,ny),b in zip(N,W):
        h = np.max(np.outer(nx*c+ny*s,P[:,0])+np.outer(ny*c-nx*s,P[:,1]),axis=1)
        outer = np.minimum(outer,b-h-nx*x-ny*y)
    # Post and bore concentric reference, rotated bore normals in fixture frame.
    for (nx,ny),b in zip(BN,BB):
        u,v = nx*c-ny*s,ny*c+nx*s
        h = np.max(np.outer(u,POST[:,0])+np.outer(v,POST[:,1]),axis=1)
        outer = np.minimum(outer,b-h+u*x+v*y)
    return outer


def rank(pose, wrench, estimate, g, scale):
    # All methods receive the same neutral target lattice in encoder coordinates.
    estimate = np.asarray(estimate,dtype=float)
    current = pose[[0,1,3]]
    delta = GRID-current
    step = np.clip(delta,[-.45,-.45,-.015],[.45,.45,.015])
    w = wrench/scale
    target = axial_target(w,increment=.04,limit=.6,reaction_sign=1)
    base = g@np.r_[pose[:3],0,0,pose[3]/.1,w,np.zeros(6),1.]
    predicted = base + .65*g[:,14] + (step/[1,1,.1])@g[:,[12,13,17]].T
    force = np.sum((predicted-target)**2,axis=1)
    # Moment-based estimate of eccentric normal load. Inner and outer contacts
    # have opposite corrective directions. No force-dependent candidate generation.
    arm = np.array([-wrench[4],wrench[3]])*1000/max(.2,wrench[2])
    correction = np.zeros(2)
    if wrench[2]>.2 and np.linalg.norm(arm)>8:
        correction = (1 if pose[2]>(D+H)/2 else -1)*arm/np.linalg.norm(arm)
    extra = .6*np.sum((delta[:,:2]-4*correction)**2,axis=1) if correction.any() else 0
    vision = np.sum(((GRID+estimate)*[1,1,25])**2,axis=1)
    amplitude = np.sum((GRID*[1,1,25])**2,axis=1)
    cost = force+vision+.001*amplitude
    order = np.lexsort((np.arange(len(cost)),amplitude,cost))
    # Bounded discrete camera errors: four cardinal translations and two yaw signs.
    nominal = margin(GRID+estimate)
    worst = nominal.copy()
    for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)):
        for a in (-2,2):
            worst = np.minimum(worst,margin(GRID+estimate+[dx,dy,np.radians(a)]))
    def first(values,shortlist=order):
        valid = shortlist[values[shortlist]>=0]
        return int(valid[0]) if len(valid) else None
    enhanced = np.lexsort((np.arange(len(cost)),amplitude,cost+extra))
    high = np.sum(((GRID+.75*estimate)*[1,1,25])**2,axis=1)
    return dict(moment=int(enhanced[0]),MN=first(nominal,enhanced),MV=first(worst,enhanced),
                A=int(order[0]),N=first(nominal),V7=first(worst),
                visual=int(np.argmin(vision+.001*amplitude)),
                initial=int(np.argmin(amplitude)),force=int(np.argmin(force+.001*amplitude)),
                H=int(np.argmin(high))), cost,nominal,worst
