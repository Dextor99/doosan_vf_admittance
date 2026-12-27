"""Phase-guided and fixed-budget policies. No plant or trial identifiers."""
from dataclasses import dataclass
from time import perf_counter_ns

import numpy as np
from scipy.spatial import ConvexHull

from .a2_control import vision_action
from .a4_baselines import baseline
from .a4_protocol import CONSERVATIVE, METHODS, SensorInput
from .a6_set_carving import area, carve, event, initial
from .continuous_fusion import (CAP_NORMALS, CAPTURE, PHI, TINY, common_lp, envelope,
                                lp, nearest, rigid_constraints, unit, vertices)

M1, PRIOR, M4 = METHODS[0], "M1_prior_clipped", METHODS[3]
BLIND, F1, F2, NO = "B_fixed_probe", "F1_GSP", "F2_GSP", "F2_GSP_no_cone"
GSP = (F1,F2,NO)
ALL = (M1,PRIOR,M4,BLIND,*GSP)
LIMIT = 4
CERTIFIED = ("phase_II","phase_IV","entered")
EXIT = "abstain_phase_V"


def capture(v, method):
    return min(.5,.5*v.bevel) if method in (F2,NO) else 0.


def certify(v, parts, cap):
    """A4 three-variable LP at all integer turns plus exact yaw centering."""
    points, lo, hi, _ = envelope(parts)
    n, rows = rigid_constraints(v.fixture,lo,hi)
    center = -(lo+hi)/2
    extra = rigid_constraints(v.fixture,lo+center,hi+center)[1][len(PHI)//2]
    turns = [*zip(PHI,rows),(center,extra)]
    polys = [vertices(n,b) for _,b in turns]
    yaw_ok = any(len(q) for q in polys)
    options = []
    for (turn,b),q in zip(turns,polys):
        if yaw_ok and not len(q):
            continue
        normals = n
        if cap and len(q):
            normals = np.vstack((n,CAP_NORMALS))
            b = (q@normals.T).max(axis=0)+cap*(CAPTURE@normals.T).max(axis=0)
        solution,a,rhs = common_lp(normals,b,points)
        options.append((solution[2],turn,a,rhs))
    best = max(x[0] for x in options)
    choices = []
    for margin,turn,a,rhs in options:
        if margin>=best-TINY:
            xy,cost = nearest(a,rhs,margin,-np.array(v.camera[:2]))
            choices.append((cost+abs(turn+v.camera[2])*25*np.pi/180,(*xy,turn),margin))
    _,action,margin = min(choices,key=lambda p:p[0])
    return action, float(margin), bool(yaw_ok and margin>=-TINY)


def chebyshev(poly):
    if area(poly)<1e-12:
        return poly.mean(axis=0)
    eq = ConvexHull(poly).equations
    return lp([0.,0.,-1.], np.c_[eq[:,:2],np.ones(len(eq))], -eq[:,2])[:2]


def test_point(parts):
    p = max(parts,key=lambda x:area(x.polygon))
    return (*-chebyshev(p.polygon),-(min(t.lo for t in parts)+max(t.hi for t in parts))/2)


def fixed(first, radius):
    pts = first[:2]+.6*radius*unit(3)
    return [first,*[(*(p/max(1.,np.linalg.norm(p)/8)),first[2]) for p in pts]]


@dataclass
class Decision:
    status: str
    action: tuple
    parts: list
    margin: float | None = None
    ms: float = 0.


class Policy:
    def __init__(self, v, method):
        self.v, self.method = v, method
        self.cap = capture(v,method)
        self.trials = []

    def start(self):
        v, method = self.v, self.method
        if method==M1:
            return Decision("baseline",tuple(vision_action(v.camera)),[])
        if method==M4:
            return Decision("probe",(0.,0.,-v.camera[2]),[])
        parts = initial(v)
        self.original = parts
        if not parts:
            return Decision(EXIT,tuple(vision_action(v.camera)),[])
        # Fixed and adaptive methods share the first center and exact yaw correction.
        first, margin, ok = certify(v,parts,0.)
        if method==PRIOR:
            return Decision("baseline",first,parts,margin)
        yaw = -(parts[0].lo+parts[-1].hi)/2
        probe = (*first[:2],yaw)
        if method==BLIND:
            self.schedule = fixed(probe,v.radius)
            return Decision("probe",probe,[])
        if self.cap:
            first,margin,ok = certify(v,parts,self.cap)
        return Decision("phase_II" if ok else "probe",first if ok else probe,parts,margin)

    def update(self, previous, reading):
        v, m = self.v,self.method
        kind = event(v,reading)
        self.trials.append((reading.depth,previous.action))
        k = len(self.trials)
        if kind=="entered":
            return Decision("entered",previous.action,previous.parts)
        if m==M4:
            obs = SensorInput(v.fixture,None,v.camera,v.radius,v.yaw_error,reading.z+20.,
                              reading.wrench,CONSERVATIVE)
            return Decision("baseline",tuple(baseline(M4,obs)["action"]),[])
        if m==BLIND:
            if kind=="bevel":
                return Decision("blind_bevel",previous.action,[])
            if k==LIMIT:
                return Decision("blind_deepest",max(self.trials,key=lambda x:x[0])[1],[])
            return Decision("probe",self.schedule[k],[])
        parts = carve(v,previous.parts,previous.action,reading,m!=NO)
        if not parts:
            # Contradictory evidence is an abstention, never a vacuous certificate.
            return Decision(EXIT,certify(v,self.original,self.cap)[0],[])
        action, margin, ok = certify(v,parts,self.cap)
        if ok:
            return Decision("phase_IV",action,parts,margin)
        if k==LIMIT:
            return Decision(EXIT,action,parts,margin)
        return Decision("probe",test_point(parts),parts,margin)

    def decide(self, previous=None, reading=None):
        t = perf_counter_ns()
        result = self.start() if previous is None else self.update(previous,reading)
        result.ms = (perf_counter_ns()-t)/1e6
        if np.linalg.norm(result.action[:2])>8.000001 or abs(result.action[2])>10.:
            raise ValueError("budget")
        return result
