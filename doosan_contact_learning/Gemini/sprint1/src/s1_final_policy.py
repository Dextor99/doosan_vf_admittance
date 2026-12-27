"""PG-3T. No trial label, ground truth, score or simulated state in the interface."""
import numpy as np

from .a2_control import vision_action
from .a2_geometry import tolerance
from .a3_theorem import pad, TILT
from .a4_protocol import CONSERVATIVE
from .a6_gsp import BLIND, Decision, M1, PRIOR, M4, Policy, certify, fixed
from .a6_set_carving import event, initial
from .continuous_fusion import (CAP_NORMALS, CAPTURE, PHI, TINY, common_lp, envelope,
                                nearest, vertices, yaw_support)
from .s1_final_geometry import G5, cad, probability

PG, RIGID = "PG-3T", "PG-3T_rigid"
METHODS = (M1, PRIOR, M4, BLIND, PG)


def solve(v, parts, cap):
    """A6 certification, specializing the same outer-wall LP for the new CAD."""
    if v.fixture.name != G5:
        return certify(v, parts, cap)
    p, normals, bounds = cad(v.fixture)
    points, lo, hi, _ = envelope(parts)
    turns = np.r_[PHI, -(lo+hi)/2]
    rows = bounds-tolerance(v.fixture.outer)-yaw_support(p, normals, lo+turns, hi+turns)
    polys = [vertices(normals, b) for b in rows]
    feasible = any(len(q) for q in polys)
    options = []
    for turn, b, q in zip(turns, rows, polys):
        if feasible and not len(q):
            continue
        n = normals
        if cap and len(q):
            n = np.vstack((n, CAP_NORMALS))
            b = (q@n.T).max(axis=0)+cap*(CAPTURE@n.T).max(axis=0)
        sol, a, rhs = common_lp(n, b, points)
        options.append((sol[2], turn, a, rhs))
    best = max(s[0] for s in options)
    choices = []
    for margin, turn, a, rhs in options:
        if margin >= best-TINY:
            xy, cost = nearest(a, rhs, margin, -np.array(v.camera[:2]))
            choices.append((cost+abs(turn+v.camera[2])*25*np.pi/180, (*xy, turn), margin))
    _, action, g = min(choices, key=lambda item: item[0])
    return action, float(g), bool(feasible and g >= -TINY)


def outer_m4(v, reading):
    """A4 M4 rim-only formula with CAD radius, including the A3 tilt padding."""
    w = np.asarray(reading.wrench)
    a = vision_action(v.camera)
    if w[2] <= .35 or reading.z+20. < 19.5 or reading.z+20. > 41.5:
        return tuple(a)
    xy = (1000*np.array([-w[4], w[3]])+(20.-(reading.z+20.))*w[:2])/w[2]
    length = np.linalg.norm(xy)
    if length < 1.:
        return tuple(a)
    radius = np.linalg.norm(cad(v.fixture)[0], axis=1).max()
    hi = radius+pad(radius)
    dz = max(hi*np.sin(TILT), 20.-(reading.z+20.)+20.+.5)
    rho = (1000*CONSERVATIVE.torque+(20+hi)*CONSERVATIVE.force
           + dz*(np.linalg.norm(w[:2])+CONSERVATIVE.force))/w[2]
    weight = v.radius/(v.radius+rho)
    a[:2] = (1-weight)*a[:2]+weight*(-3.75*xy/length)
    return tuple(a)


def tier(ok, p_hit):
    return 1 if ok else 2 if p_hit >= .50 else 3


class Controller:
    def __init__(self, v, method=PG):
        if method not in (*METHODS, RIGID):
            raise ValueError(method)
        self.v, self.method = v, method
        self.branch = method
        self.route = {}

    def start(self):
        v = self.v
        if self.method in (PG, RIGID):
            cap = 0. if self.method == RIGID else min(.5, .5*v.bevel)
            p = probability(v.fixture, v.bevel, v.radius, v.yaw_error)
            parts = initial(v)
            action, margin, ok = solve(v, parts, cap)
            level = tier(ok, p)
            self.route = dict(p_hit=p, tier=level, phase_II=ok, cap=cap, margin=margin)
            if level == 1:
                self.branch = "phase_II"
                return Decision("phase_II", action, parts, margin)
            self.branch = M4 if level == 2 else BLIND
        self.delegate = Policy(v, self.branch)
        if v.fixture.name == G5 and self.branch in (PRIOR, BLIND):
            parts = initial(v)
            center, g, _ = solve(v, parts, 0.)
            if self.branch == PRIOR:
                return Decision("baseline", center, parts, g)
            first = (*center[:2], -(parts[0].lo+parts[-1].hi)/2)
            self.delegate.schedule = fixed(first, v.radius)
            return Decision("probe", first, [])
        return self.delegate.start()

    def observe(self, last, reading):
        if last.status != "probe":
            raise ValueError("not probing")
        if self.branch == M4 and self.v.fixture.name == G5 and event(self.v, reading) != "entered":
            return Decision("baseline", outer_m4(self.v, reading), [])
        return self.delegate.update(last, reading)
