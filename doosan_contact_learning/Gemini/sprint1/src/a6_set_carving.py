"""Observation-only continuous geometry for guarded vertical probing. Units mm, deg, N."""
from dataclasses import dataclass

import numpy as np

from .a2_geometry import Fixture, solids, walls
from .continuous_fusion import CIRCLE, OUTER_DISK, Piece, clip, cut, rotation, STEP_DEG

DROP, EXCL, INCL = .40, .60, .50
MU_MAX = .25
LATERAL = .50
EPS_F = .15
WORKSPACE = 7.


@dataclass(frozen=True)
class Vision:
    fixture: Fixture
    bevel: float
    camera: tuple
    radius: float
    yaw_error: float


@dataclass(frozen=True)
class Reading:
    z: float  # bottom height, not center height
    wrench: tuple

    @property
    def depth(self):
        return 20.-self.z


def initial(v):
    x,y,yaw = v.camera
    base = clip(WORKSPACE*OUTER_DISK, CIRCLE, v.radius+CIRCLE@[x,y])
    lo, hi = max(-6., yaw-v.yaw_error), min(6., yaw+v.yaw_error)
    if lo>hi or not len(base):
        return []
    edges = np.linspace(lo,hi,max(1,int(np.ceil((hi-lo)/STEP_DEG)))+1)
    return [Piece("rim",a,b,base) for a,b in zip(edges,edges[1:])]


def area(p):
    return .5*abs(float(p[:-1,0]@p[1:,1]-p[:-1,1]@p[1:,0]+p[-1,0]*p[0,1]-p[-1,1]*p[0,0]))


def volume(parts):
    # Disjoint interiors within each slab. No multiple counting of overlapping faces.
    return sum(area(p.polygon)*(p.hi-p.lo) for p in parts)


def exterior(poly, normals, limits):
    """Disjoint first-violated-face partition of the closed complement.

    Keep contacts on equality. Retain even microscopic remnants for certification.
    """
    rest = poly
    for n,b in zip(normals, limits):
        outer = cut(rest, -n, -b)
        if len(outer):
            yield outer
        rest = cut(rest,n,b)
        if not len(rest):
            break


def plausible(normals, force):
    """Conservative union of possible single faces and adjacent-pair bands.

    At 45 degrees the projected friction half-angle is asin(sqrt(2)*mu).
    Keep a full 90 degrees plus the measurement uncertainty. Adjacent double
    contacts only need one consistent band to survive the existential union.
    """
    f = -np.asarray(force[:2])
    length = np.linalg.norm(f)
    if length <= LATERAL:
        return np.ones(len(normals),dtype=bool)
    half = np.arcsin(np.sqrt(2.)*MU_MAX)
    angle = max(np.pi/2, half)+np.arcsin(EPS_F/length)
    return normals@f >= length*np.cos(angle)-1e-10


def event(v, reading):
    if reading.depth>v.bevel+INCL:
        return "entered"
    return "top" if reading.depth<=DROP else "bevel"


def carve(v, parts, action, reading, cone=True, *, all_bands=False):
    """All offsets are absolute relative to the shared leveled high reference."""
    kind = event(v,reading)
    if kind=="entered":
        return parts
    normals, b = walls(v.fixture)
    hull = solids(v.fixture)[0][::2,:2]
    radius = np.linalg.norm(hull,axis=1).max()
    active = plausible(normals,reading.wrench) if cone else np.ones(len(b),dtype=bool)
    answer = []
    for p in parts:
        mid = (p.lo+p.hi)/2+action[2]
        delta = 2*radius*np.sin(np.deg2rad(p.hi-p.lo)/4)
        rhs = b-(hull@rotation(mid)@normals.T).max(axis=0)-normals@action[:2]
        if kind=="top":
            cells = exterior(p.polygon,normals,rhs+v.bevel-EXCL-delta)
        else:
            local = rhs+max(0.,v.bevel-reading.depth)
            poly = clip(p.polygon,normals,local+INCL+delta)
            if not len(poly):
                continue
            # §4.10 height-only ablation. all_bands is a separate diagnostic.
            cells = (exterior(poly,normals[active],(local-INCL-delta)[active])
                     if cone or all_bands else [poly])
        answer.extend(Piece("rim",p.lo,p.hi,q) for q in cells)
    return answer
