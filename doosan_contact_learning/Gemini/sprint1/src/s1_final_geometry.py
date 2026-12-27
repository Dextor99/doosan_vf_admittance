"""Frozen S1-Final CAD and centered chamfer-hit prior. Coordinates in mm."""
from functools import lru_cache

import numpy as np

from .a2_geometry import Fixture, solids, walls
from .a6_protocol import plant
from .a6_set_carving import area
from .continuous_fusion import OUTER_DISK, clip, rotation

G5 = "G5_asym_pentagon"
PENTAGON = ((-32., -22.), (32., -22.), (32., 8.), (18., 22.), (-24., 22.))


@lru_cache(None)
def cad(f):
    if f.inner is not None:
        raise ValueError("external slots only")
    if f.name != G5:
        return solids(f)[0][::2, :2], *walls(f)
    p = np.array(PENTAGON)
    edge = np.roll(p, -1, axis=0)-p
    n = edge[:, [1, 0]]*[1., -1.]
    n /= np.linalg.norm(n, axis=1)[:, None]
    return p, n, (n*p).sum(axis=1)+f.outer


def specimen(f, pose, bevel):
    if f.name != G5:
        return plant(f, pose, bevel)
    # Reuse only the five-wall extrusion template. Replace all faces and the part.
    d = plant(Fixture("G4_cut_rect", None, f.outer), pose, bevel)
    _, normals, bounds = cad(f)
    for wall, n, b in zip(d.parts[1:-1], normals, bounds, strict=True):
        wall.pos = (*map(float, n*b), 0.)
        wall.angles = (90., 0., float(np.degrees(np.arctan2(n[1], n[0]))))
    d.parts[-1].name = G5
    d.parts[-1].outline = PENTAGON
    return d


def disk_area(poly, radius):
    """Green's theorem. Split each edge at the circle, sum triangles and sectors."""
    total = 0.
    rr = radius**2
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        u = b-a
        aa = u@u
        if aa < 1e-24:
            continue
        h = a@u
        det = h*h-aa*(a@a-rr)
        t = [0.]
        if det > 0.:
            t.extend(x for x in ((-h-np.sqrt(det))/aa, (-h+np.sqrt(det))/aa) if 0. < x < 1.)
        t.append(1.)
        for i, j in zip(t, t[1:]):
            x, y = a+i*u, a+j*u
            cross = x[0]*y[1]-x[1]*y[0]
            mid = (x+y)*.5
            total += cross if mid@mid < rr else rr*np.arctan2(cross, x@y)
    return abs(total)*.5


def probability(f, bevel, radius, yaw_error, step=.25, polygon=False):
    """Composite four-node Gauss-Legendre on each side of zero. No sampled translations."""
    if radius <= 0 or yaw_error < 0 or step <= 0:
        raise ValueError("invalid uncertainty")
    p, n, b = cad(f)
    disk = OUTER_DISK*radius
    scale = area(disk) if polygon else np.pi*radius**2
    def fraction(theta):
        bound = b+bevel-(p@rotation(theta)@n.T).max(axis=0)
        if bound.min() >= np.linalg.norm(disk[0]):
            return 1.
        q = clip(disk, n, bound)
        if len(q) < 3:
            return 0.
        return (area(q) if polygon else disk_area(q, radius))/scale
    if yaw_error == 0:
        return fraction(0.)
    m = int(np.ceil(yaw_error/step))
    dx = yaw_error/m
    x, w = np.polynomial.legendre.leggauss(4)
    value = sum(weight*fraction((j+.5+.5*node)*dx)
                for j in range(-m, m) for node, weight in zip(x, w))/(4*m)
    return float(np.clip(value, 0., 1.))
