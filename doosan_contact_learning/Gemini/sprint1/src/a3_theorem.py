"""Theorem 1 V1.1. Geometry in mm, force in N, torque input in N m."""
from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from .a2_geometry import Fixture, solids, walls

EPS_F, EPS_TAU = .15, .01
Z_MM = -20.
T_MAX = 6.
# Known independent roll/pitch limits. No fit to measured poses or contact identities.
TILT = np.arccos(np.cos(np.deg2rad(.5))**2)
D12_FIXTURE = Fixture("D12", 3., 3.)


def wrap(degrees):
    return (degrees+180.) % 360.-180.


def bearing(point):
    if np.linalg.norm(point[:2]) < 1e-12:
        raise ValueError("undefined bearing")
    return float(np.degrees(np.arctan2(point[1], point[0])))


@dataclass(frozen=True)
class Band:
    lo: float
    hi: float
    z: float = Z_MM

    def __post_init__(self):
        if not 0 < self.lo <= self.hi:
            raise ValueError("invalid radial interval")

    def distance(self, point):
        r = np.linalg.norm(point)
        return max(self.lo-r, r-self.hi, 0.)


def pad(radius):
    return abs(Z_MM)*np.sin(TILT)+radius*(1-np.cos(TILT))


@lru_cache(maxsize=16)
def bands(f):
    """Radial outer approximations of the CAD sets, allowing all headings."""
    result = {}
    if f.inner is not None:
        hole = solids(f)[1]
        result["post"] = Band(float(-hole[:, 2].max()-pad(25)), 25-f.inner+T_MAX)
    if f.outer is not None:
        radius = np.linalg.norm(solids(f)[0][:, :2], axis=1).max()
        result["rim"] = Band(float(walls(f)[1].min()-T_MAX), float(radius+pad(radius)))
    return result


def invert(w, z=Z_MM):
    if w[2] <= EPS_F:
        raise ValueError("insufficient axial force")
    return (1000*np.array([-w[4], w[3]])+z*np.asarray(w[:2]))/w[2]


@dataclass(frozen=True)
class Estimate:
    xy: np.ndarray
    rho: float
    alpha: float | None
    dz: float
    compatible: bool


def estimate(w, band, tilted=True):
    xy = invert(w, band.z)
    dz = float(band.hi*np.sin(TILT)) if tilted else 0.
    numerator = (1000*EPS_TAU+(abs(band.z)+band.hi)*EPS_F
                 + dz*(np.linalg.norm(w[:2])+EPS_F))
    rho = float(numerator/w[2])
    alpha = float(np.degrees(np.arcsin(rho/band.lo))) if rho < band.lo else None
    return Estimate(xy, rho, alpha, dz, bool(band.distance(xy) <= rho))


def annulus_distance(a, b, shift):
    d = np.linalg.norm(shift)
    return float(max(a.lo-b.hi-d, b.lo-a.hi-d, d-a.hi-b.hi, 0.))


def separate(w, post, rim):
    """Force-only sufficient test. Also retain pointwise compatibility separately."""
    a, b = estimate(w, post), estimate(w, rim)
    shift = (post.z-rim.z)*np.asarray(w[:2])/w[2]
    gap = annulus_distance(post, rim, shift)
    strict = gap > a.rho+b.rho
    if strict and a.compatible and b.compatible:
        raise AssertionError("strict separation cannot admit two modes")
    if not strict:
        label = "overlap"
    elif a.compatible:
        label = "post"
    elif b.compatible:
        label = "rim"
    else:
        label = "empty"
    return dict(mode_result=label, post_compatible=a.compatible, rim_compatible=b.compatible,
                mode_distance_mm=gap, rho_post_mm=a.rho, rho_rim_mm=b.rho,
                separation_margin_mm=gap-a.rho-b.rho)


def clipped(poly, n, b):
    """Convex polygon intersected with n·p >= b (including tangency)."""
    out = []
    prev = poly[-1]
    h = prev@n-b
    for point in poly:
        k = point@n-b
        if (h < 0) != (k < 0):
            out.append(prev+h/(h-k)*(point-prev))
        if k >= 0:
            out.append(point)
        prev, h = point, k
    return np.array(out)


def polygon_distance(poly, point):
    if not len(poly):
        return np.inf
    edge = np.roll(poly, -1, axis=0)-poly
    rel = point-poly
    cross = edge[:, 0]*rel[:, 1]-edge[:, 1]*rel[:, 0]
    if np.any(cross > 0) and np.all(cross >= 0):
        return 0.
    frac = np.clip((rel*edge).sum(axis=1)/np.maximum(1e-24, (edge*edge).sum(axis=1)), 0, 1)
    return float(np.linalg.norm(rel-frac[:, None]*edge, axis=1).min())


def boundary_distance(f, xy, translation, yaw_deg):
    """Distance to a candidate state's projected outer contact patch.

    Enclose the part by its yaw-rotated CAD halfspaces with tilt padding.
    Intersect with the union of rim halfspaces translated to the part origin.
    This is an outer approximation: it allows bevel and top-face support.
    """
    if f.outer is None:
        raise ValueError("rim required")
    n, b = walls(f)
    radius = np.linalg.norm(solids(f)[0][:, :2], axis=1).max()
    support = (solids(f)[0][:, :2]@n.T).max(axis=0)+pad(radius)
    points = np.array([np.linalg.solve(n[[i-1, i]], support[[i-1, i]]) for i in range(len(n))])
    c, s = np.cos(np.deg2rad(yaw_deg)), np.sin(np.deg2rad(yaw_deg))
    poly = points @ np.array([[c, s], [-s, c]])
    return min(polygon_distance(clipped(poly, normal, d), xy)
               for normal, d in zip(n, b-n@translation))
