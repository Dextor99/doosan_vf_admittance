"""S1-A4 online CAD backprojection and three-variable robust linear programs.

No simulator, trial identity or pose truth is an input. All lengths are in mm.
The feasible poses are a UNION of convex pieces. The maximum of their support
functions imposes the INTERSECTION of all compatible action constraints.
"""
from dataclasses import dataclass
from time import perf_counter_ns

import numpy as np
from scipy.optimize import linprog
from scipy.spatial import ConvexHull

from .a2_geometry import solids, tolerance, walls
from .a3_theorem import bands, pad
from .a4_baselines import inversion, modes

PHI = np.arange(-10., 11.)
TMAX = 6.
STEP_DEG = .5
TINY = 1e-8


def unit(n, offset=0.):
    a = 2*np.pi*(np.arange(n)+offset)/n
    return np.column_stack((np.cos(a), np.sin(a)))


CIRCLE = unit(32)
OUTER_DISK = unit(32, .5)/np.cos(np.pi/32)
STROKE = unit(64, .5)
STROKE_B = np.full(64, 8*np.cos(np.pi/64))
CAPTURE = unit(16)
CAP_NORMALS = unit(16, .5)


def cut(poly, normal, limit):
    """Closed half-plane n·p <= limit, retaining tangencies."""
    if len(poly) == 0:
        return poly
    dist = poly@normal-limit
    inside = dist <= 1e-10
    if inside.all():
        return poly
    if not inside.any():
        return poly[:0]
    out = []
    for i in range(len(poly)):
        if inside[i] != inside[i-1]:
            t = dist[i-1]/(dist[i-1]-dist[i])
            out.append(poly[i-1]+np.clip(t, 0., 1.)*(poly[i]-poly[i-1]))
        if inside[i]:
            out.append(poly[i])
    return np.array(out)


def clip(poly, normals, limits):
    for normal, limit in zip(normals, limits):
        poly = cut(poly, normal, limit)
        if not len(poly):
            break
    return poly


def rotation(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([[c, s], [-s, c]])


@dataclass
class Piece:
    mode: str
    lo: float
    hi: float
    polygon: np.ndarray


def domain(obs, vision):
    bound = 8. if obs.post_height is not None else 6.
    prior = TMAX*OUTER_DISK
    if not vision:
        return prior, -bound, bound
    x, y, yaw = obs.camera
    poly = clip(prior, CIRCLE, obs.radius+CIRCLE@[x, y])
    return poly, max(-bound, yaw-obs.yaw_error), min(bound, yaw+obs.yaw_error)


def post_patch(base, xy, rho, band, radius):
    """Outer projection of ||t+q||<=R, ||q-xy||<=rho and ||q||>=band.lo."""
    if band.distance(xy) > rho:
        return base[:0]
    # Eliminate q. 2 t·xy <= R²-r_min² + max_{0<=s<=6}(2 rho s-s²).
    s = min(TMAX, rho)
    result = cut(base, 2*xy, radius**2-band.lo**2+2*rho*s-s*s)
    return clip(result, CIRCLE, radius+rho-CIRCLE@xy)


def rim_pieces(fixture, base, lo, hi, xy, rho):
    """Continuous slab enclosure of A3 boundary_distance <= rho.

    A possible contact q must lie both in the measured ball and in the rotated
    part projection. For each rim face j, eliminate q by maximizing n_j·q on
    that intersection. The candidate translations then obey n_j·t >= b_j-max.
    """
    normals, b = walls(fixture)
    hull = solids(fixture)[0][::2, :2]
    radius = np.linalg.norm(hull, axis=1).max()
    support = (hull@normals.T).max(axis=0)+pad(radius)
    edges = np.linspace(lo, hi, max(1, int(np.ceil((hi-lo)/STEP_DEG)))+1)
    disk = xy+rho*OUTER_DISK
    for lower, upper in zip(edges, edges[1:]):
        # Chord bound covers all rotations inside this slab, including its ends.
        extra = 2*radius*np.sin(np.deg2rad(upper-lower)/4)
        a = normals@rotation((upper+lower)/2)
        patch = clip(disk, a, support+extra)
        if not len(patch):
            continue
        for n, threshold in zip(normals, b-(patch@normals.T).max(axis=0)):
            possible = cut(base, -n, -threshold)
            if len(possible):
                yield Piece("rim", float(lower), float(upper), possible)


def project(obs, source="joint"):
    """Enclose X_V, X_F, or X_V intersect X_F without sampling translations."""
    if source not in ("joint", "vision", "force"):
        raise ValueError(source)
    base, lo, hi = domain(obs, source != "force")
    if not len(base) or lo > hi:
        return []
    if source == "vision":
        return [Piece("vision", lo, hi, base)]
    parts = []
    for mode in modes(obs):
        xy, rho = inversion(obs, mode)
        if xy is None:
            parts.append(Piece(mode, lo, hi, base))
        elif mode == "post":
            candidate = post_patch(base, xy, rho, bands(obs.fixture)["post"],
                                   25.-obs.fixture.inner)
            if len(candidate):
                parts.append(Piece(mode, lo, hi, candidate))
        else:
            parts.extend(rim_pieces(obs.fixture, base, lo, hi, xy, rho))
    return parts


def envelope(pieces):
    if not pieces:
        raise ValueError("empty information set")
    points = np.vstack([p.polygon for p in pieces])
    # Support of the union equals support of its convex hull.
    hull = ConvexHull(points) if len(points) >= 3 and np.linalg.matrix_rank(points-points[0]) == 2 else None
    return (points[hull.vertices] if hull else points, min(p.lo for p in pieces),
            max(p.hi for p in pieces), float(hull.volume) if hull else 0.)


def yaw_support(vertices, normals, lo, hi):
    """Exact maximum over continuous yaw intervals (degrees), including interior extrema."""
    r = np.linalg.norm(vertices, axis=1)
    beta = np.arctan2(vertices[:, 1], vertices[:, 0])
    gamma = np.arctan2(normals[:, 1], normals[:, 0])
    center = np.deg2rad(np.atleast_1d((lo+hi)/2))[:, None, None]
    half = np.deg2rad(np.atleast_1d((hi-lo)/2))[:, None, None]
    angle = (center+beta-gamma[:, None]+np.pi) % (2*np.pi)-np.pi
    return (r*np.cos(np.maximum(0., np.abs(angle)-half))).max(axis=2)


def rigid_constraints(fixture, lo, hi):
    normals, b = walls(fixture)
    hull = solids(fixture)[0][::2, :2]
    rhs = b-tolerance(fixture.outer)-yaw_support(hull, normals, lo+PHI, hi+PHI)
    if fixture.inner is not None:
        # Inscribed polygon for the translation circle guaranteed by the
        # actual faceted bore apothem and the circumscribed post radius.
        radius = -solids(fixture)[1][:, 2].max()-(25-fixture.inner)-tolerance(fixture.inner)
        normals = np.vstack([normals, CAP_NORMALS])
        rhs = np.c_[rhs, np.full((len(PHI), 16), radius*np.cos(np.pi/16))]
    return normals, rhs


def vertices(normals, b):
    """All feasible intersections of pairs of nonparallel straight walls."""
    i, j = np.triu_indices(len(normals), 1)
    a, c = normals[i], normals[j]
    det = a[:, 0]*c[:, 1]-a[:, 1]*c[:, 0]
    valid = np.abs(det) > 1e-10
    xy = (b[i, None]*c[:, ::-1]-b[j, None]*a[:, ::-1])*[1., -1.]
    points = xy[valid]/det[valid, None]
    return points[(points@normals.T <= b+TINY).all(axis=1)]


def lp(objective, a, b):
    result = linprog(objective, A_ub=a, b_ub=b, bounds=(None, None), method="highs-ds")
    if not result.success:
        raise ArithmeticError(result.message)
    return result.x


def common_lp(normals, bounds, points, limited=True):
    """Maximize g in (ux,uy,g) for ALL pieces, with an inscribed stroke disk."""
    right = bounds-(points@normals.T).max(axis=0)
    a = np.c_[normals, np.ones(len(normals))]
    if limited:
        a = np.vstack([a, np.c_[STROKE, np.zeros(len(STROKE))]])
        right = np.r_[right, STROKE_B]
    solution = lp([0., 0., -1.], a, right)
    return solution, a, right


def nearest(a, right, margin, target):
    """Lexicographic second LP: minimize L-infinity distance to visual target."""
    limit = right-a[:, 2]*(margin-1e-8)
    axes = np.vstack([np.eye(2), -np.eye(2)])
    lhs = np.vstack([np.c_[a[:, :2], np.zeros(len(a))], np.c_[axes, -np.ones(4)]])
    u = lp([0., 0., 1.], lhs, np.r_[limit, axes@target])
    return u[:2], u[2]


def optimize(fixture, pieces, cap, target):
    points, lo, hi, area = envelope(pieces)
    normals, rhs = rigid_constraints(fixture, lo, hi)
    candidates = []
    # Require a common rigid-wall translation across the whole yaw envelope.
    # Never expand an empty polygon, even for a large capture allowance.
    polygons = [vertices(normals, b) for b in rhs]
    yaw_ok = any(len(q) for q in polygons)
    for phi, b, q in zip(PHI, rhs, polygons):
        if yaw_ok and not len(q):
            continue
        n = normals
        if len(q) and cap:
            # Exact supporting halfspaces of Q + inscribed 16-gon capture set.
            n = np.vstack([normals, CAP_NORMALS])
            b = (q@n.T).max(axis=0)+cap*(CAPTURE@n.T).max(axis=0)
        solution, a, right = common_lp(n, b, points)
        candidates.append((solution[2], phi, a, right, n, b))
    best = max(row[0] for row in candidates)
    choices = []
    for margin, phi, a, right, n, b in candidates:
        if margin >= best-1e-8:
            xy, cost = nearest(a, right, margin, target[:2])
            choices.append((cost+abs(phi-target[2])*np.pi*25/180, phi, xy, margin))
    _, phi, xy, margin = min(choices, key=lambda x: x[0])
    reason = "ok"
    if not yaw_ok:
        reason = "yaw_envelope"
    elif margin < -TINY:
        reason = "stroke" if any(common_lp(n, b, points, False)[0][2] >= -TINY
                                 for _, _, _, _, n, b in candidates) else "uncertainty"
    return dict(action=[*map(float, xy), float(phi)], margin_mm=float(margin),
                area_mm2=area, yaw_lo_deg=float(lo), yaw_hi_deg=float(hi), yaw_ok=yaw_ok, reason=reason)


def decide(obs, cap, source="joint"):
    """One timed forward decision. A fallback is never counted as a release."""
    start = perf_counter_ns()
    pieces = project(obs, source)
    valid = bool(pieces)
    target = -np.asarray(obs.camera) if source != "force" else np.zeros(3)
    if not valid:
        base, lo, hi = domain(obs, source != "force")
        if not len(base) or lo > hi:
            base, lo, hi = domain(obs, False)
        pieces = [Piece("unresolved", lo, hi, base)]
    result = optimize(obs.fixture, pieces, cap, target)
    if not valid:
        result.update(reason="empty_joint", area_mm2=0.)
    result.update(decision="execute" if result["reason"] == "ok" else "abstain_phase_V",
                  compatible="+".join(sorted({p.mode for p in pieces})), cap_mm=cap)
    result["ms"] = (perf_counter_ns()-start)*1e-6
    return result


def phase(vision, force, joint):
    if joint["decision"] != "execute":
        return "V"
    v, f = (r["decision"] == "execute" for r in (vision, force))
    return ("I" if f else "II") if v else ("III" if f else "IV")
