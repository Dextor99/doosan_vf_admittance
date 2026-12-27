"""Online Theorem 1b projection. All contact coordinates below are in world axes
relative to the part center, so the CoP distance needs no further rotation.
"""
from itertools import combinations
from time import perf_counter_ns

import numpy as np
from scipy.spatial import ConvexHull

from .a2_geometry import solids, walls
from .a3_theorem import bands, pad, polygon_distance, TILT
from .a4_baselines import inversion, modes
from .continuous_fusion import (Piece, STEP_DEG, OUTER_DISK, clip, cut, rotation, domain,
                                post_patch, optimize)

MU_MAX = .25


def estimate(obs, mode):
    xy, single = inversion(obs, mode)
    if xy is None:
        return None, None
    fz, eps = obs.wrench[2], obs.budget.force
    height = obs.post_height if mode == "post" else 20.
    r = bands(obs.fixture)[mode].hi
    dz = max(r*np.sin(TILT), height-obs.z+20.+.5)
    multi = (1000*obs.budget.torque+(20+r)*eps+dz*MU_MAX*(fz+eps))/fz
    return xy, max(single, float(multi))


def hull_distance(points, center):
    if len(points) >= 3 and np.linalg.matrix_rank(points-points[0]) == 2:
        points = points[ConvexHull(points).vertices]
    return polygon_distance(points, center)


def rim(fixture, base, lo, hi, xy, rho):
    n, b = walls(fixture)
    vertices = solids(fixture)[0][::2, :2]
    radius = np.linalg.norm(vertices, axis=1).max()
    h = (vertices@n.T).max(axis=0)
    disk = xy+rho*OUTER_DISK
    edges = np.linspace(lo, hi, max(1, int(np.ceil((hi-lo)/STEP_DEG)))+1)
    for lower, upper in zip(edges, edges[1:]):
        rot = rotation((lower+upper)/2)
        delta = pad(radius)+2*radius*np.sin(np.deg2rad(upper-lower)/4)
        threshold = b-(vertices@rot@n.T).max(axis=0)-delta
        # If a wall cannot overhang anywhere, none of its supersets can either.
        singles = {i: cut(base, -a, -threshold[i]) for i, a in enumerate(n)}
        active = [i for i, poly in singles.items() if len(poly)]
        if not active:
            continue
        patch = clip(disk, n@rot, h+delta)
        if len(patch):
            limit = b-(patch@n.T).max(axis=0)
            for i in active:
                poly = cut(singles[i], -n[i], -limit[i])
                if len(poly):
                    yield Piece("rim", lower, upper, poly)
        if len(active) < 2:
            continue
        # Offset convex section at the slab midpoint, ordered CCW.
        a = n@rot
        padded = np.linalg.solve(np.stack([np.roll(a, 1, axis=0), a], axis=1),
                                 np.column_stack((np.roll(h, 1), h))[:, :, None]+delta)[:, :, 0]
        for size in (2, 3):
            for ids in combinations(active, size):
                poly = singles[ids[0]]
                for i in ids[1:]:
                    poly = cut(poly, -n[i], -threshold[i])
                    if not len(poly):
                        break
                if not len(poly):
                    continue
                strips = [cut(padded, -n[i], (poly@n[i]).max()-b[i]+delta) for i in ids]
                if all(map(len, strips)) and hull_distance(np.vstack(strips), xy) <= rho+1e-8:
                    yield Piece("rim", lower, upper, poly)


def project(obs, source="joint"):
    if source not in ("joint", "vision", "force"):
        raise ValueError(source)
    base, lo, hi = domain(obs, source != "force")
    if not len(base) or lo > hi:
        return []
    if source == "vision":
        return [Piece("vision", lo, hi, base)]
    pieces = []
    for mode in modes(obs):
        xy, rho = estimate(obs, mode)
        if xy is None:
            pieces.append(Piece(mode, lo, hi, base))
        elif mode == "post":
            poly = post_patch(base, xy, rho, bands(obs.fixture)["post"], 25.-obs.fixture.inner)
            if len(poly):
                pieces.append(Piece(mode, lo, hi, poly))
        else:
            pieces.extend(rim(obs.fixture, base, lo, hi, xy, rho))
    return pieces


def solve(obs, pieces, cap, source="joint"):
    valid = bool(pieces)
    target = np.zeros(3) if source == "force" else -np.asarray(obs.camera)
    if not valid:
        pieces = project(obs, "vision") if source != "force" else []
        if not pieces:
            poly, lo, hi = domain(obs, False)
            pieces = [Piece("unresolved", lo, hi, poly)]
    result = optimize(obs.fixture, pieces, cap, target)
    if not valid:
        result.update(reason="empty_joint", area_mm2=0.)
    result.update(decision="execute" if result["reason"] == "ok" else "abstain_phase_V",
                  cap_mm=cap, compatible="+".join(sorted({p.mode for p in pieces})) if valid else "")
    return result


def decide(obs, cap, source="joint"):
    start = perf_counter_ns()
    result = solve(obs, project(obs, source), cap, source)
    result["ms"] = (perf_counter_ns()-start)*1e-6
    return result
