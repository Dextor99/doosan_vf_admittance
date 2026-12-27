"""S1-A2 physical fixtures and read-only scoring of native collision solids."""
from dataclasses import dataclass
from functools import lru_cache

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from assembly_lab.design import Part, demo
from assembly_lab.geometry import offset
from assembly_lab.meshes import cap_pieces, sketch_pieces
from assembly_lab.v7_contact import WINDOW

CUT = ((-30., -18.), (30., -18.), (30., 8.), (20., 18.), (-30., 18.))
MU = .18
BEVEL = 2.
POST_H, RIM_H = 30., 20.


@dataclass(frozen=True)
class Fixture:
    name: str
    inner: float | None
    outer: float | None

    @property
    def key(self):
        return f"{self.name[:2]}-in{self.inner or 0:g}-out{self.outer or 0:g}"

    @property
    def cut(self):
        return self.name == "G4_cut_rect"


FIXTURES = (
    *(Fixture("G1_post_only", c, None) for c in (3., 1., .5)),
    *(Fixture("G2_d_outer_only", None, c) for c in (3., 1.2, .6)),
    *(Fixture("G3_d_asymmetric_gap", c, .8) for c in (3., .8)),
    *(Fixture("G4_cut_rect", None, c) for c in (1.2, .6)),
)


def tolerance(gap):
    return None if gap is None else (.1 if gap >= 1. else .05)


def walls(fixture):
    points = np.array(CUT) if fixture.cut else offset(0.)
    edge = np.roll(points, -1, axis=0) - points
    n = edge[:, [1, 0]] * [1., -1.]
    n /= np.linalg.norm(n, axis=1)[:, None]
    return n, (points*n).sum(axis=1) + fixture.outer


def design(fixture, pose, contact_ms=3.):
    d = demo("d")
    floor, rim, post, part = d.parts
    d.parts = [floor]
    d.contact_ms = contact_ms
    if fixture.cut:
        part.shape, part.mesh, part.collision = "profile", "", "hull"
        part.name, part.outline, part.size = "切角矩形", CUT, (40.,)
        # Local x points outwards, y upwards, z runs along the wall.
        for j, (n, b) in enumerate(zip(*walls(fixture))):
            angle = float(np.degrees(np.arctan2(n[1], n[0])))
            d.parts.append(Part(f"槽面{j}", "profile", (110.,), (*map(float, b*n), 0.),
                                angles=(90., 0., angle),
                                outline=((0., 0.), (12., 0.), (12., RIM_H),
                                         (BEVEL, RIM_H), (0., RIM_H-BEVEL))))
    elif fixture.outer is not None:
        rim.size = (110., 130., fixture.outer, RIM_H, BEVEL)
        d.parts.append(rim)
    if fixture.inner is not None:
        post.size = (2*(25.-fixture.inner), POST_H, BEVEL)
        post.pos = (0., 0., POST_H/2)
        d.parts.append(post)
    x, y, yaw, roll, pitch = map(float, pose)
    part.pos, part.angles = (x, y, 65.), (roll, pitch, yaw)
    d.parts.append(part)
    for item in d.parts:
        item.friction = MU
    # Only probe the entry bands. Never continue down to the floor for a signal.
    if fixture.inner is None:
        segments = [(.5, -23.), (1.125, -6.)]
    else:
        segments = [(.4, -13.), (1.125, -6.)]
        if fixture.outer is not None:
            segments.extend([(.25, -4.), (1.125, -6.)])
    part.trajectory = tuple((s, 0., 0., z, 0., 0., 0.) for s, z in segments)
    return d


@lru_cache(maxsize=10)
def solids(fixture):
    """Use the collision generator's extrusions, including the faceted D bore."""
    pieces = (sketch_pieces(CUT, 40.) if fixture.cut
              else cap_pieces(demo("d").parts[-1].mesh))
    xy = np.unique(np.vstack(pieces)[:, :2], axis=0)
    hull = xy[ConvexHull(xy).vertices]
    verts = np.array([[x, y, z] for x, y in hull for z in (-20., 20.)])
    bore = pillar = None
    if fixture.inner is not None:
        hole = xy[np.linalg.norm(xy, axis=1) < 28]
        if len(hole) != 48:
            raise ValueError("unexpected D bore")
        bore = ConvexHull(hole).equations
        radius = 25.-fixture.inner
        pillar = np.array([(r*np.cos(t), r*np.sin(t), z) for t in np.arange(64)*np.pi/32
                           for r, z in [(radius, 0.), (radius, POST_H-BEVEL),
                                        (radius-BEVEL, POST_H)]])
    return verts, bore, pillar


def geometry(fixture, xyz, rot):
    """Conservative straight-wall margins over all poses, in mm."""
    vertices, bore, pillar = solids(fixture)
    world = vertices @ rot.transpose(0, 2, 1) + xyz[:, None, :]
    depth = float(abs(world[:, ::2, 2]).max())
    outer = post = None
    if fixture.outer is not None:
        n, b = walls(fixture)
        outer = float((b - world[:, :, :2] @ n.T).min())
    if bore is not None:
        post = np.inf
        for start in range(0, len(rot), 32):
            sl = slice(start, start+32)
            local = (pillar - xyz[sl, None, :]) @ rot[sl]
            post = min(post, float(-(local[:, :, :2] @ bore[:, :2].T + bore[:, 2]).max()))
    return outer, post, depth


def endpoints(r):
    """Independent of controller readiness. Absent constraints impose no test."""
    physical = bool(not r["stop"] and r["release_step"] >= WINDOW and
                    r["steps"]-r["release_step"] == WINDOW and
                    r["peak_force_N"] <= 12 and r["peak_moment_Nm"] <= .5 and
                    r["min_floor_N"] > .1 and r["slip_mm"] <= 1 and r["depth_error_mm"] <= 1)
    free = physical and r["side_peak_N"] == 0.
    strict = physical and all(r[margin] >= tolerance(r[gap])
                              for gap, margin in (("c_out_mm", "min_outer_margin_mm"),
                                                  ("c_in_mm", "min_post_margin_mm"))
                              if r[gap] is not None)
    return dict(physically_seated=physical, no_side_load_seated=free, fixture_strict_ok=strict)


def score(sim, fixture, stop):
    """Only this offline pass reads reaction identity and hidden part poses."""
    release = round(sim.design.parts[-1].release_s / sim.dt)
    end = release or len(sim.history)-1
    window = list(sim.history)[max(0, end-WINDOW+1):]
    pre = window[:min(end+1, WINDOW)]
    xyz = np.array([r[2:5] for r in window])
    rot = Rotation.from_quat([[*r[6:9], r[5]] for r in window]).as_matrix()
    outer, post, depth = geometry(fixture, xyz, rot)
    slip = (float(np.linalg.norm(xyz[WINDOW:] - xyz[WINDOW-1], axis=1).max())
            if release and len(window) > WINDOW else None)
    floor = min(r[-1].get(0, (0.,)*4)[2] for r in pre)
    side = max(sum(v[3] for i, v in r[-1].items() if i != 0) for r in pre)
    moment = np.linalg.norm([r[14:17] for r in sim.history], axis=1).max()
    result = dict(stop=stop, release_step=release, steps=len(sim.history)-1,
                  c_in_mm=fixture.inner, c_out_mm=fixture.outer,
                  tol_in_mm=tolerance(fixture.inner), tol_out_mm=tolerance(fixture.outer),
                  min_outer_margin_mm=outer, min_post_margin_mm=post,
                  min_floor_N=floor, side_peak_N=side, slip_mm=slip, depth_error_mm=depth,
                  peak_force_N=sim.peak, peak_moment_Nm=moment,
                  release_lat_force_N=np.hypot(*pre[-1][10:12]) if release else None,
                  final_z_mm=xyz[-1, 2], final_yaw_deg=np.degrees(np.arctan2(rot[-1, 1, 0], rot[-1, 0, 0])))
    result.update(endpoints(result))
    if stop:
        reason = stop
    elif not result["physically_seated"]:
        reason = ("unsupported" if floor <= .1 else "slip" if slip > 1 else "depth")
    else:
        bad = [name for name, margin, gap in (("rim", outer, fixture.outer), ("post", post, fixture.inner))
               if gap is not None and margin < tolerance(gap)]
        reason = "+".join(bad) or "ok"
    return dict(result, reason=reason)
