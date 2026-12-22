"""Independent offline metrology. No policy decisions, learned estimates or labels."""
from dataclasses import dataclass
from math import hypot, isfinite

import numpy as np

from contact_sim.fixture import PEG_HALF_LENGTH_M, PLATE_HALF_THICKNESS_M
from .local import yaw_error_rad


def _validate(dt, cfg):
    if not all(isfinite(x) and x > 0 for x in (dt, *cfg.values())):
        raise ValueError("invalid measurement scale or clock")


def _tail(mask, dt):
    misses = np.flatnonzero(~mask)
    start = int(misses[-1])+1 if misses.size else 0
    return max(0, len(mask)-1-start)*dt


def peg(xyz, penetration, fixture, cfg, dt, *, fork=0, first=0, failure=""):
    """Fixed vertical cylinder inside a regular polygon with a linear chamfer."""
    _validate(dt, cfg)
    pos, pen = np.asarray(xyz, float), np.asarray(penetration, float)
    if (pos.ndim != 2 or pos.shape[1] != 3 or pen.shape != (len(pos),)
            or not 0 <= fork <= first < len(pos) or not np.isfinite(pos).all()
            or not np.isfinite(pen).all() or min(pen) < 0 or cfg["faces"] < 3):
        raise ValueError("invalid peg samples")
    depth = PEG_HALF_LENGTH_M+PLATE_HALF_THICKNESS_M-pos[:, 2]
    pitch = 2*np.pi/cfg["faces"]
    theta = np.arctan2(pos[:, 1], pos[:, 0])-fixture["clamp_rad"]
    angle = (theta+pitch/2) % pitch-pitch/2
    offset = np.hypot(pos[:, 0], pos[:, 1])*np.cos(angle)
    room = fixture["bore_radius_m"]-fixture["peg_radius_m"]+np.maximum(0, fixture["chamfer_m"]-depth)
    legal = (offset <= room+cfg["tolerance_m"]) & (pen <= cfg["tolerance_m"])
    fit = np.where(legal, np.maximum(depth, 0.), 0.)
    goal = cfg["target_m"]
    progress = np.minimum(1., fit/goal)
    best = np.maximum.accumulate(progress)
    reached = progress >= 1.
    held = _tail(reached, dt)
    invalid = (depth > 0) & ~legal
    if not failure and invalid.any():
        failure = "outside_or_penetration"
    if not failure and reached.any() and not reached[-1]:
        failure = "withdrawn"
    return dict(prefix_invalid=bool(invalid[:fork+1].any()), branch_invalid=bool(invalid[fork+1:].any()),
                first_invalid_step=int(np.argmax(invalid)) if invalid.any() else None,
                max_radial_excess_m=float(np.maximum(0., offset-room).max()),
                elapsed_s=(len(pos)-1-fork)*dt, p0=best[fork], p1=best[first], ph=best[-1], current=progress[-1],
                final_depth_m=depth[-1], final_hold_s=held,
                first_reach_s=float(np.argmax(reached)*dt) if reached.any() else None,
                slip_m=float(depth[fork:].max()-depth[-1]), max_penetration_m=pen.max(),
                failure=failure, completed=bool(not failure and held+1e-12 >= cfg["hold_s"]))


@dataclass(frozen=True)
class SurfacePoint:
    arc_m: float
    path_error_m: float
    normal: tuple  # outward unit normal from the independent surface
    force_n: tuple
    contact: bool = True
    failure: str = ""


def surface(samples, cfg, dt):
    """Credit only swept intervals whose two endpoints qualify. Uniform time samples."""
    _validate(dt, cfg)
    if len(samples) < 2 or cfg["coverage"] > 1:
        raise ValueError("invalid path or coverage")
    length = cfg["length_m"]
    spans, errors = [], []
    failure, first, previous, last_normal = "", None, None, None
    jumps = lost = 0
    covered = current = 0.
    for i, p in enumerate(samples):
        normal, force = np.asarray(p.normal, float), np.asarray(p.force_n, float)
        if (normal.shape != (3,) or force.shape != (3,) or not np.isfinite(force).all()
                or not abs(np.linalg.norm(normal)-1.) <= 1e-9 or type(p.contact) is not bool
                or not isfinite(p.arc_m) or not isfinite(p.path_error_m)):
            raise ValueError("invalid surface sample")
        if last_normal is not None and normal @ last_normal <= 0:
            raise ValueError("discontinuous reference normal")
        last_normal = normal
        failure = failure or p.failure
        reaction = float(force @ normal) if p.contact else 0.
        error = reaction-cfg["force_n"]
        if i < len(samples)-1:
            errors.append(error)
            lost += int(not p.contact)
        valid = (p.contact and 0 <= p.arc_m <= length and abs(p.path_error_m) <= cfg["path_band_m"]
                 and abs(error) <= cfg["force_band_n"]+1e-12 and not failure)
        current = p.arc_m/length if valid else 0.
        if previous is not None and valid:
            lo, hi = sorted((previous, p.arc_m))
            if hi-lo > cfg["max_step_m"]+1e-12:
                jumps += 1
            elif hi > lo:
                merged = []
                for a, b in sorted(spans+[(lo, hi)]):
                    if merged and a <= merged[-1][1]:
                        merged[-1] = (merged[-1][0], max(b, merged[-1][1]))
                    else:
                        merged.append((a, b))
                spans = merged
                covered = sum(b-a for a, b in spans)/length
                if first is None and covered+1e-12 >= cfg["coverage"]:
                    first = i*dt
        previous = p.arc_m if valid else None
    timely = first is not None and first <= cfg["deadline_s"]+1e-12
    if not timely and (len(samples)-1)*dt >= cfg["deadline_s"]-1e-12:
        failure = failure or "timeout"
    return dict(current=current, ph=covered, intervals_m=spans, jumps=jumps, first_reach_s=first,
                final_arc_m=p.arc_m, final_contact=p.contact, final_force_n=reaction,
                elapsed_s=(len(samples)-1)*dt, contact_s=(len(errors)-lost)*dt,
                loss_fraction=lost/len(errors), rmse_n=float(np.sqrt(np.mean(np.square(errors)))),
                failure=failure, completed=bool(timely and not failure))


@dataclass(frozen=True)
class SlotPoint:
    xyz_m: tuple
    yaw_rad: float = 0.
    legal: bool = True
    released: bool = False
    failure: str = ""


def placement(samples, cfg, dt):
    """D-keyed slot. Stage transitions derive from the measured part, never a controller flag."""
    _validate(dt, cfg)
    entry, seat, tol = cfg["entry_m"], cfg["seat_m"], cfg["position_m"]
    if not samples or entry+tol >= seat:
        raise ValueError("invalid slot travel")
    phase, failure = "outside", ""
    peak = current = 0.
    seated_at = released_at = first = anchor = None
    slip = 0.
    for i, p in enumerate(samples):
        if (len(p.xyz_m) != 3 or not all(map(isfinite, p.xyz_m))
                or type(p.released) is not bool or type(p.legal) is not bool):
            raise ValueError("invalid slot sample")
        x, y, z = p.xyz_m
        yaw = abs(yaw_error_rad(p.yaw_rad, 0., cfg["symmetry"]))
        position = hypot(x, y, z-seat)
        valid = p.legal and hypot(x, y) <= tol and yaw <= cfg["yaw_rad"] and z <= seat+tol
        seated = valid and position <= tol
        failure = failure or p.failure
        if released_at is not None:
            slip = max(slip, hypot(*(a-b for a, b in zip(p.xyz_m, anchor))))
            if not p.released or not seated:
                failure = failure or "unstable_release"
        elif p.released:
            if phase != "held" or not seated:
                failure = failure or "premature_release"
            else:
                released_at, anchor, phase = i, p.xyz_m, "released"
        elif phase == "outside":
            if valid and 0 <= z < entry:
                phase = "entrance"
        elif not valid or z < 0 or (phase in ("inserted", "seated", "held") and z < entry):
            failure = failure or "stage_reversal"
        elif phase == "entrance":
            if seated:
                failure = failure or "skipped_entry"
            elif z >= entry:
                phase = "inserted"
        elif phase == "inserted" and seated:
            phase, seated_at = "seated", i
            first = i*dt
        elif phase in ("seated", "held"):
            if not seated:
                failure = failure or "lost_seat"
            elif (i-seated_at)*dt+1e-12 >= cfg["hold_s"]:
                phase = "held"
        # Travel weights follow the entry and seat distances, with no re-entry bonus.
        current = min(1., max(0., z/seat)) if phase != "outside" and valid and not failure else 0.
        peak = max(peak, current)
        if failure:
            phase = "failed"
    hold = (i-seated_at)*dt if seated_at is not None and not failure else 0.
    release_hold = (i-released_at)*dt if released_at is not None and not failure else 0.
    placed = phase == "released" and release_hold+1e-12 >= cfg["release_hold_s"]
    return dict(current=current, ph=peak, phase=phase, elapsed_s=i*dt, final_depth_m=z, first_reach_s=first, final_hold_s=hold,
                final_position_error_m=position, final_yaw_error_rad=yaw, released=p.released,
                release_hold_s=release_hold, slip_m=slip, failure=failure,
                constrained=phase == "held", completed=placed)
