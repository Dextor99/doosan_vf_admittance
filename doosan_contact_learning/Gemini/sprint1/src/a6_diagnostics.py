"""Offline diagnostics for §4.10. No return path to the policies."""
import numpy as np

from .a2_geometry import solids, walls
from .a6_protocol import setup
from .a6_set_carving import (EXCL, INCL, Reading, carve, initial, plausible, volume)
from .a6_gsp import GSP, NO
from .a6_run import contains
from .continuous_fusion import rotation


def exclusion(v, pose, parts, action, signal, kind, cone):
    """Signed violation of the previous true slice. Positive = constraint violated."""
    n,b = walls(v.fixture)
    hull = solids(v.fixture)[0][::2,:2]
    pos = np.add(pose[:2],action[:2])
    force = plausible(n,signal.wrench)
    if not cone:
        force[:] = True
    out = []
    for part in parts:
        if not contains([part],pose):
            continue
        a = (part.lo+part.hi)/2+action[2]
        delta = 2*np.linalg.norm(hull,axis=1).max()*np.sin(np.deg2rad(part.hi-part.lo)/4)
        excess = (hull@rotation(a)@n.T).max(axis=0)+n@pos-b
        if kind=="top":
            out.append(("exclusion", v.bevel-EXCL-delta-excess.max()))
        elif kind=="bevel":
            local = excess-max(0.,v.bevel-signal.depth)
            upper = local.max()-INCL-delta
            lower = -INCL-delta-local.max()
            screened = -INCL-delta-local[force].max()
            if upper>0 or not cone:
                out.append(("inclusion",upper))
            elif lower>0:
                out.append(("band",lower))
            else:
                out.append(("direction",screened))
    return min(out,key=lambda pair:pair[1])


def check_geometry(job, rows, steps):
    # Only the free-space leveling prefix is reconstructed. No post-action
    # trajectory, reaction identity or outcome enters the intersection.
    _,_,v,pose = setup(job)
    for row in rows:
        if tuple(row["camera_"+c] for c in ("x","y","yaw"))!=v.camera:
            raise ValueError("camera reproduction")
        if row["method"] not in GSP:
            continue
        cone = row["method"]!=NO
        parts = initial(v)
        base = volume(parts)
        for s in steps[row["method"]]:
            if s["k"] and s["count"]:
                act = (s["ux"],s["uy"],s["phi"])
                obs = Reading(s["z_mm"],tuple(s[k] for k in ("fx","fy","fz","mx","my","mz")))
                before = parts
                parts = carve(v,before,act,obs,cone)
                if contains(before,pose) and not contains(parts,pose):
                    cause, slack = exclusion(v,pose,before,act,obs,s["kind"],cone)
                    if slack < -1e-7:
                        raise ValueError("unexplained loss")
                    s["first_exclusion"] = cause
                    s["violation_mm"] = slack
            if (len(parts)!=s["parts"] or contains(parts,pose)!=s["truth_retained"]
                    or abs(volume(parts)/base-s["area_ratio"])>1e-8):
                raise ValueError("offline membership mismatch")
