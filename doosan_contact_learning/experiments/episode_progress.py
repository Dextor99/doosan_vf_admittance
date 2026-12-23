"""Per-step development traces. Keep the frozen T30a scorer as the endpoint authority."""
from math import hypot
import numpy as np

from tasks.endpoints import PEG_HALF_LENGTH_M, PLATE_HALF_THICKNESS_M, yaw_error_rad


def progress_trace(case, pos, samples):
    cfg = case.endpoint
    if case.task == "surface":
        return np.array(list(_coverage(samples,cfg)))
    if case.task == "peg":
        fixture = case.fixture
        depth = PEG_HALF_LENGTH_M+PLATE_HALF_THICKNESS_M-pos[:,2]
        pitch = 2*np.pi/cfg["faces"]
        angle = np.arctan2(pos[:,1],pos[:,0])-fixture["clamp_rad"]
        radius = np.hypot(pos[:,0],pos[:,1])*np.cos((angle+pitch/2)%pitch-pitch/2)
        room = fixture["bore_radius_m"]-fixture["peg_radius_m"]+np.maximum(0,fixture["chamfer_m"]-depth)
        legal = (radius-room<=cfg["tolerance_m"]) & (samples<=cfg["tolerance_m"])
        current = np.where(legal,np.clip(depth/cfg["target_m"],0,1),0.)
    else:
        current = np.array(list(_slot(samples,cfg)))
    return np.column_stack((current,np.maximum.accumulate(current)))


def _slot(points,cfg):
    # T39 rigidly held part only. Entry, insertion and seating cannot be skipped.
    tol, seat, entry = cfg["position_m"],cfg["seat_m"],cfg["entry_m"]
    stage = 0
    failed = False
    for p in points:
        if p.released:
            raise ValueError("release outside T39")
        x,y,z = p.xyz_m
        valid = (p.legal and hypot(x,y)<=tol and z<=seat+tol and
                 abs(yaw_error_rad(p.yaw_rad,0,cfg["symmetry"]))<=cfg["yaw_rad"])
        seated = valid and hypot(x,y,z-seat)<=tol
        if p.failure or (stage and (not valid or z<0 or (stage>=2 and z<entry))):
            failed = True
        elif stage==0 and valid and 0<=z<entry:
            stage = 1
        elif stage==1 and z>=entry:
            failed = failed or seated
            stage = 2
        elif stage==2 and seated:
            stage = 3
        elif stage==3 and not seated:
            failed = True
        yield min(1.,z/seat) if stage and not failed else 0.


def _coverage(points,cfg):
    length = cfg["length_m"]
    previous, spans, failed = None, [], False
    for p in points:
        failed = failed or bool(p.failure)
        valid = (not failed and p.contact and 0<=p.arc_m<=length and
                 abs(p.path_error_m)<=cfg["path_band_m"] and
                 abs(np.dot(p.force_n,p.normal)-cfg["force_n"])<=cfg["force_band_n"]+1e-12)
        if valid and previous is not None and 0<abs(previous-p.arc_m)<=cfg["max_step_m"]+1e-12:
            spans.append(tuple(sorted((previous,p.arc_m))))
            merged = []
            for a,b in sorted(spans):
                if merged and a<=merged[-1][1]:
                    merged[-1] = (merged[-1][0],max(b,merged[-1][1]))
                else:
                    merged.append((a,b))
            spans = merged
        yield p.arc_m/length if valid else 0.,sum(b-a for a,b in spans)/length
        previous = p.arc_m if valid else None
