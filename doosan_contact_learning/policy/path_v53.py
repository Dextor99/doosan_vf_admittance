"""D2 path projection in SI units. Observation only, no episode identifiers."""
import numpy as np
from tasks.biaxial_geometry import direction,face_excess,normals,least_shift,H,R


def excess(xy,a,depth,f):
    q = np.r_[np.r_[xy,f.plate_thickness_m/2-depth]+H*direction(a),a]
    return face_excess(q[None],f)[0]


def path_bounds(xy,a,f,cfg,robust):
    d = cfg["goal_m"]
    eps = np.radians(cfg["angle_error_deg"]) if robust else 0.
    theta = np.arccos(np.clip(direction(a)[2],-1,1))+eps
    if theta>=np.pi/3 or d+R*np.sin(theta)>=f.plate_thickness_m:
        raise ValueError("path outside monotone slab regime")
    length = min(2*H,(d+R*np.sin(theta))/np.cos(theta))
    rho = 2*np.hypot(length,R)*np.sin(eps/2)
    if d+rho+R*np.sin(theta)>=f.plate_thickness_m:
        raise ValueError("inflated envelope below plate")
    padding = cfg["margin_m"]+(cfg["xy_error_m"] if robust else 0.)+rho
    return -excess(xy,a,d+rho,f)-padding


def choose(xy,a,U,f,cfg,method,equal=False):
    A = normals(f)
    if method not in ("vision","minimum","always","fixed","select","robust") or U<0:
        raise ValueError("invalid policy or budget")
    radius = np.linalg.norm(xy)
    candidates = []
    for frac in (0.,.5,1.):
        angle = a*(1-frac)
        b = path_bounds(xy,angle,f,cfg,method=="robust")
        opt = least_shift(A,b)
        need = np.inf if opt is None else np.linalg.norm(opt)
        u = -xy if opt is None else opt
        if method=="vision":
            u = -xy*(1-.0002/radius) if radius>.00025 else np.zeros(2)
        length = np.linalg.norm(u)
        u = u*min(1.,U/max(length,1e-15))
        move = np.linalg.norm(u)
        ticks = int(np.ceil(move/.00002-1e-10))
        # Arc length upper bound for either Rx/Ry along the commanded interpolation.
        sweep = 2*H*frac*np.linalg.norm(a)+move
        if (sweep>cfg["wrist_m"] or R*(np.linalg.norm(a)+np.radians(cfg["angle_error_deg"]))>=.00045):
            continue
        worst = max(A@u-b)
        g = excess(xy+u,angle,cfg["goal_m"],f)
        # Linearized single-contact compliance at the neck.
        arm = H-cfg["goal_m"]+f.axial_m
        force = max(0.,max(g))/(1/cfg["kp_n_m"]+arm**2/cfg["kp_nm_rad"])
        cost = .02*ticks+(.4 if equal else .4*frac)+sweep/.01
        candidates.append(dict(frac=frac,ux=u[0],uy=u[1],need=need,ticks=ticks,
                               worst=worst,clear=bool(worst<=1e-12),force=force,cost=cost,
                               nominal=max(g),sweep=sweep))
    if method in ("select","robust"):
        allowed = candidates
    else:
        fixed = float(method=="always" or (method=="fixed" and np.linalg.norm(a)>np.radians(cfg.get("fixed_threshold_deg",1.5))))
        allowed = [v for v in candidates if v["frac"]==fixed]
    if not allowed:
        return None,candidates
    # If all violate clearance, use the smallest bounded compliance demand.
    pick = min(allowed,key=lambda v:(not v["clear"],max(0.,v["worst"]-1e-12),v["cost"]))
    return pick,candidates


def recover(xy,a,depth,f,force,moment=None):
    """Input is a synchronized, already available sample in the world frame."""
    if np.linalg.norm(force)<.003:
        return None
    face = normals(f)[np.argmax(excess(xy,a,depth,f))]
    arm = -2*H*direction(a)+np.r_[R*face,max(0.,depth-f.axial_m)]
    mismatch = 0. if moment is None else np.linalg.norm(moment-np.cross(arm,force))
    unload = np.linalg.norm(force)>.025 or mismatch>20e-6
    return ("unload" if unload else "correct"),mismatch
