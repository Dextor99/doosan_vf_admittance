"""Development-only local linear force/moment model and analytical comparisons."""
from math import ceil
import numpy as np

# Tangential speed (m/s), normal setpoint (N), lateral speed (m/s).
MENU = {"nominal":(.048,.3,0.), "slow":(.032,.3,0.), "press":(.048,.35,0.),
        "ease":(.048,.25,0.), "left":(.048,.3,.0007), "right":(.048,.3,-.0007)}


def features(view, action):
    speed, force, side = MENU[action]
    wrist = view["wrist"]["values"][-1]["wrench"]
    return np.array([1., view["vision"]["values"][-1]["axis"][0]*20, wrist[4]*1e4,
                     (wrist[2]+.3)*1e3, (speed-.048)*100, (force-.3)*20, side*1e3])


def radius(errors, target):
    """One maximum per family, per channel. No joint guarantee."""
    errors = np.asarray(errors)
    rank = ceil((len(errors)+1)*target)
    if not 1 <= rank <= len(errors) or not np.isfinite(errors).all() or np.any(errors < 0):
        raise ValueError("invalid calibration")
    return np.sort(errors, axis=0)[rank-1]


def assess(view, action, model, cfg, scale=1.):
    if not np.isfinite(scale) or scale < 0:
        raise ValueError("invalid uncertainty")
    pred = features(view, action) @ model["weights"]
    pred = np.maximum(pred.reshape(5,2), 0.)
    upper = pred.max(axis=0)+scale*model["radius"]
    vision = view["vision"]["values"][-1]
    angle = vision["half_angle_rad"]*scale
    # A bounded direction perturbation can add at most 2 sin(theta/2) times the force norm.
    cone = 2*np.sin(min(np.pi,angle)/2)*model["force_scale"]
    lateral = abs(vision["tip_m"][1]+MENU[action][2]*.1)+scale*vision["half_width_m"][1]
    margins = [1-lateral/cfg["path_band_m"], 1-(upper[0]+cone)/cfg["max_normal_n"], 1-upper[1]/cfg["max_moment_nm"]]
    return float(min(margins)), pred.reshape(5,2)


def decisions(view, model, cfg, actions=None):
    if view is None:
        return {}, {}
    checks, scores = {}, {}
    vision = view["vision"]["values"][-1]
    if -vision["axis"][2] < .7:
        return {}, {}
    y = vision["tip_m"][1]
    for name in sorted(set(MENU if actions is None else actions)):
        speed, target, side = MENU[name]
        margin, pred = assess(view, name, model, cfg)
        checks[name] = margin
        if margin < 0:
            continue
        def cost(lateral):
            return abs(lateral)/.0001 + abs(target-.3)/.1 - speed/.048
        end = y+side*.1
        geo = cost(end)
        robust = geo-.1*margin + abs(pred[-1,0]-.3)
        scores[name] = dict(G=geo, B1=geo-.1*assess(view,name,model,cfg,0.)[0]+abs(pred[-1,0]-.3),
                            B2=robust)
    # Two-step kinematic preview, same menu and frozen first-step allowed set.
    for name, table in scores.items():
        end = y+MENU[name][2]*.1
        table["P"] = table["B2"]+.5*min(abs(end+MENU[a][2]*.1)/.0001-MENU[a][0]/.048
                                         for a in scores)
    choices = {m:min(scores, key=lambda a:(scores[a][m],a)) for m in ("G","B1","B2","P")} if scores else {}
    return checks, choices


def tolerance(view, name, model, cfg):
    if assess(view,name,model,cfg,0.)[0] < 0:
        return None
    lo, hi = 0., 4.
    for _ in range(16):
        mid = (lo+hi)/2
        if assess(view,name,model,cfg,mid)[0] >= 0:
            lo = mid
        else:
            hi = mid
    return lo
