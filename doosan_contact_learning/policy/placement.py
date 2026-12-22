"""D-slot development candidates using only the delayed observation."""
from math import atan2, hypot
import numpy as np

MENU = ("straight","slow","align","x_plus","x_minus","y_plus","y_minus")


def commands(view):
    if view is None:
        return {}
    vision = view["vision"]["values"][-1]
    x,y,_ = vision["tip_m"]
    yaw = atan2(vision["axis"][1],vision["axis"][0])
    if abs(yaw)+vision["half_angle_rad"]>.02:
        return {}
    a = .00008
    candidates = dict(straight=(0.,0.,.00075),slow=(0.,0.,.00045),
                      align=(-x,-y,.00075),x_plus=(a,0.,.00075),x_minus=(-a,0.,.00075),
                      y_plus=(0.,a,.00075),y_minus=(0.,-a,.00075))
    return {k:tuple(float(v) for v in d) for k,d in candidates.items()}


def features(view,delta):
    x,y,_ = view["vision"]["values"][-1]["tip_m"]
    dx,dy,dz = delta
    return np.array([1.,x*1e4,y*1e4,dx*1e4,dy*1e4,dz*1e3,hypot(x+dx,y+dy)*1e4])


def decide(view,cfg,model,order=MENU):
    candidates = commands(view)
    checks, scores = {}, {}
    if not candidates:
        return checks, scores
    vision = view["vision"]["values"][-1]
    x,y,_ = vision["tip_m"]
    width = hypot(*vision["half_width_m"][:2])
    limits = np.array([cfg["max_force_n"],cfg["max_moment_nm"]])
    for k in sorted(set(order)):
        d = candidates[k]
        pred = np.maximum(0.,(features(view,d)@model["weights"]).reshape(5,2))
        upper = pred.max(axis=0)+model["radius"]
        lateral = hypot(x+d[0],y+d[1])
        load = 1-max(upper/limits)
        nominal = 1-lateral/cfg["max_offset_m"]
        robust = nominal-width/cfg["max_offset_m"]
        margin = min(load,robust)
        checks[k] = dict(allowed=bool(margin>=0),margin=margin,load_margin=load,
                         geometry_margin=robust,predicted=pred)
        if margin<0:
            continue
        geo = lateral/cfg["max_offset_m"]-d[2]/.00075
        score = geo-.1*margin
        scores[k] = dict(G=geo,B1=geo-.1*min(load,nominal),B2=score,
                         P=score+.5*max(0.,lateral-.00004)/cfg["max_offset_m"])
    return checks,{m:min(scores,key=lambda k:(scores[k][m],k)) for m in ("G","B1","B2","P")} if scores else {}


def follow(view):
    if not commands(view):
        return None
    x,y,_ = view["vision"]["values"][-1]["tip_m"]
    z = view["pose"]["values"][-1]["reference_m"][2]
    return (-x,-y,min(.00135,max(0.,.00305-z)))
