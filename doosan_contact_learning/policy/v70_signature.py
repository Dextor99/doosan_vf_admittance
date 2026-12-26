"""Direction evidence from delayed encoder and wrench samples, no contact IDs."""
import numpy as np
from assembly_lab.v7_height import clearance


def classify(samples, poses, height, *, moment=True):
    samples,poses = np.asarray(samples,float),np.asarray(poses,float)
    if not moment and samples.shape==(6,6):
        samples = samples[:,:3]
    if (samples.shape!=(6,6 if moment else 3) or poses.shape!=(6,5) or height not in (20,30,40)
            or not np.isfinite(samples).all() or not np.isfinite(poses).all()
            or not np.allclose(np.linalg.norm(poses[:,1:],axis=1),1.,atol=1e-6)):
        raise ValueError("invalid observation window")
    active = np.flatnonzero(samples[1:,2]>.2)+1
    ix = active if len(active)>=3 else np.array([0])
    selected = samples[ix]
    z = poses[ix,0]
    gap = clearance(poses[ix])
    fx,fy,fz = np.median(selected[:,:3],axis=0)
    radius = None
    if moment:
        mx,my = np.median(selected[:,3:5],axis=0)
        arm = np.array([-my-.020*fx,mx-.020*fy])*1000/max(.2,fz)
        radius = float(np.linalg.norm(arm))
    if fz<=.2:
        status = "unloaded"
    elif gap<=1:
        status = "rim_possible"
    elif z.min()<height+16:
        status = "below_post"
    elif not moment or not 16<=radius<=29:
        status = "unknown_arm"
    else:
        status = "post_direction"
    direction = arm/radius if status=="post_direction" else None
    return direction,ix,dict(status=status,clearance=gap,arm_mm=radius if moment else None)
