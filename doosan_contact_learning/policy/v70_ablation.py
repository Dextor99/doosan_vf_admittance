"""D13 high-level selector. No simulated contact identities or ground truth."""
import numpy as np
from .v70_joint import LATERAL
from .v70_signature import classify
from .v70_continuous import choose

ACTIONS = np.array([(x,y,a) for x,y in LATERAL for a in (-6,-5,-4,0,4,5,6)])
ACTIONS.setflags(write=False)
MASKS = ("full","no_vision","no_contact","no_moment","no_frame")


def select(mask, old, frame, wrench, poses, h, arrival, now):
    if mask not in MASKS:
        raise ValueError(mask)
    if mask=="no_vision":
        camera,radius,span,source = np.zeros(3),6.,8.,"none"
    elif mask!="no_frame" and arrival<=now and frame is not None:
        camera,radius,span,source = np.asarray(frame,float),1.25,1.25,"fresh"
    else:
        camera,radius,span,source = np.asarray(old,float),5.,3.,"old"
    direction = None
    status = "masked"
    if mask!="no_contact":
        direction,_,info = classify(wrench,poses,h,moment=mask!="no_moment")
        status = info["status"]
    target = -camera
    if direction is not None:
        target[:2] = (4*direction if source=="none" else (target[:2]+4*direction)/2)
    cost = np.sum(((ACTIONS-target)*[1.,1.,25*np.pi/180])**2,axis=1)
    choices,data = choose(camera,ACTIONS,cost,radius,span)
    return choices,dict(source=source,status=status,radius=radius,span=span,
                        r0=data["robust"][choices["A"]],best=max(data["robust"])),data
