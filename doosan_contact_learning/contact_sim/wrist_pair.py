"""Two vertically guided bodies. SI, generalized coordinates [part xyz,yaw, hand xyz,yaw]."""
from copy import deepcopy
from xml.etree import ElementTree as ET
import mujoco as mj
import numpy as np
from .placement import xml,wrench,SIGN

ARM = .006
K = np.array([600.,600.,600.,.003])
B = np.array([7.,7.,7.,.000045])
KG = np.array([12000.,12000.,12000.,.25])
BG = np.array([60.,60.,60.,.001])
G = np.array([0.,0.,9.81,0.])


def plant(cfg,case):
    mu = case["mu"]
    root = ET.fromstring(xml(cfg,dict(yaw_rad=0.,friction=mu,clearance_m=case.get("clearance_m",.00015))))
    root.find("option").set("gravity","0 0 -9.81")
    world = root.find("worldbody")
    part = world.find("body")
    ET.SubElement(part,"joint",type="hinge",axis="0 0 1",name="yaw")
    if case["family"]=="skew":
        # The flat D face is the last wall. Split the two coplanar halves at Y=0.
        part.find("geom").set("friction",".03 0 0")
        flat = world.find(f"geom[@name='rim_{cfg['arc_segments']}']")
        half = deepcopy(flat)
        half.set("name","rim_half")
        world.append(half)
        for side,box in ((1,flat),(-1,half)):
            size = np.fromstring(box.get("size"),sep=" ")
            pos = np.fromstring(box.get("pos"),sep=" ")
            size[1] /= 2
            pos[1] += side*size[1]
            box.set("size"," ".join(map(str,size)))
            box.set("pos"," ".join(map(str,pos)))
            box.set("friction",f"{mu*(1+.55*side)} 0 0")
    hand = ET.SubElement(world,"body",name="hand")
    ET.SubElement(hand,"inertial",mass=".08",pos="0 0 0",diaginertia="2e-6 2e-6 2e-6")
    for joint in part.findall("joint"):
        j = deepcopy(joint)
        j.attrib.pop("name",None)
        hand.append(j)
    source = ET.tostring(root,encoding="unicode")
    return mj.MjModel.from_xml_string(source),source


def step(m,d,target,mount,free=False):
    q = d.qpos.copy()
    v = d.qvel.copy()
    coupling = K*(q[4:]+mount-q[:4])+B*(v[4:]-v[:4])
    if free:
        coupling[:] = 0.
    # Hand supports the part's weight until release.
    part = coupling+(0 if free else .02)*G
    hand = KG*(target-q[4:])-BG*v[4:]+.08*G-coupling
    d.qfrc_applied[:] = np.r_[part,hand]
    mj.mj_step(m,d)
    if d.warning.number.any() or not np.isfinite(d.qpos).all():
        raise ValueError("invalid integration")
    wrist = q[4:7]+[0.,0.,ARM]
    load,pen = wrench(m,d,wrist)
    # Equivalent gravity-compensated load in the world-aligned task frame.
    # Vertical guidance supplies the roll/pitch reaction. Include COM acceleration.
    r = d.xipos[1]-q[:3]
    tangential = np.array([-r[1],r[0],0.])
    inertial = .02*(d.qacc[:3]+d.qacc[3]*tangential-v[3]**2*np.r_[r[:2],0.])
    force = load[:3]-SIGN*inertial
    moment = load[3:]-SIGN*np.cross(d.xipos[1]-wrist,inertial)
    # Polar inertia about the world Z axis through COM.
    R = d.ximat[1].reshape(3,3)
    moment[2] -= SIGN[2]*float((R[2]**2)@m.body_inertia[1])*d.qacc[3]
    return np.concatenate((q[:4],v[:4],part,load,[pen,float(free)],q[4:],v[4:],target,force,moment))
