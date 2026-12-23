"""Vertical guide, free XYZ and world yaw, gravity and switchable grasp wrench."""
from xml.etree import ElementTree as ET
import mujoco as mj
import numpy as np
from .placement import SPEC,xml,outline,walls,wrench
from tasks.endpoints import SlotPoint,placement


def model(cfg,mu):
    root = ET.fromstring(xml(cfg,dict(yaw_rad=0.,friction=mu,clearance_m=.00015)))
    root.find("option").set("gravity","0 0 -9.81")
    body = root.find("worldbody/body")
    ET.SubElement(body,"joint",type="hinge",axis="0 0 1",name="yaw")
    return mj.MjModel.from_xml_string(ET.tostring(root,encoding="unicode"))


def snapshot(model,data):
    state = np.empty(mj.mj_stateSize(model,SPEC))
    mj.mj_getState(model,data,state,SPEC)
    return state


def restore(model,state):
    d = mj.MjData(model)
    mj.mj_setState(model,d,state,SPEC)
    return d


def drive(m,d,cfg,target,free=False):
    q,v = d.qpos.copy(),d.qvel.copy()
    effort = np.zeros(4)
    if not free:
        effort[:3] = cfg["kp"]*(target[:3]-q[:3])-cfg["kd"]*v[:3]
        effort[2] += cfg["mass_kg"]*9.81
        effort[3] = .003*(target[3]-q[3])-.000045*v[3]
    d.qfrc_applied[:] = effort
    mj.mj_step(m,d)
    if d.warning.number.any() or not np.isfinite(d.qpos).all():
        raise ValueError("invalid guided dynamics")
    load,pen = wrench(m,d,q[:3]+[0.,0.,cfg["height_m"]])
    return np.r_[q,v,effort,load,pen,float(free)]


def evaluate(raw,cfg,ep,*,clearance_m=.00015):
    poly = outline(cfg)
    n,_,limits = walls(poly)
    a = raw[:,3]
    c,s = np.cos(a),np.sin(a)
    rot = np.stack([c,-s,s,c],axis=1).reshape(-1,2,2)
    world = poly@rot.transpose(0,2,1)+raw[:,None,:2]
    over = (world@n.T-limits-clearance_m).max(axis=(1,2))
    legal = (raw[:,18]<=cfg["penetration_m"])&((raw[:,2]>=0)|(over<=cfg["penetration_m"]))
    bad = ((np.linalg.norm(raw[:,12:15],axis=1)>cfg["max_force_n"])|
           (np.linalg.norm(raw[:,15:18],axis=1)>cfg["max_moment_nm"])|
           (np.linalg.norm(raw[:,:2],axis=1)>cfg["max_offset_m"])|~legal)
    pts = [SlotPoint((r[0],-r[1],-r[2]),-r[3],bool(ok),bool(r[19]),"constraint" if fail else "")
           for r,ok,fail in zip(raw,legal,bad)]
    start = np.flatnonzero(raw[:,19])[0]
    held = placement(pts[:start],ep,cfg["dt_s"])
    end = placement(pts,ep,cfg["dt_s"])
    return held,end,bad
