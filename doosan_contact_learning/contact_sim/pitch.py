"""C1: same four-coordinate MuJoCo plant for both reference masks."""
from dataclasses import dataclass
from math import sqrt, pi
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from .fixture import ChamferBore, PEG_HALF_LENGTH_M as H, PEG_RADIUS as R
from .plant import bore_model_xml
from .snapshot import SPEC
from .wrench import peg_loads


def inertia(mass):
    return mass*(3*R**2+(2*H)**2)/12


def model_for(cfg,variant="base",hinge=True):
    if variant not in ("base","fine","faces64","seam","fast"):
        raise ValueError("unknown contact variant")
    dt = .000125 if variant=="fine" else .00025
    fixture = ChamferBore(bore_radius_m=R+cfg["gap_m"],segments=64 if variant=="faces64" else 32,
                          rotation_rad=pi/32 if variant=="seam" else 0.)
    root = ET.fromstring(bore_model_xml(dict(cfg,physics_dt_s=dt),fixture))
    root.find("option").set("ccd_tolerance","1e-12")
    if hinge:
        k = cfg["kp_nm_rad"]
        ET.SubElement(root.find("worldbody/body"),"joint",name="pitch",type="hinge",axis="0 1 0")
        ET.SubElement(root.find("actuator"),"position",joint="pitch",kp=str(k),
                      kv=str(2*sqrt(k*inertia(cfg["mass_kg"]))))
    for geom in root.iter("geom"):
        geom.set("friction",f'{cfg["friction"]} 0.005 0.0001')
        geom.set("solref","0.004 1" if variant=="fast" else "0.02 1")
    xml = ET.tostring(root,encoding="unicode")
    model = mj.MjModel.from_xml_string(xml)
    if model.nv!=3+int(hinge) or model.nu!=model.nv:
        raise ValueError("unexpected joints")
    return model,fixture,xml


@dataclass(frozen=True)
class PitchCheckpoint:
    integration: bytes
    history: bytes
    reference: tuple
    insert: bool
    index: int
    dt: float
    remaining: float = 0.

    @classmethod
    def capture(cls,model,data,history,reference,insert,index,remaining=0.):
        dt = model.opt.timestep
        if (history.shape!=(round(.04/dt)+1,model.nq) or len(reference)!=model.nq or not np.isfinite(history).all()
                or abs(data.time-index*.1)>1e-10 or not np.array_equal(history[-1],data.qpos)):
            raise ValueError("misaligned checkpoint")
        state = np.empty(mj.mj_stateSize(model,SPEC))
        mj.mj_getState(model,data,state,SPEC)
        return cls(state.tobytes(),np.asarray(history,dtype=float).tobytes(),
                   tuple(reference),insert,index,dt,remaining)

    def restore(self,model):
        if model.opt.timestep!=self.dt or model.nq!=len(self.reference):
            raise ValueError("incompatible pitch clock")
        data = mj.MjData(model)
        mj.mj_setState(model,data,np.frombuffer(self.integration).copy(),SPEC)
        history = np.frombuffer(self.history).reshape(-1,model.nq).copy()
        return data,history,np.array(self.reference),self.insert,self.index


def segment(model,data,targets,*,updates=5):
    """Rows are pre-integration samples. Never advance the warm start at the terminal probe."""
    dt = model.opt.timestep
    stride = round(.02/dt)
    n = stride*updates
    d = model.nq
    if updates not in (1,5) or targets.shape!=(updates,d) or not np.isfinite(targets).all():
        raise ValueError("invalid commands")
    rows = np.zeros((n+1,3*d+7))
    live = data
    for k,row in enumerate(rows):
        if k==n:
            probe = mj.MjData(model)
            state = np.empty(mj.mj_stateSize(model,SPEC))
            mj.mj_getState(model,data,state,SPEC)
            mj.mj_setState(model,probe,state,SPEC)
            data = probe
        elif k%stride==0:
            data.ctrl[:] = targets[k//stride]
        row[:d],row[d:2*d],row[2*d:3*d] = data.qpos,data.qvel,data.ctrl
        if k==n:
            mj.mj_forward(model,data)
        else:
            mj.mj_step(model,data)
        if data.ncon:
            _,_,_,w,_ = peg_loads(model,data)
            row[-7:-4],row[-4:-1] = w.force,w.moment
            row[-1] = max(0.,-min(p.dist for p in data.contact))
    if not np.isfinite(rows).all() or live.warning.number.any() or data.warning.number.any():
        raise ValueError("invalid dynamics")
    return rows
