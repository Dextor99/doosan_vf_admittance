"""Fixed-yaw D part and open slot. World Z points up, insertion depth is positive down."""
from copy import deepcopy
from math import atan2, cos, sin, pi

import mujoco as mj
import numpy as np

from .sensors import ticks
from experiments.decision_data import project
from tasks.endpoints import SlotPoint, placement

SPEC = mj.mjtState.mjSTATE_INTEGRATION
SIGN = np.array([1.,-1.,-1.])


def outline(cfg):
    angle = np.linspace(pi/3,5*pi/3,cfg["arc_segments"]+1)
    return cfg["radius_m"]*np.c_[np.cos(angle),np.sin(angle)]


def walls(poly):
    edge = np.roll(poly,-1,axis=0)-poly
    length = np.linalg.norm(edge,axis=1)
    normals = np.c_[edge[:,1],-edge[:,0]]/length[:,None]
    return normals, length, np.sum(normals*poly,axis=1)


def xml(cfg, f):
    poly = outline(cfg)
    n, lengths, _ = walls(poly)
    h = cfg["height_m"]
    vertices = " ".join(f"{x} {y} {z}" for z in (0.,h) for x,y in poly)
    boxes = []
    for i,(v,l) in enumerate(zip(n,lengths)):
        x,y = (poly[i]+poly[(i+1)%len(poly)])/2+v*(f["clearance_m"]+.001)
        boxes.append(f'<geom name="rim_{i}" type="box" size=".001 {l/2+.0005} .0015" '
                     f'pos="{x} {y} -.0015" euler="0 0 {atan2(v[1],v[0])}"/>')
    return f"""<mujoco><compiler angle="radian"/>
    <option timestep="{cfg['dt_s']}" gravity="0 0 0" cone="elliptic" ccd_tolerance="1e-12"/>
    <default><geom solref=".002 1" solimp=".95 .95 .001" friction="{f['friction']} 0 0"/></default>
    <asset><mesh name="key" vertex="{vertices}"/></asset>
    <worldbody>{''.join(boxes)}
    <geom name="seat" type="box" pos="0 0 -.004" size=".01 .01 .001"/>
    <body name="part"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
    <joint type="slide" axis="0 0 1"/>
    <geom name="tool" type="mesh" mesh="key" mass="{cfg['mass_kg']}" euler="0 0 {f['yaw_rad']}"/>
    </body></worldbody></mujoco>"""


def wrench(model,data,wrist):
    tool = model.geom("tool").id
    load = np.zeros(6)
    penetration = 0.
    for i,c in enumerate(data.contact):
        if tool not in c.geom:
            continue
        raw = np.zeros(6)
        mj.mj_contactForce(model,data,i,raw)
        if c.geom[0]==tool:
            raw *= -1
        rot = c.frame.reshape(3,3).T
        force = rot@raw[:3]
        load[:3] += force
        load[3:] += rot@raw[3:]+np.cross(c.pos-wrist,force)
        penetration = max(penetration,-c.dist)
    return np.r_[SIGN*load[:3],SIGN*load[3:]],penetration


class SlotRun:
    def __init__(self,cfg,fixture):
        self.cfg,self.fixture = deepcopy(cfg),deepcopy(fixture)
        self.dt = cfg["dt_s"]
        self.model = mj.MjModel.from_xml_string(xml(cfg,fixture))
        self.data = mj.MjData(self.model)
        yaw = fixture["yaw_rad"]
        self.ref = np.array([fixture["x_m"],fixture["y_m"],-.00025])
        self.data.qpos[:] = SIGN*self.ref
        poly = outline(cfg)
        self.normals,_,limits = walls(poly)
        rotated = poly@np.array([[cos(yaw),sin(yaw)],[-sin(yaw),cos(yaw)]])
        self.room = limits+fixture["clearance_m"]-(self.normals@rotated.T).max(axis=1)
        self.step = 0
        self.messages = {k:[] for k in cfg["sensors"]}
        self.trace = []
        self.points = []
        self.failure = ""

    def snapshot(self):
        state = np.empty(mj.mj_stateSize(self.model,SPEC))
        mj.mj_getState(self.model,self.data,state,SPEC)
        fields = ("step","messages","trace","points","failure","ref")
        return state,deepcopy({k:getattr(self,k) for k in fields})

    def reset(self,snapshot):
        state,fields = snapshot
        mj.mj_setState(self.model,self.data,state,SPEC)
        vars(self).update(deepcopy(fields))

    def view(self):
        return project(self.messages,self.step,self.dt,self.cfg["sensors"])

    def sense(self,pos,vel,load,prev):
        for i,(name,cfg) in enumerate(self.cfg["sensors"].items()):
            period = ticks(cfg["period_s"],self.dt)
            if self.step%period:
                continue
            seq = self.step//period
            rng = np.random.default_rng([self.fixture["seed"],i,seq])
            if name=="vision":
                p = pos+rng.normal(0,2e-6,3)
                p[0] += self.fixture["bias_m"]
                yaw = -self.fixture["yaw_rad"]+rng.normal(0,.0005)
                value = dict(tip_m=p.tolist(),axis=[cos(yaw),sin(yaw),0.],
                             half_width_m=[1e-5]*3,half_angle_rad=.002,residual_m=2e-6)
            elif name=="pose":
                value = dict(center_m=pos.tolist(),velocity_m_s=vel.tolist(),
                             reference_m=self.ref.tolist(),previous_cmd_m=prev.tolist(),
                             error_m=(pos-self.ref).tolist())
            else:
                value = dict(wrench=(load+rng.normal(0,[.001]*3+[1e-6]*3)).tolist())
            stream = self.messages[name]
            stream.append(dict(channel=name,clock="simulation",seq=seq,sampled=self.step,
                               received=self.step+ticks(cfg["delay_s"],self.dt),valid=True,value=value))
            del stream[:-16]

    def advance(self,delta,duration=.1):
        if self.failure:
            return
        count = ticks(duration,self.dt)
        origin = self.ref.copy()
        d = self.data
        for j in range(count):
            prev = self.ref
            self.ref = origin+np.asarray(delta)*((j+1)/count)
            pos,vel = SIGN*d.qpos,SIGN*d.qvel
            d.qfrc_applied[:] = SIGN*(self.cfg["kp"]*(self.ref-pos)-self.cfg["kd"]*vel)
            mj.mj_step(self.model,d)
            if d.warning.number.any() or not np.isfinite(d.qpos).all():
                raise ValueError("invalid physics")
            wrist = SIGN*pos+[0.,0.,self.cfg["height_m"]]
            load,pen = wrench(self.model,d,wrist)
            excess = (self.normals@(SIGN[:2]*pos[:2])-self.room).max()
            legal = pen<=self.cfg["penetration_m"] and (pos[2]<=0 or excess<=self.cfg["penetration_m"])
            if (np.linalg.norm(load[:3])>self.cfg["max_force_n"] or
                    np.linalg.norm(load[3:])>self.cfg["max_moment_nm"]):
                self.failure = "overload"
            self.sense(pos,vel,load,prev)
            self.trace.append([self.step,*pos,*self.ref,*load,pen,excess,d.ncon])
            self.points.append(SlotPoint(tuple(pos),-self.fixture["yaw_rad"],bool(legal),False,self.failure))
            self.step += 1
            if self.failure:
                break

    def outcome(self,ep):
        result = placement(self.points,ep,self.dt)
        if self.failure:
            result.update(failure=result["failure"] or self.failure,constrained=False,completed=False)
        return result
