"""Translation-only spherical tool on a plane or the exterior of a cylinder."""
from copy import deepcopy
from math import atan2, cos, sin

import mujoco as mj
import numpy as np

from .sensors import ticks
from experiments.decision_data import project
from tasks.endpoints import SurfacePoint


def axes(angle):
    return np.array([cos(angle), 0., -sin(angle)]), np.array([sin(angle), 0., cos(angle)])


def reference(position, fixture):
    """Independent path metrology. Origin is the start point, not the tool center."""
    angle, radius = fixture["slope_rad"], fixture["radius_m"]
    tangent, normal = axes(angle)
    if radius:
        offset = position+radius*normal
        turn = atan2(offset @ tangent, offset @ normal)
        return radius*turn, axes(angle+turn)[1]
    return float(position @ tangent), normal


def model_xml(cfg, fixture):
    radius = fixture["radius_m"]
    angle = fixture["slope_rad"]
    if not (0 <= radius <= 1 and (radius == 0 or radius >= .04) and abs(angle) <= .3):
        raise ValueError("invalid surface fixture")
    x, _, z = -radius*axes(angle)[1]
    shape = (f'type="cylinder" size="{radius} .025" pos="{x} 0 {z}" euler="1.5707963267948966 0 0"'
             if radius else f'type="plane" size=".03 .03 .001" euler="0 {angle} 0"')
    return f"""<mujoco><compiler angle="radian"/>
    <option timestep="{cfg['dt_s']}" gravity="0 0 0" cone="elliptic" solver="Newton"/>
    <default><geom solref=".003 1" solimp=".95 .95 .001" friction="{fixture['friction']} 0 0"/></default>
    <worldbody><geom name="surface" {shape}/>
    <body name="head"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
    <joint type="slide" axis="0 0 1"/>
    <geom name="ball" type="sphere" size="{cfg['tool_radius_m']}" mass=".01"/>
    </body></worldbody></mujoco>"""


def wrist_load(model, data, wrist):
    tool, surface = model.geom("ball").id, model.geom("surface").id
    result = np.zeros(6)
    contact = False
    for i, c in enumerate(data.contact):
        if set(c.geom) != {tool, surface}:
            continue
        raw = np.zeros(6)
        mj.mj_contactForce(model, data, i, raw)
        if c.geom[0] == tool:
            raw *= -1
        rotate = c.frame.reshape(3, 3).T
        f = rotate @ raw[:3]
        result[:3] += f
        result[3:] += rotate @ raw[3:]+np.cross(c.pos-wrist, f)
        contact |= bool(np.linalg.norm(f) > 1e-10)
    return result, contact


def control(view, command, previous):
    """Velocity servo and force feedback. No fixture or simulator input."""
    v = view["vision"]["values"][-1]
    normal = -np.asarray(v["axis"])
    if normal[2] < .7 or normal @ previous < .95:
        raise ValueError("invalid normal estimate")
    tangent = np.array([normal[2], 0., -normal[0]])
    speed, target, lateral = command
    reaction = -view["wrist"]["values"][-1]["wrench"][2]
    velocity = np.asarray(view["pose"]["values"][-1]["velocity_m_s"])
    speed = min(speed, max(0., (.00976-v["tip_m"][0])/.008))
    effort = (speed-velocity @ tangent)*3*tangent
    effort[1] = 3*(lateral-velocity[1])-200*v["tip_m"][1]
    return effort-normal*(target+.15*(target-reaction)+2*(velocity @ normal)), normal


class SurfaceRun:
    def __init__(self, cfg, fixture):
        self.cfg, self.fixture = deepcopy(cfg), deepcopy(fixture)
        self.model = mj.MjModel.from_xml_string(model_xml(cfg, fixture))
        self.data = mj.MjData(self.model)
        self.dt = cfg["dt_s"]
        self.step = 0
        self.normal = np.array([0., 0., 1.])
        self.data.qpos[:] = (cfg["tool_radius_m"]-54e-6)*axes(fixture["slope_rad"])[1]
        self.data.qpos[1] = fixture["offset_m"]
        self.data.qfrc_applied[2] = -.3
        self.messages = {k:[] for k in cfg["sensors"]}
        self.points, self.trace = [], []
        self.failure = ""
        self.previous_cmd = self.data.qpos.copy()

    def snapshot(self):
        spec = mj.mjtState.mjSTATE_INTEGRATION
        state = np.empty(mj.mj_stateSize(self.model, spec))
        mj.mj_getState(self.model, self.data, state, spec)
        return state, deepcopy({k:v for k,v in vars(self).items() if k not in ("model","data")})

    @classmethod
    def restore(cls, snapshot):
        state, saved = snapshot
        run = cls(saved["cfg"], saved["fixture"])
        vars(run).update(deepcopy(saved))
        mj.mj_setState(run.model, run.data, state, mj.mjtState.mjSTATE_INTEGRATION)
        return run

    def view(self):
        return project(self.messages, self.step, self.dt, self.cfg["sensors"])

    def sense(self, pos, vel, arc, normal, load):
        for index, (name, cfg) in enumerate(self.cfg["sensors"].items()):
            period = ticks(cfg["period_s"], self.dt)
            if self.step % period:
                continue
            seq = self.step//period
            rng = np.random.default_rng([self.fixture["seed"], index, seq])
            if name == "vision":
                angle = atan2(normal[0], normal[2])+self.fixture["bias_rad"]+rng.normal(0,.001)
                tip = [arc, pos[1], 0.]+rng.normal(0, 2e-6, 3)
                value = dict(tip_m=tip.tolist(), axis=(-axes(angle)[1]).tolist(),
                             half_width_m=[1e-5]*3, half_angle_rad=.015, residual_m=2e-6)
            elif name == "pose":
                value = dict(center_m=pos.tolist(), velocity_m_s=vel.tolist(),
                             reference_m=self.previous_cmd.tolist(), previous_cmd_m=self.previous_cmd.tolist(),
                             error_m=(pos-self.previous_cmd).tolist())
            else:
                t = np.array([self.normal[2], 0., -self.normal[0]])
                rotation = np.array([t, [0.,-1.,0.], -self.normal])
                w = np.r_[rotation @ load[:3], rotation @ load[3:]]
                value = dict(wrench=(w+rng.normal(0,[.001]*3+[1e-6]*3)).tolist())
            stream = self.messages[name]
            stream.append(dict(channel=name, clock="simulation", seq=seq, sampled=self.step,
                               received=self.step+ticks(cfg["delay_s"], self.dt), valid=True, value=value))
            del stream[:-16]

    def advance(self, count, command):
        for _ in range(count):
            if self.failure:
                break
            d = self.data
            if self.step >= ticks(.016, self.dt) and self.step % ticks(.001, self.dt) == 0:
                view = self.view()
                if view is None:
                    self.failure = "invalid_observation"
                    break
                d.qfrc_applied[:], self.normal = control(view, command, self.normal)
                tangent = np.array([self.normal[2], 0., -self.normal[0]])
                speed = min(command[0], max(0., (.00976-view["vision"]["values"][-1]["tip_m"][0])/.008))
                self.previous_cmd += .001*(tangent*speed+[0.,command[2],0.])
            pos, vel = d.qpos.copy(), d.qvel.copy()
            mj.mj_step(self.model, d)
            if d.warning.number.any() or not np.isfinite(d.qpos).all():
                raise ValueError("invalid integration")
            arc, normal = reference(pos, self.fixture)
            load, contact = wrist_load(self.model, d, pos+[0.,0.,self.cfg["wrist_offset_m"]])
            if load[:3] @ normal > self.cfg["max_normal_n"] or np.linalg.norm(load[3:]) > self.cfg["max_moment_nm"]:
                self.failure = "overload"
            self.sense(pos, vel, arc, normal, load)
            self.points.append(SurfacePoint(arc, pos[1], tuple(normal), tuple(load[:3]), contact, self.failure))
            self.trace.append([self.step, *pos, *vel, *d.qfrc_applied, *load, arc, *normal, int(contact)])
            self.step += 1
