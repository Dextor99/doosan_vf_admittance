"""Shared 6-DOF plant, specimen cohorts and delayed probing primitive."""
from collections import deque
from copy import deepcopy
from dataclasses import dataclass
from hashlib import sha256

import numpy as np
from scipy.signal import lfilter
from scipy.spatial.transform import Rotation

from assembly_lab.geometry import rotation
from assembly_lab.physics import Simulation
from assembly_lab.v7_contact import CYCLE, WINDOW, step
from .a2_control import DeadbandXY, arrived, release_ready
from .a2_geometry import FIXTURES, design
from .a4_protocol import OUT as A4, LOCAL as RAW
from .a6_set_carving import Reading, Vision, INCL
from .run_a2 import SEED, cohort, disturbance

LOCAL, OUT = RAW.parent/"A6", A4.parent/"A6"
VISION_SEED = 270216
GROUPS = {"C0":(4,8),"H1":(4,5,8,9),"H2":(5,9)}


def jobs():
    for mode,indices in GROUPS.items():
        for j in indices:
            for i in range(32):
                yield mode,j,i


def key(job):
    mode,j,i = job
    return f"{mode}-{FIXTURES[j].key}-{i:02d}"


def specs(mode,fixture):
    if mode=="C0":
        return 2.,.6,.25
    if mode=="H1":
        return 2.,3.5,1. if fixture.outer>=1. else .5
    if mode=="H2":
        return .5,2.,.5
    raise ValueError(mode)


def plant(fixture, pose, bevel):
    d = design(fixture, pose)
    for wall in d.parts[1:-1]:
        if fixture.cut:
            wall.outline = (*wall.outline[:3],(bevel,20.),(0.,20.-bevel))
        else:
            wall.size = (*wall.size[:4],bevel)
    d.parts[-1].trajectory = ((.3,0.,0.,0.,0.,0.,0.),)
    return d


def stream(j,i):
    rng = np.random.default_rng([SEED,j,i,1])
    white = rng.normal(size=(20000,6))
    drift = rng.uniform(-.5,.5,6)
    raw = np.vstack((white,rng.normal(size=(30000,6))))
    ar = lfilter([np.sqrt(.19)],[1.,-.9],raw,axis=0)
    t = np.r_[np.linspace(0.,1.,20000),np.arange(20000,50000)/19999.]
    noise = (ar+t[:,None]*drift)*[.08,.08,.08,.004,.004,.004]
    np.testing.assert_array_equal(noise[:20000],disturbance(j,i))
    return noise


def reading(samples):
    a = np.array([[p.height,*p.wrench] for p in samples]).mean(axis=0)
    return Reading(a[0]-20.,tuple(a[1:]))


def triggered(samples):
    w = np.asarray(reading(samples).wrench[:3])
    return w[2]>=2. or np.linalg.norm(w)>=3.


def path(sim, destination, orient, duration):
    motor = sim.drives[sim.selected]
    now = sim.data.time
    pos, base, _, _ = motor.target(now)
    motor.path = [(now,pos,base,destination-pos,(orient*base.inv()).as_rotvec(),duration)]
    motor.ends = np.array([now+duration])
    sim.solve()


def reference(sim):
    return sim.drives[sim.selected].target(sim.data.time)[:2]


def camera(job,truth):
    mode,j,i = job
    f = FIXTURES[j]
    w,r,a = specs(mode,f)
    rng = np.random.default_rng([VISION_SEED, list(GROUPS).index(mode), j,i])
    phi = rng.uniform(0.,2*np.pi)
    e = np.r_[r*np.sqrt(rng.random())*np.array([np.cos(phi),np.sin(phi)]),rng.uniform(-a,a)]
    return Vision(f,w,tuple(np.asarray(truth)+e),r,a)


def setup(job):
    mode,j,i = job
    f = FIXTURES[j]
    sim = Simulation(plant(f,cohort(j)[0][i],specs(mode,f)[0]))
    if sim.model.nv!=6 or sim.dt!=.0005:
        raise ValueError("wrong plant")
    pos, orient = reference(sim)
    path(sim,pos,rotation([0.,0.,orient.as_euler("xyz",degrees=True)[2]]),.3)
    if step(sim,30*CYCLE):
        raise ValueError("unexpected free-space stop")
    row = sim.history[-1]
    yaw = Rotation.from_quat([*row[6:9],row[5]]).as_euler("xyz",degrees=True)[2]
    truth = (*row[2:4],yaw)
    return sim,stream(j,i),camera(job,truth),truth


def clone(sim):
    # Past rows are append-only. Each branch has a private plant and history deque.
    return deepcopy(sim,{id(sim.history):deque(sim.history,maxlen=sim.history.maxlen)})


def high(sim, previous, action):
    """The servo executes command differences from the current branch, never absolute truth."""
    pos,orient = reference(sim)
    if pos[2]<.064999:
        path(sim,np.r_[pos[:2],.065],orient,.4)
        if step(sim,40*CYCLE):
            return "load"
    pos,orient = reference(sim)
    delta = np.subtract(action,previous)
    level = rotation([0.,0.,delta[2]])*orient
    path(sim,pos+np.r_[.001*delta[:2],0.],level,.3)
    return step(sim,30*CYCLE)


@dataclass(frozen=True)
class Probe:
    signal: Reading | None
    stop: str
    sample: int
    fork: int
    count: int
    peak: float


def probe(sim, noise, previous, action, bevel):
    start = len(sim.history)
    def result(samples=(), stop=""):
        return Probe(reading(samples) if samples else None,stop,samples[-1].sample if samples else -1,
                     len(sim.history)-1,len(samples),max(row[13] for row in list(sim.history)[start:]))
    if high(sim,previous,action):
        return result(stop="load")
    pos,orient = reference(sim)
    # Quintic profile, max speed 1.875*31/2.91 = 19.97 mm/s. XY trim stays zero.
    path(sim,np.r_[pos[:2],.034],orient,2.91)
    for _ in range(291):
        if step(sim,CYCLE):
            return result(stop="load")
        block = arrived(sim,noise)
        if block[-1].height-20.<20.-bevel-INCL:
            return result([block[-1]])
        if triggered(block):
            pos,orient = reference(sim)
            path(sim,pos,orient,.03)
            samples = []
            for _ in range(3):
                if step(sim,CYCLE):
                    return result(stop="load")
                samples.extend(arrived(sim,noise))
            return result(samples)
    return result(stop="probe_timeout")


def insert(sim,noise,previous,action,in_place):
    if in_place:
        if tuple(action)!=tuple(previous):
            raise ValueError("lateral move at contact")
    elif high(sim,previous,action):
        return "load"
    pos,orient = reference(sim)
    path(sim,np.r_[pos[:2],.01975],orient,4.05)
    controller = DeadbandXY()
    end = len(sim.history)-1+405*CYCLE
    held = 0
    for _ in range(450):
        if step(sim,CYCLE):
            return "load"
        block = arrived(sim,noise)
        sim.drives[sim.selected].trim[:2] = controller.update(block[-1].wrench[:2])
        sim.solve()
        held = held+1 if release_ready(block,end) else 0
        if held==16:
            sim.design.parts[-1].release_s = sim.data.time
            sim.solve()
            return step(sim,WINDOW)
    return "timeout"


def checksum(sim):
    return sha256(np.asarray([r[2:17] for r in sim.history],dtype=float).tobytes()).hexdigest()
