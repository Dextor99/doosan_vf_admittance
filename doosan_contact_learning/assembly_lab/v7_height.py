"""Matched height and out-of-grid generalization trials on the native platform."""
from copy import deepcopy

import numpy as np

from scipy.spatial.transform import Rotation
from .geometry import offset
from .design import ROOT
from .physics import Simulation
from . import v7_contact as base
from .v7_joint import disturbance
from policy.v70_joint import select

METHODS = ("B4-A","V7","首触方向","按柱高辨向")


def inputs(i):
    rng = np.random.default_rng(77000+i)
    angle = 2*np.pi*(i%16+rng.random())/16
    xy = (3+i%4)*np.array([np.cos(angle),np.sin(angle)])
    outer = (i//4+i%4)%2
    radius = rng.uniform(3,5) if outer else rng.uniform(.5,3)
    phi = rng.uniform(0,2*np.pi)
    bias = radius*np.array([np.cos(phi),np.sin(phi)])
    yaw = 5 if (i//8+i%2)%2 else -5
    yaw_error = rng.uniform(-1,1)*(3 if outer else 1.5)
    return xy,np.r_[xy+bias,yaw],float(yaw_error),outer


def scene(i,h,feed="原轨迹"):
    xy,camera,err,_ = inputs(i)
    d = base.scene(dict(tau=3.,mu=.18,direction="+X",offset=0.,roll=0.,pitch=0.,
                        yaw=float(camera[2]),yaw_error=err))
    post,p = d.parts[2:]
    if i>=16:
        roll,pitch = np.random.default_rng(78000+i).uniform(-.5,.5,2)
        p.angles = (float(roll),float(pitch),p.angles[2])
    post.size = (44,h,2)
    post.pos = (0,0,h/2)
    p.pos = (*map(float,xy),65.)
    p.trajectory = ((1.35,0,0,-45.25,0,0,0),)
    if feed=="H20 分段":
        if h!=20:
            raise ValueError("分段轨迹仅供 H20 对照，请选择 20 mm 柱高")
        p.trajectory = tuple((t,0,0,dz,0,0,0) for t,dz in ((.55,-22.),(.36,-6.),(.44,-17.25)))
    return d


def rank(camera,samples,heights,h):
    original,d = select(camera,samples,heights)
    choices = {k:original[k] for k in METHODS[:3]}
    loaded = samples[1:][samples[1:,2]>.2]
    stable = len(loaded)>=3
    fx,fy,fz,mx,my = (np.median(loaded,axis=0) if stable else samples[0])[:5]
    arm = np.array([-my-.02*fx,mx-.02*fy])*1000/max(fz,.2)
    length = float(np.linalg.norm(arm))
    use = bool(heights[int(stable)]>=h+16 and 16<=length<=29 and fz>.2)
    if use:
        target = np.r_[4*arm/length,-camera[2]]
        choices[METHODS[3]] = int(np.argmin(np.sum(((d["actions"]-target)*[1,1,25*np.pi/180])**2,axis=1)))
    else:
        choices[METHODS[3]] = original["B4-A"]
    return choices,d,dict(stable=bool(stable),arm=arm,used=use)


def clearance(obs):
    """Minimum bottom corner height relative to the rim, from encoder poses."""
    rot = Rotation.from_quat(obs[:,[2,3,4,1]]).as_matrix()
    bottom = np.c_[offset(0),np.full(6,-20.)]
    return float((obs[:,None,0]+(bottom@rot.transpose(0,2,1))[:,:,2]).min()-20.)


def guarded(choices,info,samples,poses):
    selected = poses[1:][samples[1:,2]>.2] if info["stable"] else poses[:1]
    gap = clearance(selected)
    return choices["按柱高辨向"] if gap>1 else choices["B4-A"],gap


def run_study(run):
    i,h = int(run.config["parent"]),int(run.config["height"])
    run.track(ROOT/"model/model1.stl",ROOT/"configs/d_outer_62x86_v1.json",
              ROOT/"configs/d_fixture_concept_v2.json")
    _,camera,_,outer = inputs(i)
    noise = disturbance(2*i+1)
    lateral = run.config["lateral"]=="启用"
    flat = run.config["tilt"]=="参考调平"
    parent = Simulation(run.design,3)
    descent = [(r[0],r[3]) for r in run.design.parts[3].trajectory]
    stop = base.probe(parent,noise)
    fork = len(parent.history)-1
    run.extra.update(parent=i,height=h,camera=camera,outer=outer,noise_seed=76001+2*i,
                     fork=fork,stop=stop)
    methods = METHODS+("槽口检查",) if i>=16 else METHODS
    if stop:
        for name in methods:
            run.start(name,len(methods))
            base.record(run,parent,name,np.zeros(2),stop,stop,fork,np.empty((0,6)),2,noise)
        return
    times = np.arange(fork-102,fork,20)
    rows = [parent.history[t] for t in times]
    samples = np.array([[*r[10:13],*r[14:17]] for r in rows])+noise[times]
    z = np.array([rows[0][4],rows[-1][4]])
    choices,d,info = rank(camera,samples,z,h)
    if i>=16:
        poses = np.array([r[4:9] for r in rows])
        choices["槽口检查"],info["clearance"] = guarded(choices,info,samples,poses)
    run.extra.update(choices=choices,states=len(d["keep"]),**info)
    np.savez_compressed(run.path/"menu.npz",**d,times=times,samples=samples,height=z)
    cache = {}
    for name,j in choices.items():
        run.start(name,len(choices))
        sim = parent
        extra = dict(goal=j)
        if j is None:
            delta = np.zeros(2)
            reason = "outside" if not len(d["keep"]) else "no_candidate"
        else:
            action = d["actions"][j]
            delta = action[:2]
            extra.update(turn=float(action[2]),worst=float(d["worst"][j]) if len(d["keep"]) else None)
            if j not in cache:
                sim = deepcopy(parent)
                cache[j] = (sim,base.follow(sim,delta,-action[2],2,noise,descent,align_flat=flat,lateral=lateral))
            sim,reason = cache[j]
        base.record(run,sim,name,delta,reason,stop,fork,samples[1:],2,noise,extra)
