"""Joint-hypothesis experiment on the native six-DOF assembly simulator."""
from copy import deepcopy
from itertools import product
from time import perf_counter

import numpy as np
from scipy.signal import lfilter

from .design import ROOT
from .physics import Simulation
from . import v7_contact as base
from policy.v70_joint import ERRORS, METHODS, select, additional

CASES = list(product((45,135,225,315),(3,5,6),(-5,5)))


def inputs(i):
    angle,radius,yaw = CASES[i//2]
    xy = radius*np.array([np.cos(np.radians(angle)),np.sin(np.radians(angle))])
    error = int(np.random.default_rng(76000+i//2).integers(len(ERRORS)))
    camera = np.r_[xy+ERRORS[error,:2],yaw]
    return xy,camera,error


def scene(i):
    xy,camera,error = inputs(i)
    d = base.scene(dict(tau=3.,mu=.18,direction="+X",offset=0.,roll=0.,pitch=0.,
                        yaw=float(camera[2]),yaw_error=float(-ERRORS[error,2])))
    d.parts[3].pos = (*map(float,xy),55.)
    return d


def disturbance(i):
    noise = np.zeros((9000,6))
    if i%2:
        rng = np.random.default_rng(76000+i)
        ar = lfilter([np.sqrt(.19)],[1.,-.9],rng.normal(size=noise.shape),axis=0)
        noise = (ar+np.arange(len(ar))[:,None]/6000)*[.03,.03,.03,.001,.001,.001]
    return noise


def run_study(run):
    i = int(run.config["parent"])
    run.track(ROOT/"model/model1.stl",ROOT/"configs/d_outer_62x86_v1.json",
              ROOT/"configs/d_fixture_concept_v2.json")
    _,camera,error = inputs(i)
    noise = disturbance(i)
    parent = Simulation(run.design,3)
    stop = base.probe(parent,noise)
    fork = len(parent.history)-1
    run.extra.update(parent=i,fork=fork,stress=bool(i%2),camera=camera,error=error)
    supplement = run.config["mode"]=="补充对照"
    if stop:
        methods = ("相容均值","连续平移") if supplement else METHODS
        for name in methods:
            run.start(name,len(methods))
            base.record(run,parent,name,np.zeros(2),stop,stop,fork,np.empty((0,6)),2,noise)
        return
    times = np.arange(fork-102,fork,20)
    rows = [parent.history[t] for t in times]
    samples = np.array([[*r[10:13],*r[14:17]] for r in rows])+noise[times]
    height = np.array([rows[0][4],rows[-1][4]])
    start = perf_counter()
    choices,data = select(camera,samples,height)
    first = choices["B4-A"]
    if supplement:
        choices = additional(camera,choices,data)
    runtime = (perf_counter()-start)*1000
    np.savez_compressed(run.path/"menu.npz",**data,times=times,samples=samples,height=height)
    keep = data["keep"]
    run.extra.update(choices=choices,covered=bool(error in keep),states=len(keep),
                     selection_ms=runtime,noise_seed=76000+i,camera_seed=76000+i//2)
    for name,j in choices.items():
        run.start(name,len(choices))
        sim = deepcopy(parent)
        extra = dict(goal=j,covered=bool(error in keep),states=len(keep))
        if j is None:
            delta = np.zeros(2)
            reason = "outside" if not len(keep) and (name=="V7" or supplement) else "no_candidate"
        else:
            action = data["actions"][j]
            delta = action[:2]
            extra.update(turn=float(action[2]),nominal=float(data["nominal"][j]),
                         worst=float(data["worst"][j]) if len(keep) else None,
                         penalty=float(data["cost"][j]-data["cost"][first]))
            reason = base.follow(sim,delta,-action[2],2,noise)
        base.record(run,sim,name,delta,reason,stop,fork,samples[1:],2,noise,extra)
