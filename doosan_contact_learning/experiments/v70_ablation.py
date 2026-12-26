"""D13 native six-DOF simulation and fixed-library sensory ablation."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from hashlib import sha256
from itertools import product

import numpy as np
from scipy.spatial.transform import Rotation

from assembly_lab import v7_contact as base
from assembly_lab.physics import Simulation
from assembly_lab.studies import table
from assembly_lab.v7_height import disturbance, inputs, scene
from policy.v70_ablation import ACTIONS, MASKS, select
from .v70_boundary import trace, score, sections
from .v70_continuous import BASE

OUT = BASE/"ablation"
CASES = list(product(range(32,48),(20,30,40)))


def camera_at(i,pose):
    rng = np.random.default_rng(79000+i)
    phi = rng.uniform(0,2*np.pi)
    error = np.sqrt(rng.random())*np.array([np.cos(phi),np.sin(phi)])
    yaw = Rotation.from_quat(pose[[5,6,7,4]]).as_euler("xyz",degrees=True)[2]
    return np.r_[pose[1:3]+error,yaw+rng.uniform(-1,1)]


def decisions(i,h,prefix):
    _,old,_,_ = inputs(i)
    end = len(prefix)-1
    ticks = end+np.arange(-102,0,20)
    samples = prefix[ticks,8:14]+disturbance(2*i+1)[ticks]
    poses = prefix[ticks,3:8]
    frame = camera_at(i,prefix[end-60])
    for mask in MASKS:
        choices,info,data = select(mask,old,frame,samples,poses,h,end,end)
        for mode,j in choices.items():
            if mask!="full" and mode=="N":
                continue
            yield dict(mode=mode,mask=mask,**info,goal=j,
                       r_star=data["robust"][j] if j is not None else None,
                       exposure=end-60,arrival=end,fork=end)


def run(case):
    i,h = case
    design = scene(i,h,"H20 分段" if h==20 else "原轨迹")
    sim = Simulation(design,3)
    parts = sections(design)
    noise = disturbance(2*i+1)
    stop = base.probe(sim,noise)
    prefix = trace(sim)
    digest = sha256(prefix.tobytes()).hexdigest()
    descent = [(r[0],r[3]) for r in design.parts[3].trajectory]
    cache = {}
    records = []
    arrays = dict(prefix=prefix)
    trials = (decisions(i,h,prefix) if not stop else
              (dict(mode=m,mask=k,goal=None,fork=len(prefix)-1) for k in MASKS
               for m in ("A","N","C") if k=="full" or m!="N"))
    for row in trials:
        j = row["goal"]
        if j not in cache:
            if j is None:
                cache[j] = dict(result=stop or "exit",steps=len(prefix)-1,release=0,sha256=digest)
            else:
                branch = deepcopy(sim)
                action = ACTIONS[j]
                reason = base.follow(branch,action[:2],-action[2],2,noise,descent,
                                     align_flat=True,lateral=True)
                raw = trace(branch)
                np.testing.assert_array_equal(prefix,raw[:len(prefix)])
                arrays[f"a{j}"] = raw[len(prefix):]
                release = round(branch.design.parts[3].release_s/base.DT)
                stats = score(raw,release,parts)
                if reason and reason!=stats["result"]:
                    raise ValueError((case,reason))
                cache[j] = dict(stats,sha256=sha256(raw.tobytes()).hexdigest(),
                                dx=action[0],dy=action[1],turn=action[2])
        records.append(dict(parent=i,height=h,prefix=digest,**row,**cache[j]))
    np.savez_compressed(OUT/f"p{i}_h{h}.npz",**arrays)
    return records


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--workers",type=int,default=6)
    with ProcessPoolExecutor(parser.parse_args().workers) as pool:
        rows = [r for block in pool.map(run,CASES) for r in block]
    table(OUT/"results.csv",rows)
    print(len(rows),"records")
