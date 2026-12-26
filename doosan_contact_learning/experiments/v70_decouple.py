"""A2 post-only, outer-only and clipped rectangle development scenarios."""
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from itertools import product
from hashlib import sha256
from functools import lru_cache
import argparse
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from assembly_lab import v7_contact as base
from assembly_lab.design import Part
from assembly_lab.physics import Simulation
from assembly_lab.geometry import offset
from assembly_lab.studies import table
from assembly_lab.v7_height import scene,inputs,disturbance
from .v70_boundary import trace, sections
from .v70_continuous import BASE

OUT = BASE/"decouple"
GROUPS = {"post":3.,"D3":3.,"D1":1.,"D05":.5,"clip":1.}
CLIP = np.array([[-31,-43],[31,-43],[31,28],[16,43],[-31,43]],float)
CASES = list(product(range(48,64),GROUPS))


def polygon(kind):
    return CLIP if kind=="clip" else offset(0)


def sides(kind):
    points = polygon(kind)
    edges = np.roll(points,-1,axis=0)-points
    n = edges[:,[1,0]]*[1,-1]
    n /= np.linalg.norm(n,axis=1)[:,None]
    return n,np.sum(n*points,axis=1)+GROUPS[kind]


@lru_cache(maxsize=1)
def mass():
    sim = Simulation(scene(48,20),3)
    return float(sim.model.body_mass[sim.ids[3]])


def make(i,kind):
    d = scene(i,30 if kind=="post" else 20)
    floor,rim,post,cap = d.parts
    cap.trajectory = scene(i,20,"H20 分段").parts[3].trajectory
    # Preserve the driven index without introducing an extra reachable surface.
    marker = Part("远端标记","box",(1,1,1),pos=(0,0,-100))
    if kind=="post":
        d.parts = [floor,marker,post,cap]
    else:
        if kind=="clip":
            cap.shape,cap.mesh,cap.collision = "profile","","hull"
            cap.outline = tuple(map(tuple,CLIP.tolist()))
            cap.size,cap.mass = (40,),mass()
        walls = []
        for j,(n,limit) in enumerate(zip(*sides(kind))):
            angle = float(np.degrees(np.arctan2(n[1],n[0])))
            # Local x points outside, local y points up, extrusion along tangent.
            walls.append(Part(f"面{j}","profile",(150,),pos=(*map(float,limit*n),0.),
                              angles=(90.,0.,angle),friction=.18,torsion=rim.torsion,
                              outline=((0.,0.),(12.,0.),(12.,20.),(1.,20.),(0.,19.))))
        d.parts = [floor,*walls[:2],cap,*walls[2:]]
    return d


def limit(action):
    x = np.array(action,float)
    x[:2] /= max(1.,np.linalg.norm(x[:2])/8)
    x[2] = np.clip(x[2],-8,8)
    return x


def choices(camera,w,kind):
    # First observable load, no contact label, known type of fixture only.
    fx,fy,fz,mx,my = w[:5]
    arm = np.array([-my-.02*fx,mx-.02*fy])*1000/max(fz,.2)
    force = np.zeros(3)
    if fz>.35 and np.linalg.norm(arm)>1:
        force[:2] = (4 if kind=="post" else -4)*arm/np.linalg.norm(arm)
    return dict(vision=limit(-camera),force=force,
                mix=limit(np.r_[(force[:2]-camera[:2])/2,-camera[2]]))


@lru_cache(maxsize=1)
def bore():
    _,_,hole,post = sections(scene(48,30))
    return hole,post


def evaluate(raw,r,kind):
    if not r or r<300 or len(raw)!=r+301:
        raise ValueError("incomplete release")
    q = raw[r-299:,1:8]
    rot = Rotation.from_quat(q[:,[4,5,6,3]]).as_matrix()
    vertices = np.array([[x,y,z] for x,y in polygon(kind) for z in (-20.,20.)])
    world = vertices@rot.transpose(0,2,1)+q[:,None,:3]
    if kind=="post":
        hole,post = bore()
        gap = min(float(-(((post-pos)@mat)[:,:2]@hole[:,:2].T+hole[:,2]).max())
                  for pos,mat in zip(q[:,:3],rot))
    else:
        n,b = sides(kind)
        gap = float((b-world[:,:,:2]@n.T).min())
    floor = raw[r-299:r+1,-1].min()
    depth = abs(world[:,::2,2]).max()
    slip = np.linalg.norm(q[300:,:3]-q[299,:3],axis=1).max()
    result = next((name for name,bad in (("unsupported",floor<=.1),("depth",depth>1),
                  ("slip",slip>1),("gap",gap<.1)) if bad),"ok")
    return dict(result=result,margin=gap,depth=depth,slip=slip,floor=floor)


def run(case):
    i,kind = case
    d = make(i,kind)
    s = Simulation(d,3)
    noise = disturbance(2*i+1)
    stop = base.probe(s,noise)
    prefix = trace(s)
    fork = len(prefix)-1
    xy,camera,err,_ = inputs(i)
    actions = dict.fromkeys(("vision","force","mix","oracle"))
    if not stop:
        w = prefix[fork-102,8:14]+noise[fork-102]
        actions = choices(camera,w,kind)
        actions["oracle"] = limit(np.r_[-xy,-camera[2]-err])
    rows = []
    arrays = {"prefix":prefix}
    for method,action in actions.items():
        sim = deepcopy(s)
        reason = stop
        if not stop:
            sim.drives[3].k = np.array([1000.,1000.,4000.])
            descent = [(r[0],r[3]) for r in d.parts[3].trajectory]
            reason = base.follow(sim,action[:2],-action[2],2,noise,descent,
                                 align_flat=True,lateral=True,lateral_mu=.18)
        raw = trace(sim)
        np.testing.assert_array_equal(prefix,raw[:fork+1])
        release = round(sim.design.parts[3].release_s/base.DT)
        stats = dict(result=reason) if reason else evaluate(raw,release,kind)
        if not stop:
            arrays[method] = raw[fork+1:]
        rows.append(dict(parent=i,kind=kind,method=method,fork=fork,common=stop,
                         dx=action[0] if not stop else None,dy=action[1] if not stop else None,
                         turn=action[2] if not stop else None,release=release,
                         steps=len(raw)-1,prefix=sha256(prefix.tobytes()).hexdigest(),
                         digest=sha256(raw.tobytes()).hexdigest(),
                         peak_N=np.linalg.norm(raw[:,8:11],axis=1).max(),
                         peak_Nm=np.linalg.norm(raw[:,11:14],axis=1).max(),
                         seated=stats["result"] in ("ok","gap"),precise=stats["result"]=="ok",**stats))
    np.savez_compressed(OUT/f"p{i}_{kind}.npz",**arrays)
    return rows


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--workers",type=int,default=8)
    with ProcessPoolExecutor(parser.parse_args().workers) as pool:
        rows = []
        for k,group in enumerate(pool.map(run,CASES),1):
            rows.extend(group)
            if not k%10:
                print(k,flush=True)
    table(OUT/"results.csv",rows)
