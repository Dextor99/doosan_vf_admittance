"""Frozen fresh boundary draws and paired physical rollouts, Sprint 1 §4.14."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from math import sqrt
from pathlib import Path

import numpy as np
from scipy.signal import lfilter
from scipy.spatial.transform import Rotation

from assembly_lab.geometry import rotation
from assembly_lab.physics import Simulation
from assembly_lab.v7_contact import CYCLE, step
from .a2_geometry import Fixture
from .a5_protocol import save
from .a6_gsp import BLIND, M4, PRIOR
from .a6_protocol import checksum, clone, path, reference
from .a6_set_carving import Vision
from .s1_final_geometry import G5, specimen
from .s1_final_policy import Controller, PG, RIGID
from .s1_final_run import LOCAL as FINAL, roll

LOCAL = FINAL.parent/"BOUNDARY"
OUT = Path(__file__).resolve().parents[1]/"results/BOUNDARY"
SEED = 270219
G2, G4 = "G2_d_outer_only", "G4_cut_rect"
SIMPLE = "Simple_Scalar_Rule"
SINGLES = (PRIOR, M4, BLIND)
METHODS = (*SINGLES, SIMPLE, RIGID, PG)
LABEL = {PRIOR:"M1p", M4:"M4"}
# Suite, CAD, clearance, disk radius, yaw half-width, count. All bevels are 1 mm.
SPECS = {
    "BY1_G2_small_yaw": ("B-Yaw", G2, 1., .75, .25, 32),
    "BY2_G2_large_yaw": ("B-Yaw", G2, 1., .75, 1.50, 32),
    "BS1_G2": ("B-Shape", G2, .8, 2.30, 1.75, 32),
    "BS2_G4": ("B-Shape", G4, .8, 2.30, 1.75, 32),
    "BS3_G5": ("B-Shape", G5, .8, 2.30, 1.75, 32),
    "BB1_r240": ("B-Band", G2, .8, 2.40, .50, 32),
    "BB2_r260": ("B-Band", G2, .8, 2.60, .50, 32),
    "BB3_r290": ("B-Band", G2, .8, 2.90, .50, 32),
    **{f"BC{i}_{f[:2]}": ("B-Comp", f, .8, .85, .25, 16)
       for i,f in enumerate((G2,G4,G5),1)}
}


def jobs():
    return [(g,i) for g,s in SPECS.items() for i in range(s[-1])]


def key(job):
    return "%s-%02d"%job


def scalar(c, w, r):
    return 1 if r<=c else 2 if r<=sqrt(2)*(c+w) else 3


def routes(v):
    """Decide strictly before the first probe. No results or trial identity."""
    routes = {SIMPLE:dict(tier=scalar(v.fixture.outer,v.bevel,v.radius))}
    for m in (RIGID, PG):
        policy = Controller(v,m)
        d = policy.start()
        routes[m] = dict(policy.route, first=d.action)
    return routes


def rng(job, stream):
    g,i=job
    return np.random.default_rng([SEED, list(SPECS).index(g)+1, i if stream else 0, stream])


def initial_pose(job):
    n = SPECS[job[0]][-1]
    gen = rng(job,0)
    r,a,yaw,roll0,pitch = [
        (lo+(hi-lo)*(gen.permutation(n)+gen.random(n))/n)[job[1]]
        for lo,hi in ((1.5,6.),(0.,2*np.pi),(-6.,6.),(-.5,.5),(-.5,.5))]
    return r*np.cos(a), r*np.sin(a), yaw, roll0, pitch


def sensor_noise(job):
    # Same AR(1), drift and horizon as S1-Final, fresh independent substreams.
    gen = rng(job,1)
    white=gen.normal(size=(20000,6))
    drift=gen.uniform(-.5,.5,6)
    raw=np.vstack((white,gen.normal(size=(30000,6))))
    ar=lfilter([np.sqrt(.19)],[1.,-.9],raw,axis=0)
    t=np.r_[np.linspace(0.,1.,20000),np.arange(20000,50000)/19999.]
    return (ar+t[:,None]*drift)*[.08,.08,.08,.004,.004,.004]


def setup(job):
    _,name,c,r,half,_ = SPECS[job[0]]
    f=Fixture(name,None,c)
    root=Simulation(specimen(f,initial_pose(job),1.))
    if root.dt!=.0005 or root.model.nv!=6:
        raise ValueError("plant configuration")
    pos,orient=reference(root)
    path(root,pos,rotation([0.,0.,orient.as_euler("xyz",degrees=True)[2]]),.3)
    if step(root,30*CYCLE):
        raise ValueError("leveling")
    row=root.history[-1]
    yaw=Rotation.from_quat([*row[6:9],row[5]]).as_euler("xyz",degrees=True)[2]
    gen=rng(job,2)
    a=gen.uniform(0.,2*np.pi)
    xy=row[2:4]+r*np.sqrt(gen.random())*np.array([np.cos(a),np.sin(a)])
    return root,sensor_noise(job),Vision(f,1.,(*xy,yaw+gen.uniform(-half,half)),r,half)


def run_case(job):
    root,noise,v=setup(job)
    plan=routes(v)
    # Tier 1 may centre differently after the 16-gon expansion. Never substitute
    # the rigid action merely because both policies use zero probes.
    prior=Controller(v,PRIOR).start().action
    src={m:m for m in SINGLES}
    for m,d in plan.items():
        src[m]=SINGLES[d["tier"]-1]
        if d["tier"]==1 and m!=SIMPLE and tuple(d["first"])!=tuple(prior):
            src[m]=m
    runs={m:roll(clone(root),noise,v,m) for m in dict.fromkeys(src.values())}
    save(LOCAL/(key(job)+".json"),dict(case=key(job),prefix=checksum(root),camera=v.camera,
         noise=sha256(noise.tobytes()).hexdigest(),routes=plan,source=src,runs=runs))
    return key(job)


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--workers",type=int,default=8)
    ap.add_argument("--resume",action="store_true")
    args=ap.parse_args()
    LOCAL.mkdir(exist_ok=True,parents=True)
    todo=[j for j in jobs() if not args.resume or not (LOCAL/(key(j)+".json")).exists()]
    with ProcessPoolExecutor(args.workers) as pool:
        for i,k in enumerate(pool.map(run_case,todo),1):
            if i%8==0 or i==len(todo):
                print(i,len(todo),k,flush=True)
