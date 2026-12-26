"""D-only S2/S3 pressure targets. Oracle placement is confined to this test."""
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from itertools import product
from hashlib import sha256
import argparse
import numpy as np
from scipy.optimize import brentq, linprog
from scipy.spatial.transform import Rotation

from assembly_lab import v7_contact as base
from assembly_lab.geometry import profile, offset, rotation
from assembly_lab.physics import Simulation
from assembly_lab.studies import table
from assembly_lab.v7_height import scene, disturbance
from .v70_sixd_geometry import sections, margins
from .v70_signature import OUT


def slack(angle, gap):
    n,b = profile()
    return b+gap-((rotation([0,0,angle]).as_matrix()[:2,:2]@offset(0).T).T @ n.T).max(0)


def boundary(gap, free=False):
    def margin(a):
        right = slack(a,gap)
        if not free:
            return min(right)
        ans = linprog([0,0,-1],np.c_[profile()[0],np.ones(6)],right,bounds=(None,None))
        if not ans.success:
            raise ValueError(ans.message)
        return -ans.fun
    return brentq(margin,0,20)


def trace(sim):
    return np.array([[*r[:1],*r[2:9],*r[10:13],*r[14:17],r[-1].get(0,(0,0,0,0))[2]]
                     for r in sim.history])


def score(raw,r,parts):
    t = raw[:,0]
    np.testing.assert_allclose(t,np.arange(len(t))*.0005,atol=1e-9)
    f = np.linalg.norm(raw[:,8:11],axis=1)
    m = np.linalg.norm(raw[:,11:14],axis=1)
    over = np.flatnonzero((f>12)|(m>.5))
    stats = dict(release=r,steps=len(raw)-1,peak_N=f.max(),peak_Nm=m.max(),last_z=raw[-1,3])
    if len(over):
        if over[0]!=len(raw)-1:
            raise ValueError("continued past stop")
        return dict(stats,result="load")
    if not r:
        return dict(stats,result="timeout")
    if r<300 or r+301!=len(raw):
        raise ValueError("partial release")
    q = raw[r-299:,1:8].copy()
    q[:,:3] *= .001
    wall,bore = margins(q,parts)
    rot = Rotation.from_quat(q[:,[4,5,6,3]]).as_matrix()
    depth = abs((parts[0][::2]@rot.transpose(0,2,1))[:,:,2]+1000*q[:,None,2]).max()
    slip = np.linalg.norm(q[300:,:3]-q[299,:3],axis=1).max()*1000
    floor = raw[r-299:r+1,-1].min()
    result = next((key for key,bad in (("unsupported",floor<=.1),("slip",slip>1),
                  ("depth",depth>1),("rim",wall<.1),("post",bore<.1)) if bad),"ok")
    return dict(stats,result=result,wall=wall,bore=bore,depth=depth,slip=slip,floor=floor)


def sweep(pair):
    gap,bevel = pair
    design = scene(18,30)
    design.parts[1].size = (110,130,gap,20,bevel)
    parts = sections(design)
    parent = Simulation(design,3)
    noise = disturbance(37)
    stop = base.probe(parent,noise)
    if stop:
        raise ValueError((pair,stop))
    initial = design.parts[3]
    fork = len(parent.history)-1
    prefix = trace(parent)
    digest = sha256(prefix.tobytes()).hexdigest()
    beta = boundary(gap)
    offsets = [(0,0)]
    if gap==3:
        offsets.extend(product((.5,1,1.5),(0,45)))
    rows = []
    for (fraction,az),ratio in product(offsets,(0,.5,-.5,.9,-.9,1.05,-1.05)):
        xy = gap*fraction*np.array([np.cos(np.radians(az)),np.sin(np.radians(az))])
        angle = ratio*beta
        q = np.r_[xy*.001,.02,np.roll(rotation([0,0,angle]).as_quat(),1)]
        wall,bore = margins(q[None],parts)
        for replica in range(2 if fraction==ratio==0 else 1):
            s = deepcopy(parent)
            stop = base.follow(s,xy-initial.pos[:2],initial.angles[2]-angle,2,noise,
                               [(1.35,-45.25)],align_flat=True,lateral=True)
            values = trace(s)
            np.testing.assert_array_equal(values[:fork+1],prefix)
            outcome = score(values,round(s.design.parts[3].release_s/base.DT),parts)
            if stop and outcome["result"]!=stop:
                raise ValueError(stop)
            if replica:
                np.testing.assert_array_equal(values,previous)
            previous = values
        rows.append(dict(gap=gap,bevel=bevel,fraction=fraction,az=az,ratio=ratio,
                         angle=angle,static=min(wall,bore),prefix=digest,fork=fork,
                         copies=replica+1,sha256=sha256(values.tobytes()).hexdigest(),**outcome))
        if gap==3 and bevel==1:
            np.savez_compressed(OUT/f"trace_{len(rows):02d}.npz",raw=values)
    return rows


def main(workers):
    cases = list(product((3,2,4,5),(0,1,2)))
    boundaries = [dict(gap=g,bevel=b,center=boundary(g),free=boundary(g,True),
                       entry_center=boundary(g+b),entry_free=boundary(g+b,True)) for g,b in cases]
    table(OUT/"angles.csv",boundaries)
    with ProcessPoolExecutor(workers) as pool:
        rows = [row for group in pool.map(sweep,cases) for row in group]
    table(OUT/"pressure.csv",rows)
    print(len(rows),sum(r["copies"] for r in rows))


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--workers",type=int,default=6)
    main(parser.parse_args().workers)
