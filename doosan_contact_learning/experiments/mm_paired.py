"""Paired hidden-target experiments. No robot access."""
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from math import pi,cos,sin
import numpy as np
from contact_sim.paired_v54 import World
from .scale_v54 import ROOT,save,record_run

CFG = ROOT/"configs/mm_paired_v54.json"
PROTOCOL = ROOT/"docs/reviews/20261223_mm_paired_protocol.md"
METHODS = ("vision","pose","current","filtered","moment","history","short","long",
           "active","probe","wait","reobserve","exit")


def design(cfg):
    for task in ("P","I"):
        for profile,p in cfg["profiles"].items():
            for camera in cfg["camera_mm"]:
                for b in range(cfg["blocks"]):
                    a = b*pi/4
                    axis = b%4
                    shift = (axis+1)*pi/4
                    for yaw in ([0] if task=="P" else [0,6*(-1)**axis]):
                        yield dict(parent=f"{task}_{profile}_{camera}_{b}_{yaw}",task=task,
                            block=axis,azimuth=b,profile=profile,camera_mm=camera,
                            mu=.18+.04*axis,yaw=yaw*pi/180,
                            chamfer_mm=(cfg["P"]["chamfer_mm"] if profile=="base" else 1) if task=="P" else 0,
                            camera_x=camera*cos(a),camera_y=camera*sin(a),
                            mount_x=p["mount_mm"]*cos(shift),mount_y=p["mount_mm"]*sin(shift),
                            track_x=-p["tracking_mm"]*sin(shift),track_y=p["tracking_mm"]*cos(shift),
                            error_x=camera*cos(a)+p["mount_mm"]*cos(shift)-p["tracking_mm"]*sin(shift),
                            error_y=camera*sin(a)+p["mount_mm"]*sin(shift)+p["tracking_mm"]*cos(shift))


def batch(args):
    cfg,c,root = args
    world = World(cfg,c)
    folder = root/c["parent"]
    folder.mkdir()
    methods = METHODS
    if c["task"]=="P" and c["camera_mm"]==3 and c["block"]==0:
        methods += ("left","right")
    cache,rows = {},[]
    for method in methods:
        # Reuse identical full trajectories only after verifying their common prefix.
        t,r = world.run(method)
        prefix = sha256(t[:world.k].tobytes()).hexdigest()
        digest = sha256(t.tobytes()).hexdigest()
        if digest not in cache:
            cache[digest] = method
            np.savez_compressed(folder/(method+".npz"),trace=t)
        dx,dy = r["move_x"],r["move_y"]
        dot = dx*c["error_x"]+dy*c["error_y"]
        rows.append(dict(**c,**r,prefix=prefix,trace=cache[digest],digest=digest,
                         wrong=dot>1e-8,unknown=not (dx or dy)))
    if len({x["prefix"] for x in rows})!=1:
        raise ValueError("prefix")
    return rows


def run():
    with record_run("mm_paired",CFG) as rec:
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        cfg = rec.parameters
        jobs = [(cfg,c,rec.path) for c in design(cfg)]
        with ProcessPoolExecutor(9) as pool:
            rows = []
            for j,group in enumerate(pool.map(batch,jobs)):
                rows.extend(group)
                if j%8==7:
                    save(rec.path/"episodes.csv",rows)
        save(rec.path/"episodes.csv",rows)
        rec.summary.update(parents=len(jobs),branches=len(rows))
    print(rec.path)


if __name__=="__main__":
    run()
