"""Secondary short normal disturbance probe after the common static bias trial."""
from itertools import product
import numpy as np
from .route_b_fork import config,SurfaceRun,endpoint,save_trace
from .fork_review import rules
from .peg_dual import save
from .records import ROOT,record_run,_write_json


def trial(folder,level,sign,rep):
    name = f"pulse_{level}_{sign}_{rep}"
    path = folder/name
    path.mkdir()
    ep = config("endpoints")["surface"]
    bias = sign*(.12,.13)[level]
    run = SurfaceRun(config("surface"),dict(seed=533000+4*level+sign+1+rep,slope_rad=0.,
        radius_m=.15-.01*rep,offset_m=0.,bias_rad=0.,friction=.02))
    idx = run.model.body("head").id
    common = (.048,.3,0.)
    for j in range(80):
        run.data.xfrc_applied[idx,2] = bias*(j+1)/80
        run.advance(1,common)
    snap = run.snapshot()
    view = run.view()
    _write_json(path/"visible.json",view)
    chosen = rules("S",view)
    rows = []
    for action,target in (("ease",.26),("maintain",.30),("press",.34)):
        r = SurfaceRun.restore(snap)
        r.advance(240,(.048,target,0.))
        early = endpoint(r,ep)
        r.data.xfrc_applied[idx,2] = 0.
        r.advance(681,common)
        end = endpoint(r,ep)
        rows.append(save_trace(path,action,np.asarray(r.trace),80,240,not early["failure"],early["ph"],
            end["completed"],end["failure"],name=name,bias=bias,rep=rep,**chosen,
            coverage=end["ph"],loss=end["loss_fraction"],rmse=end["rmse_n"],arc=end["final_arc_m"]))
    if len({r["prefix"] for r in rows})!=1:
        raise ValueError("unpaired prefix")
    return rows


def run():
    with record_run("surface_pulse",ROOT/"configs/surface.json") as rec:
        (rec.path/"protocol.md").write_bytes((ROOT/"docs/reviews/20261223_route_b_surface_pulse.md").read_bytes())
        rows = [r for case in product((0,1),(-1,1),(0,1)) for r in trial(rec.path,*case)]
        save(rec.path/"branches.csv",rows)
        rec.summary.update(starts=len(rows),completed=sum(r["completed"] for r in rows),
                           **{key:sum(r["completed"] and r[key]==r["action"] for r in rows)
                              for key in ("vision","current","history")})
    print(rec.path)


if __name__=="__main__":
    run()
