"""T32d deterministic development collection. Never use the R4 diagnostic budget."""
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
import json
import numpy as np

from contact_sim.placement import SlotRun, SlotPoint
from policy.placement import commands, MENU
from .identify import checked
from .records import ROOT, record_run, _write_json, _sha256
from .peg_dual import save

CONFIG = ROOT/"configs"/"placement.json"
ROLES = ("model_fit","residual_cal","validation")


def design(cfg):
    if any(cfg[k] is not False for k in ("diagnostic","training","action_release")) or cfg["dt_s"]!=.00025:
        raise ValueError("offline development only")
    for i in range(36):
        seed = cfg["seed"]+i
        rng = np.random.default_rng(seed)
        angle = rng.uniform(-np.pi,np.pi)
        offset = rng.uniform(.000015,.000095)
        yield dict(group_id=f"slot_dev_{seed}",seed=seed,split_role=ROLES[i//12],
                   x_m=float(offset*np.cos(angle)),y_m=float(offset*np.sin(angle)),
                   clearance_m=rng.uniform(.000115,.00016),bias_m=rng.uniform(-5e-6,5e-6),
                   friction=rng.uniform(.1,.25),yaw_rad=rng.uniform(-.012,.012))


def save_snapshot(run,folder):
    state,fields = run.snapshot()
    np.save(folder/"state.npy",state)
    _write_json(folder/"prefix.json",dict(fields,ref=fields["ref"].tolist(),
                                         points=[asdict(p) for p in fields["points"]]))


def restore(run,folder):
    fields = json.loads((folder/"prefix.json").read_bytes())
    fields["points"] = [SlotPoint(**p) for p in fields["points"]]
    fields["ref"] = np.array(fields["ref"])
    run.reset((np.load(folder/"state.npy"),fields))


def collect(job):
    cfg,f,root = job
    folder = root/f["group_id"]
    folder.mkdir()
    run = SlotRun(cfg,f)
    run.advance((0.,0.,0.),.02)
    save_snapshot(run,folder)
    view = run.view()
    _write_json(folder/"view.json",view)
    menu = commands(view)
    if set(menu)!=set(MENU) or len(set(menu.values()))!=len(MENU):
        raise ValueError("incomplete menu")
    run.advance(menu["straight"])
    original = np.asarray(run.trace)
    checks = []
    for a in MENU:
        restore(run,folder)
        if run.view()!=view:
            raise ValueError("changed observation")
        run.advance(menu[a])
        trace = np.asarray(run.trace)
        if trace.shape!=(480,16):
            raise ValueError("truncated development action")
        if a=="straight":
            np.testing.assert_array_equal(trace,original)
        np.save(folder/(a+".npy"),trace[80:])
        checks.append(dict(group_id=f["group_id"],role=f["split_role"],action=a,
                           contacts=int(sum(trace[80:,15]>0)),peak_penetration_m=trace[:,13].max()))
    if f["split_role"]=="validation":
        for a in [*reversed(MENU),"straight"]:
            restore(run,folder)
            run.advance(menu[a])
            np.testing.assert_array_equal(np.asarray(run.trace)[80:],np.load(folder/(a+".npy")))
    return checks


def run():
    with record_run("placement",CONFIG) as rec:
        cfg = rec.parameters
        checked(ROOT/"configs"/"endpoints.json",cfg["endpoints_sha256"])
        families = list(design(cfg))
        _write_json(rec.path/"plan.json",families)
        rec.event("frozen",_sha256(rec.path/"plan.json"))
        with ProcessPoolExecutor(max_workers=8) as pool:
            checks = [r for part in pool.map(collect,[(cfg,f,rec.path) for f in families]) for r in part]
        save(rec.path/"branches.csv",checks)
        rec.summary.update(groups=len(families),actions=len(checks),contact=sum(r["contacts"]>0 for r in checks),
                           reverse_groups=12,training=False,action_release=False)
    return rec.path


if __name__=="__main__":
    print(run())
