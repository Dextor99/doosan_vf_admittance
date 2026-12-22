"""R4 one-off surface experiment. Use surface_gate_review for routine reproduction."""
from concurrent.futures import ProcessPoolExecutor
import json
import numpy as np

from contact_sim.surface import SurfaceRun
from policy.surface import MENU, decisions
from .gate import select
from .identify import checked
from .peg_dual import save
from .recheck import archive
from .records import ROOT, record_run, _write_json, _sha256
from .surface import restore, save_state
from .surface_review import score, endpoint

CONFIG = ROOT/"configs"/"surface_gate.json"
PROTOCOL = ROOT/"docs"/"reviews"/"20261222_R4_surface_protocol_v1.md"
METHODS = ("G","B1","B2","P")


def design(cfg):
    if (cfg["selection_trials"] != list(range(4)) or cfg["check_trials"] != list(range(4,8))
            or cfg["seed"] != 421600 or cfg["external_force_n"] != .004
            or cfg["minimum_gain"] != .02 or cfg["max_empty_rate"] != .2
            or cfg["training"] is not False or cfg["action_release"] is not False):
        raise ValueError("not the registered design")
    families = []
    for i in range(60):
        seed = cfg["seed"]+i
        rng = np.random.default_rng(seed)
        shape = ("flat","slope","arc")[i//20]
        edge = i%20 >= 10
        bias = .015 if edge else .008
        families.append(dict(group_id=f"surface_gate_{seed}", seed=seed, shape=shape,
                             split_role="diagnostic", level="edge" if edge else "regular",
                             slope_rad=(-1)**(i//2)*rng.uniform(.03,.06) if shape=="slope" else 0.,
                             radius_m=rng.uniform(.125,.2) if shape=="arc" else 0.,
                             offset_m=(-1)**i*rng.uniform(*( (65e-6,105e-6) if edge else (0.,65e-6) )),
                             bias_rad=rng.uniform(-bias,bias), friction=rng.uniform(.012,.03)))
    return families


def inputs(cfg):
    src = ROOT/"outputs"/"surface_review"/cfg["source"]
    meta = archive(src,cfg["source_hash"],"surface_review")
    for f in ("policy/surface.py","contact_sim/surface.py","tasks/endpoints.py",
              "experiments/surface_review.py","experiments/surface.py","experiments/decision_data.py"):
        checked(ROOT/f,meta["source_sha256"][f])
    settings = meta["parameters"]
    env = json.loads(checked(ROOT/"configs"/"surface.json",cfg["environment_hash"]).read_bytes())
    ep = json.loads(checked(ROOT/"configs"/"endpoints.json",env["endpoints_sha256"]).read_bytes())["surface"]
    model = json.loads((src/"model.json").read_bytes())
    for k in ("weights","radius"):
        model[k] = np.array(model[k])
    return dict(env,path_band_m=ep["path_band_m"]), ep, model, settings


def freeze(root, families, context):
    env, ep, model, _ = context
    states = []
    for f in families:
        eid = f["group_id"]
        folder = root/eid
        folder.mkdir()
        run = SurfaceRun(env,f)
        run.advance(80,MENU["nominal"])
        save_state(folder,run.snapshot())
        view = None if run.failure else run.view()
        _write_json(folder/"view.json",view)
        checks, choices = decisions(view,model,env)
        _write_json(folder/"margins.json",checks)
        allowed = sorted(a for a,m in checks.items() if m>=0)
        states.append(dict(episode_id=eid,block=eid,shape=f["shape"],level=f["level"],
                           missing=view is None,prefix_failure=run.failure,allowed="|".join(allowed),
                           count=len(allowed),p0=endpoint(run,ep)["ph"] if run.step>1 else 0.,
                           **{m:choices.get(m,"") for m in METHODS}))
    save(root/"states.csv",states)
    return states


def forces(seed, trial, amplitude):
    angles = np.random.default_rng([421600,seed,trial]).uniform(0,2*np.pi,12)
    return amplitude*np.c_[np.cos(angles),np.sin(angles),np.zeros(12)]


def advance(run, n, action, force):
    end = run.step+n
    body = run.model.body("head").id
    while run.step < end and not run.failure:
        i = (run.step-80)//80
        run.data.xfrc_applied[body,:3] = force[i]
        run.advance(min(end-run.step,80-run.step%80),MENU[action])


def peaks(trace, cfg):
    force = (trace[:,10:13]*trace[:,17:20]).sum(axis=1)
    moment = np.linalg.norm(trace[:,13:16],axis=1)
    values = np.c_[force,moment,abs(trace[:,2])]
    limits = np.array([cfg["max_normal_n"],cfg["max_moment_nm"],cfg["path_band_m"]])
    peak = values.max(axis=0)
    return dict(actual_ok=bool(np.all(peak<=limits)),grid_ok=bool(np.all(values[::80]<=limits)),
                normal_n=peak[0],moment_nm=peak[1],path_m=peak[2],steps=len(trace))


def simulate(job):
    root, cfg, context, state, phase, trial = job
    env, ep, model, settings = context
    eid = state["episode_id"]
    folder = root/eid
    base = restore(folder)
    force = forces(base.fixture["seed"],trial,cfg["external_force_n"])
    np.save(folder/f"force_{trial}.npy",force)
    snapshot = base.snapshot()
    physical, outcomes = [], []
    for a in MENU:
        allowed = a in state["allowed"].split("|")
        if not allowed and phase=="check":
            continue
        run = SurfaceRun.restore(snapshot)
        advance(run,400,a,force)
        first = np.asarray(run.trace)[80:]
        key = dict(episode_id=eid,phase=phase,trial=trial,first=a)
        physical.append(dict(**key,allowed=allowed,**peaks(first,env)))
        if not allowed:
            np.save(root/"rejected"/f"{eid}_{trial}_{a}.npy",first)
            continue
        p1 = endpoint(run,ep)["ph"]
        seq = [a]
        for n in (400,121):
            if run.failure:
                break
            view = run.view()
            follow = decisions(view,model,env)[1].get("B2")
            if not follow:
                run.failure = "empty" if view else "invalid_observation"
                break
            seq.append(follow)
            advance(run,n,follow,force)
        name = f"{eid}/{trial}_{a}.npy"
        np.save(root/name,run.trace)
        outcomes.append(dict(**key,trace=name,sequence="|".join(seq),
                             **score(run,ep,settings,state["p0"],p1)))
    return physical, outcomes


def run():
    cfg = json.loads(CONFIG.read_bytes())
    families, context = design(cfg), inputs(cfg)
    # Atomic claim across concurrent launches. Analysis has a separate read-only entry.
    lock = ROOT/"outputs"/"surface_gate"/"registered"
    lock.parent.mkdir(exist_ok=True)
    with lock.open("x") as stream:
        stream.write(_sha256(PROTOCOL)+"\n")
    with record_run("surface_gate",CONFIG) as rec:
        root = rec.path
        (root/"rejected").mkdir()
        (root/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        _write_json(root/"plan.json",dict(families=families,menu=MENU))
        rec.event("registered",_sha256(root/"protocol.md"))
        states = freeze(root,families,context)
        rec.event("states_frozen",_sha256(root/"states.csv"))
        with ProcessPoolExecutor(max_workers=10) as pool:
            for phase in ("selection","check"):
                trials = cfg[phase+"_trials"]
                jobs = [(root,cfg,context,s,phase,t) for s in states for t in trials if not s["missing"]]
                physical, outcomes = [], []
                for ph, out in pool.map(simulate,jobs):
                    physical.extend(ph)
                    outcomes.extend(out)
                if len(outcomes)!=sum(s["count"] for s in states)*len(trials):
                    raise ValueError("incomplete accepted actions")
                save(root/(phase+"_physical.csv"),physical)
                save(root/(phase+"_outcomes.csv"),outcomes)
                rec.summary[phase] = dict(physical=len(physical),outcomes=len(outcomes))
                if phase=="selection":
                    means = select(states,outcomes,trials)
                    save(root/"means.csv",means)
                    save(root/"selected.csv",states)
                    rec.event("choices_frozen",_sha256(root/"selected.csv"))
        rec.summary.update(groups=len(states),training=False,action_release=False)
    return root


if __name__=="__main__":
    print(run())
