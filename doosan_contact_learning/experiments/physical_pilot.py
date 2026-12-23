"""T40 paired development pilot. No holdout, training or hardware."""
from collections import Counter
import json
import numpy as np

from . import branch, episode, placement, surface
from .peg_dual import Audit, save
from .peg_pilot import PEG_HALF_LENGTH_M, PLATE_HALF_THICKNESS_M, simulate
from .records import ROOT, record_run, _write_json

PROTOCOL = ROOT/"docs/reviews/20261223_T40_protocol_v1.md"


def design(settings):
    for i in range(20):
        seed = 401000+i
        rng = np.random.default_rng(seed)
        angle = rng.uniform(0, 2*np.pi)
        gap = (.00045, .00055)[i//10]
        offset = (.00106, .00130)[i//5 % 2]
        xy = [offset*np.cos(angle), offset*np.sin(angle)]
        z = PEG_HALF_LENGTH_M+PLATE_HALF_THICKNESS_M
        yield "peg", dict(group_id=f"mouth_dev_{seed}", seed=seed, split_role="development",
                          peg_radius_m=.005, bore_radius_m=.005+gap, chamfer_m=.001,
                          offset_m=offset, angle_rad=angle, clamp_rad=rng.uniform(0,np.pi/16),
                          friction=(.3,.7)[i%2], initial=xy+[z+.00045],
                          target=xy+[z-(gap+.001-offset+.0002)], delta=[0.,0.,0.],
                          stratum=f"{gap*1e6:.0f}_{offset*1e6:.0f}")
    for task, make, seed in (("surface",surface.plan,402000),("placement",placement.design,403000)):
        for f in list(make(dict(settings[task],seed=seed)))[:12]:
            label = f["shape"] if task=="surface" else ("tight" if f["clearance_m"]<.0001375 else "wide")
            yield task, dict(f,split_role="development",stratum=label)


def prepare(template, fixture, settings, root):
    group = fixture["group_id"]
    case = episode.Case(template.task,group,fixture,template.context,template.endpoint)
    if case.task=="peg":
        path = root/group
        path.mkdir()
        audit = Audit()
        status = simulate(settings,fixture,path,audit=audit)
        _write_json(path/"status.json",status)
        if status["decision_step"] != branch.START:
            raise ValueError("unexpected fork")
        view = (json.loads((path/"visible.json").read_bytes())
                if status["status"]!="invalid_observation" else None)
        case.initial = (audit.snap,view,np.load(path/"trace.npy")[:branch.START+1].copy(),
                        branch.disturbance(template.context[0],fixture["seed"],0))
    return case


def run():
    with record_run("physical_pilot",episode.CONFIG) as rec:
        root = rec.path
        (root/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        templates = {c.task:c for c in episode.cases(rec.parameters)}
        jobs, _, _ = branch.inputs(templates["peg"].context[0])
        settings = {t:c.context[0] for t,c in templates.items()}
        settings["peg"] = jobs[0][0]
        plan = list(design(settings))
        _write_json(root/"plan.json",plan)
        episodes, decisions = [], []
        for i,(task,f) in enumerate(plan):
            case = prepare(templates[task],f,settings["peg"],root)
            for order,method in enumerate(("B1","B2")[::(-1)**i],1):
                ep, part = episode.play(case,method,root)
                episode.audit_views(case,method,part,root/ep["views"])
                ep.update(stratum=f["stratum"],order=order,overload="overload" in ep["flags"].split("|"))
                episodes.append(ep)
                decisions.extend(part)
            save(root/"episodes.csv",episodes)
            save(root/"decisions.csv",decisions)
        episode.reconcile(episodes,decisions)
        pairs = list(episode.paired(episodes,decisions,root))
        if len(pairs)!=44 or len(episodes)!=88:
            raise ValueError("pilot incomplete")
        for pair in pairs:
            a,b = sorted((e for e in episodes if e["group_id"]==pair["group_id"]),key=lambda e:e["method"])
            pair.update(stratum=a["stratum"],delta_ph=b["ph"]-a["ph"],
                        delta_current=b["current"]-a["current"],
                        delta_overload=int(b["overload"])-int(a["overload"]),
                        delta_qualified=int(b["qualified"])-int(a["qualified"]))
        save(root/"pairs.csv",pairs)
        rec.summary.update(episodes=len(episodes),decisions=len(decisions),
                           exits=dict(Counter(e["exit_reason"] for e in episodes)),
                           training=False, action_release=False, formal=False)
    return root


if __name__=="__main__":
    print(run())
