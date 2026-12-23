"""Rejudge original branches, export compact auditable development tables."""
from collections import defaultdict
from itertools import combinations
import json
import numpy as np
from .records import ROOT,record_run,_sha256
from .info_peg import CFG
from .info_offset import hidden,sign_action
from .info_surface import coverage,choices
from .fork_review import SOURCE,rules
from .fork_endpoints import PULSE
from .route_b_fork import config,DT
from .peg_dual import save
from .check_v53 import verify,read
from .measurability import history

RUNS = dict(route_b_fork=SOURCE,surface_pulse=PULSE)
for kind,run in dict(peg="20261223T064904_020622Z_28b2aeadff67",geometry="20261223T064930_938588Z_e20762898f2a",
    slot="20261223T065119_181649Z_fd51044a2dd0",surface="20261223T065119_180893Z_f0d3f6706a24",
    offset="20261223T065236_237136Z_d9fce4d55f41").items():
    RUNS["info_"+kind] = ROOT/"outputs"/("info_"+kind)/run


def old():
    parents,details = [],[]
    ep = config("endpoints")
    for src in (SOURCE,PULSE):
        groups = defaultdict(list)
        for r in read(src/"branches.csv"):
            groups[r["name"]].append(r)
        for name,rows in groups.items():
            task = rows[0].get("task","S")
            v = json.loads((src/name/"visible.json").read_bytes())
            decision = rules(task,v)
            if task=="S":
                decision.update(choices(v))
            for r in rows:
                action = r["action"]
                with np.load(src/name/(action+".npz")) as z:
                    tr = z["trace"]
                k = int(r["first_end"])
                extra = {}
                if task=="S":
                    extra = coverage(tr,ep["surface"])
                    np.testing.assert_allclose(extra["final_mm"],10*float(r["coverage"]),atol=1e-10)
                elif task=="I":
                    yaw = float(r["value"])+dict(minus=-.03,plus=.03,maintain=0.)[action]
                    extra.update(ideal_yaw=yaw,yaw_ok=abs(yaw)<=ep["placement"]["yaw_rad"],
                                 residual_yaw=abs(tr[k,3]),end_yaw=r["yaw"],held=r["held"])
                else:
                    fork = int(r["fork"])
                    samples = np.arange(0,fork-159,80)
                    trigger = samples[np.linalg.norm(tr[samples,15:18],axis=1)>=.003]
                    if not len(trigger) or trigger[0]+160!=fork:
                        raise ValueError("force trigger")
                    extra.update(trigger_s=fork*DT,force_sample_s=trigger[0]*DT,first_depth_mm=5+12*np.cos(tr[k,3])*np.cos(tr[k,4])-tr[k,2]*1000,
                                 end_depth_mm=float(r["depth"])*1000,remaining_mm=5-float(r["depth"])*1000)
                details.append(dict(parent=name,action=action,task=task,first_ok=r["first_ok"],p1=r["p1"],
                    first_end_s=k*DT,completed=r["completed"],reason=r["reason"],**extra))
            parents.append(dict(parent=name,task=task,successful="|".join(r["action"] for r in rows if r["completed"]=="True"),
                **decision))
    return parents,details


def peg_table():
    new = RUNS["info_peg"]
    by = defaultdict(dict)
    for r in read(SOURCE/"branches.csv"):
        if r["task"]=="P":
            by[r["name"]]["fixed",r["action"]] = r
    for r in read(new/"branches.csv"):
        by[r["name"]][r["group"],r["action"]] = r
    out = []
    for name,menu in by.items():
        v = json.loads((SOURCE/name/"visible.json").read_bytes())
        a = rules("P",v)["vision"]
        for act in ("plus","minus","maintain","unload"):
            with np.load(SOURCE/name/(act+".npz")) as x, np.load(new/name/"feedback"/(act+".npz")) as y:
                k = int(menu["fixed",act]["first_end"])
                np.testing.assert_array_equal(x["trace"][:k],y["trace"][:k])
        if len({r["prefix"] for (group,_),r in menu.items() if group!="depth"})!=1:
            raise ValueError("force trigger mismatch")
        for label,group,act in (("advance","direct","advance"),("force_wait","fixed","maintain"),
                ("force_correct","fixed",a),("depth_wait","depth","maintain"),("depth_correct","depth",a),
                ("continuous","fixed","admittance")):
            r = menu[group,act]
            out.append(dict(parent=name,method=label,trigger_s=int(r["fork"])*DT,completed=r["completed"],
                            time_s=r["time_s"],impulse_mNs=float(r["impulse"])*1e3,peak_n=r["resistance_max_n"]))
    return out


def levels():
    table = []
    def add(task,parent,context,results,methods):
        prior = None
        for key,a in methods.items():
            if a not in results:
                raise ValueError("unavailable action")
            success = results[a]
            table.append(dict(task=task,parent=parent,context=context,method=key,action=a,
                         completed=success,changed=prior is not None and prior[0]!=a,
                         gained=prior is not None and not prior[1] and success,
                         lost=prior is not None and prior[1] and not success,
                         successful="|".join(k for k in sorted(results) if results[k])))
            prior = a,success
    for stage in ("route_b_fork","info_surface","info_slot","info_offset"):
        src = RUNS[stage]
        groups = defaultdict(list)
        for r in read(src/"branches.csv"):
            if stage=="route_b_fork" and (r["task"]!="P" or r["action"]=="admittance"):
                continue
            groups[r.get("name",r.get("parent")),r.get("sweep",r.get("retreat",""))].append(r)
        for (parent,mode),items in groups.items():
            row = items[0]
            results = {r.get("move",r["action"]):r["completed"]=="True" for r in items}
            if stage=="route_b_fork":
                v = json.loads((src/parent/"visible.json").read_bytes())
                w = np.array(v["wrench"])
                a = rules("P",v)["vision"]
                # Retain position rule when lateral reaction is inside the dead zone.
                def correct(x):
                    return sign_action(x,.003) if abs(x)>.003 else a
                add("P",parent,"force_trigger",results,dict(position=a,current=correct(w[-1,0]),
                    filtered=correct(w[:,0].mean()),moment=correct(-w[:,4].mean()/.024)))
            elif stage=="info_surface":
                add("S",parent,("new" if row["novel"]=="True" else "old")+("_sweep" if mode=="True" else "_forward"),
                    results,{k:row[k] for k in ("base","current","filtered","trend","moment")})
            elif stage=="info_offset":
                v = json.loads((src/parent/"occluded.json").read_bytes())
                decisions = hidden(v)
                if any(decisions[k]!=row[k] for k in ("base","current","history","moment","last_moment","rounded")):
                    raise ValueError("information leak")
                add("I",parent,"mount_hidden",results,{k:row[k] for k in ("base","current","history","moment")})
                for key in ("vision","last_moment","rounded"):
                    add("I",parent,"mount_check",results,{key:row[key]})
            else:
                v = json.loads((src/parent/"visible.json").read_bytes())
                w = np.array(v["wrench"])
                for key in ("vision","occluded"):
                    def extend(signal,lim):
                        return sign_action(signal,lim) if abs(signal)>lim else row[key]
                    add("I",parent,key+("_retreat" if mode=="True" else "_direct"),results,
                        dict(pose=row[key],current=extend(w[-1,1],.003),filtered=extend(w[:,1].mean(),.003),
                             moment=extend(w[-4:,3].mean(),1e-5)))
    return table


def run():
    with record_run("info_review",CFG) as rec:
        archives = []
        for stage,src in RUNS.items():
            verify(src,stage)
            meta = json.loads((src/"manifest.json").read_bytes())
            for name,digest in meta["artifact_sha256"].items():
                if name.endswith(".npz"):
                    archives.append(dict(stage=stage,run=src.name,trace=name,sha256=digest,
                                    scoring_version="endpoints_v1+info_v1",manifest=_sha256(src/"manifest.json")))
        save(rec.path/"traces.csv",archives)
        parents,details = old()
        save(rec.path/"parents.csv",parents)
        save(rec.path/"old_branches.csv",details)
        save(rec.path/"peg_methods.csv",peg_table())
        table = levels()
        save(rec.path/"choices.csv",table)
        counts = defaultdict(list)
        for r in table:
            counts[r["context"],r["method"]].append(r)
        save(rec.path/"ablation.csv",[dict(context=c,method=m,n=len(rows),
             **{key:sum(int(r[key]) for r in rows) for key in ("completed","changed","gained","lost")})
             for (c,m),rows in counts.items()])
        surface = read(RUNS["info_surface"]/"branches.csv")
        matched = []
        for a,b in combinations(surface,2):
            if a["parent"]!=b["parent"] or a["action"]!=b["action"] or a["sweep"]==b["sweep"]:
                continue
            if abs(float(a["early_mm"])-float(b["early_mm"]))>.1 or abs(float(a["early_rmse"])-float(b["early_rmse"]))>.005:
                raise ValueError("unmatched prefix")
            matched.append(dict(parent=a["parent"],action=a["action"],forward=a["completed"],
                               sweep=b["completed"],back_mm=b["back_mm"],new_mm=b["new_mm"]))
        save(rec.path/"matched.csv",matched)
        rec.summary.update(history(config("measurability"),rec.path))
        rec.summary.update(parents=len(parents),matched=len(matched),training=False,formal=False,action_release=False)
    print(rec.path)


if __name__=="__main__":
    run()
