"""V5.3 retrospective audit. No new rollouts, model changes or action authority."""
from collections import Counter
from copy import deepcopy
import csv
import json
import math

import numpy as np

from policy.load_model import classify
from policy.envelope import Bounds
from . import branch, calibrate, calibration_data, episode, horizon_resistance
from .horizon_review import SOURCE
from .identify import checked
from .peg_dual import save
from .peg_pilot import PEG_HALF_LENGTH_M, PLATE_HALF_THICKNESS_M
from .records import ROOT, record_run

CONFIG = ROOT/"configs/review_v53.json"
ZERO = PEG_HALF_LENGTH_M+PLATE_HALF_THICKNESS_M
BANDS = ("<0.85","0.85–1.15","(1.15,2]","(2,3]","(3,4]","(4,5]",">5")
ROLES = ("model_fit","residual_cal","validation","diagnostic")
MODES = ("approach","mouth","inside")


def band(mm):
    if not math.isfinite(mm):
        raise ValueError("nonfinite depth")
    if mm < .85:
        return BANDS[0]
    return BANDS[1+sum(mm>x for x in (1.15,2,3,4,5))]


def archive(cfg, peg):
    folder = ROOT/"outputs/calibrate"/peg.base["calibration_run"]
    meta = json.loads(checked(folder/"manifest.json",peg.base["calibration_manifest_sha256"]).read_bytes())

    def read(name):
        return json.loads(checked(folder/name,meta["artifact_sha256"][name]).read_bytes())

    cal, settings, info = map(read,("calibration.json","config.json","summary.json"))
    scope, models, source = calibration_data.inputs(settings)
    primary = cfg["primary"]
    if (scope["primary"]!=primary or models[primary]!=peg.model or cal["radii"][primary]!=peg.radii
            or sorted(cal["family_ids"])!=sorted(g["group_id"] for g in source.groups
                                                 if g["split_role"]=="residual_cal")):
        raise ValueError("model or calibration provenance mismatch")
    diag = ROOT/"outputs/calibration_data"/info["diagnostic_run"]
    checked(diag/"manifest.json",info["diagnostic_manifest_sha256"])
    groups, reader = calibrate.diagnostics(diag,settings,source)
    variant = peg.model["source"]["variant"]
    for role in ROLES:
        read_file = reader if role=="diagnostic" else source.read
        if role in ("model_fit","validation"):
            samples = source.samples(variant,role)
        else:
            samples = calibrate.samples(groups if role=="diagnostic" else source.groups,
                                        read_file,role,variant,source.cfg)
        for s in samples:
            key = variant+"/"+s["episode_id"]+"/"
            status = read_file(key+"status.json")
            trace = read_file(key+"trace.npy")
            contact = read_file(key+"contacts.npy")[:,0]>0
            k = status["decision_step"]
            row = state(s["view"],trace[:k+1,3],contact[:k+1],peg.mode_limits)
            if row["modes"]!="|".join(s["modes"]):
                raise ValueError("mode mismatch")
            yield dict(role=role,group=s["group_id"],episode=s["episode_id"],
                       design=status["planned_stage"],action=s["action"],**row)


def state(view, world_z, contacts, limits):
    vision = view["vision"]
    pose = view["pose"]["values"][-1]
    age = vision["age_s"]
    lag = round(age/branch.DT)
    if lag<0 or lag>=len(world_z) or not math.isclose(lag*branch.DT,age):
        raise ValueError("unaligned vision")
    visible = vision["values"][-1]["tip_m"][2]*1000
    modes, force = classify(view,limits)
    window = contacts[-branch.STRIDE-1:]
    return dict(band=band(visible),modes="|".join(modes),visible_mm=visible,
                sample_mm=(ZERO-world_z[-1-lag])*1000,true_mm=(ZERO-world_z[-1])*1000,
                age_ms=age*1000,velocity_mm_s=pose["velocity_m_s"][2]*1000,
                path_error_mm=pose["error_m"][2]*1000,
                tracking_mm=(pose["center_m"][2]-pose["previous_cmd_m"][2])*1000,
                cumulative_mm=(pose["previous_cmd_m"][2]-pose["reference_m"][2])*1000,
                tilt_deg=0,force_n=force,contact=int(contacts[-1]),
                switch20=int(np.any(window[1:]!=window[:-1])))


def summarize(rows):
    for role in ROLES:
        for mode in MODES:
            for label in BANDS:
                sub = [r for r in rows if r["role"]==role and r["band"]==label
                       and mode in r["modes"].split("|")]
                n = len({r["group"] for r in sub})
                if n!=len(sub):
                    raise ValueError("duplicate family")
                row = dict(role=role,mode=mode,band=label,families=n,
                           stages=json.dumps(Counter(r["design"] for r in sub)),
                           actions=json.dumps(Counter(r["action"] for r in sub)),
                           contact_fraction=sum(r["contact"] for r in sub)/n if n else None,
                           switches=sum(r["switch20"] for r in sub))
                for key in ("sample_mm","true_mm","visible_mm","age_ms","velocity_mm_s",
                            "tracking_mm","cumulative_mm","path_error_mm","tilt_deg"):
                    values = [r[key] for r in sub]
                    row[key+"_min"] = min(values,default=None)
                    row[key+"_max"] = max(values,default=None)
                yield row


def probes(context, seed):
    # Construct idealized visible frames only, never feed these to a simulator.
    cases = [
        ("coaxial",0,0,"check_clearance"),("before_band",.149,.003,"free_check"),
        ("boundary",.15,.003,"free_check"),("past_band",.151,.003,"free_check"),
        ("low_load",.50,.003,"free_check"),("contact",.50,.012,"contact_check"),
        ("lost",.50,0,"reassess"),("overlap",.9,.012,"both_modes"),
        ("overlap_low",.9,.003,"check_support"),("retreat",.7,.003,"reassess"),
        ("reentry",.8,.012,"contact_check"),("deep",3,0,"check_support"),
        ("goal",5,0,"hold_100ms"),("missing",.5,0,"invalid_observation"),
        ("stale",.5,0,"invalid_observation")]
    for name,mm,force,expected in cases:
        view = deepcopy(seed)
        view["vision"]["values"][-1].update(tip_m=[0.,0.,mm/1000],axis=[0.,0.,1.])
        center = [0.,0.,mm/1000-PEG_HALF_LENGTH_M]
        view["pose"]["values"][-1].update(center_m=center,reference_m=center,
            previous_cmd_m=center,error_m=[0.]*3,velocity_m_s=[0.]*3)
        for frame in view["wrist"]["values"]:
            frame["wrench"] = [0.,0.,-force,0.,0.,0.]
        if name=="missing":
            view = None
        elif name=="stale":
            view["vision"]["age_s"] = .2
        menu = episode.screen("peg","B2",view,context,0)
        modes = menu.peg_result.modes if menu.peg_result else ()
        choice = menu.choose(view,context,"B2")
        reason = menu.rejected.get("advance_1_zero", next(iter(menu.rejected.values()),""))
        yield dict(case=name,visible_mm=mm,force_n=force,expected_check=expected,
                   modes="|".join(modes),allowed="|".join(menu.commands),choice=choice,
                   exit="continue" if choice else ("invalid_observation" if view is None else "empty"),
                   reason="" if choice else reason,retreat_reject=menu.rejected.get("retreat",""),hold_available="zero" in menu.commands)


def constraints(read, context, table):
    frames, rows = [], []
    decisions = list(csv.DictReader(read("decisions.csv").read_text().splitlines()))
    for ep in csv.DictReader(read("episodes.csv").read_text().splitlines()):
        group = ep["group"]
        views = json.loads(read(group+".json").read_bytes())
        trace = np.load(read(group+".npy")).reshape(-1,branch.STEPS+1,len(branch.COLUMNS))
        prefix = np.load(read(group+"/trace.npy"))
        t = np.vstack([*trace[:,:-1],trace[-1,-1:]])
        np.testing.assert_array_equal(t[:,0],np.arange(branch.START,branch.START+len(t)))
        z = np.r_[prefix[:branch.START,3],t[:,6]]
        stream = [r for r in decisions if r["group"]==group]
        if len(stream)!=len(views) or len(trace)!=sum(bool(r["executed"]) for r in stream):
            raise ValueError("unaligned execution history")
        for i,view in enumerate(views):
            k = i*branch.STEPS
            info = state(view,z[:branch.START+k+1],t[:k+1,1]>0,context[-1].mode_limits)
            # No contact history saved before the decision in this archive.
            if not i:
                info["switch20"] = None
            info.update(group=group,index=i,empty=i==len(views)-1 and ep["exit"]=="empty")
            action = stream[i]["executed"]
            if action:
                segment = trace[i]
                sign = {"advance_1_zero":1,"retreat":-1}[action]
                response = (segment[-1,2]-segment[0,2])*1000
                prior_z = trace[i-1,-1,9] if i else prefix[branch.START-1,6]
                delta = (prior_z-segment[-1,9])*1000
                if not math.isclose(delta,sign*.1,abs_tol=1e-10):
                    raise ValueError("cumulative command mismatch")
                info.update(action=action,reversed=int(i>0 and stream[i-1]["executed"]!=action),
                            cmd_delta_mm=delta,response_mm=response,nonpositive=int(response*sign<=0))
            frames.append(info)
            if not info["empty"]:
                continue
            menu = episode.screen("peg","B2",view,context,i)
            checks = {c.action.action_id:c for c in menu.peg_result.checks}
            for r in horizon_resistance.explain(view,context):
                check = checks[r["action"]]
                margins = dict(zip(Bounds._fields,check.margins,strict=True))
                support = {role+"_"+mode:table[role,mode,info["band"]]
                           for role in ROLES for mode in info["modes"].split("|")}
                if r.pop("modes")!=info["modes"]:
                    raise ValueError("inconsistent mode replay")
                rows.append(dict(**info,**r,reasons="|".join(check.reasons),
                                 executed=False,physical_violation="unknown",**margins,**support))
    if len(rows)!=30 or len(frames)!=555:
        raise ValueError("incomplete horizon audit")
    return frames,rows


def run():
    with record_run("review_v53",CONFIG) as rec:
        cfg = rec.parameters
        if any(cfg[k] is not False for k in ("training","action_release","formal")):
            raise ValueError("offline archive review only")
        meta = json.loads(checked(SOURCE/"manifest.json",cfg["horizon_sha256"]).read_bytes())

        def read(name):
            return checked(SOURCE/name,meta["artifact_sha256"][name])

        c = next(episode.cases(json.loads(read("config.json").read_bytes())))
        model = c.context[-1]
        families = list(archive(cfg,model))
        if Counter(r["role"] for r in families)!=dict(zip(ROLES,(84,63,42,105))):
            raise ValueError("incomplete archive")
        coverage = list(summarize(families))
        table = {(r["role"],r["mode"],r["band"]):r["families"] for r in coverage}
        frames,rows = constraints(read,c.context,table)
        for name,data in (("families",families),("support",coverage),("frames",frames),
                          ("constraints",rows),("flow",list(probes(c.context,c.initial[1])))):
            save(rec.path/(name+".csv"),data)
        from .review_v53_plot import plots
        plots(rec.path/"figures",families,frames,read)
        rec.summary.update(horizon=SOURCE.name,calibration=model.base["calibration_run"],
                           primary=cfg["primary"],families=len(families),frames=len(frames),
                           reversals=sum(r.get("reversed",0) for r in frames),
                           unaligned=sum(r.get("reversed",0)*r.get("nonpositive",0) for r in frames),
                           empty=sum(f["empty"] for f in frames),actions=len(rows),
                           training=False,action_release=False,formal=False)
    return rec.path


if __name__=="__main__":
    print(run())
