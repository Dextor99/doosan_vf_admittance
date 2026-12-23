"""V5.3 B: offline three-slide development. No learned screen or robot."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from dataclasses import replace
import json
from time import perf_counter_ns

import numpy as np

from contact_sim.admittance import AdmittanceConfig, LateralAdmittance
from policy.envelope import Bounds
from policy.load_model import features
from tasks.interfaces import Candidate
from . import branch, episode, physical_pilot
from .free_advance_v53 import STEP, loads, free_choice, PEG_HALF_LENGTH_M, PLATE_HALF_THICKNESS_M
from .peg_dual import save
from .pilot_report import RUN
from .records import ROOT, record_run, _write_json

CONFIG = ROOT/"configs/translation_v53.json"
PROTOCOL = ROOT/"docs/reviews/20261223_V53_B_protocol.md"
METHODS = ("axial","vision","admittance","recover")
ZERO = PEG_HALF_LENGTH_M+PLATE_HALF_THICKNESS_M


class Controller:
    def __init__(self, method, clearance, context, gains):
        if method not in METHODS:
            raise ValueError("unknown method")
        self.method = method
        self.phase = "center" if method=="vision" else "insert"
        self.recoveries = self.waits = 0
        self.clearance = clearance
        self.box = np.asarray(context[1]["peg"]["reference_box_m"])
        self.threshold = context[-1].mode_limits["contact_n"]
        self.adm = LateralAdmittance(AdmittanceConfig(**gains))

    def decide(self, view):
        try:
            signal = features(view,(0.,)*3,"force")
            width = np.asarray(view["vision"]["values"][-1]["half_width_m"],float)
            pose = view["pose"]["values"][-1]
            last = np.asarray(pose["previous_cmd_m"],float)
            pos = np.asarray(pose["center_m"],float)
            if any(x.shape!=(3,) or not np.isfinite(x).all() for x in (width,last,pos)) or min(width)<0:
                return None,"invalid_observation"
        except (ValueError,IndexError,TypeError,KeyError):
            return None,"invalid_observation"
        depth = last[2]+PEG_HALF_LENGTH_M
        force = signal[3:6]
        loaded = np.linalg.norm(force)>=self.threshold
        step = np.zeros(3)
        if self.method=="recover" and self.phase=="insert" and loaded:
            if self.recoveries:
                return None,"blocked_again"
            self.recoveries += 1
            self.phase = "unload"
        if self.phase=="unload":
            if depth>-.00015+1e-12:
                step[2] = max(-STEP,-.00015-depth)
            elif loaded or np.max(abs(last-pos))>STEP:
                if self.waits>=2:
                    return None,"unload_failed"
                self.waits += 1
            else:
                self.phase = "center"
        if self.phase=="center":
            xy = signal[:2]
            if np.linalg.norm(abs(xy)+width[:2])+.000025 < self.clearance:
                self.phase = "insert"
            elif np.linalg.norm(xy)>1e-12:
                step[:2] = -xy*min(1.,STEP/np.linalg.norm(xy))
            else:
                return None,"uncertain_clearance"
        if self.phase=="insert":
            step[2] = np.clip(.0051-depth,0.,STEP)
            if step[2]<1e-12:
                step[2] = 0.
            if self.method=="admittance":
                old = np.array(self.adm.state.offset_task_m)
                for _ in range(5):
                    state = self.adm.step(force)
                step[:2] = (state.offset_task_m-old)[:2]
        if np.any(abs(last+step)>self.box):
            return None,"command_range"
        name = "hold" if self.phase=="insert" and not step[2] else self.phase
        return Candidate(name,(*step,0.,0.,0.)),""


def boundary_clock(snapshot, step, previous):
    """B-only fixed-step Euler plant. Require the exact accumulated simulator time."""
    # mjSTATE_INTEGRATION starts with mjSTATE_TIME. Only normalize this field
    # after reproducing every addition since the last verified boundary.
    if json.loads(snapshot.metadata)["step"]!=step:
        raise ValueError("wrong integration step")
    state = np.frombuffer(snapshot.integration,dtype=np.float64).copy()
    for _ in range(branch.STEPS):
        previous += branch.DT
    if state[0]!=previous:
        raise ValueError("unexpected accumulated time")
    state[0] = step*branch.DT
    return replace(snapshot,integration=state.tobytes())


class LongPeg(episode.Peg):
    def advance(self,cmd):
        previous = float(np.frombuffer(self.snap.integration,dtype=np.float64)[0])
        super().advance(cmd)
        self.snap = boundary_clock(self.snap,self.step,previous)


def play(case,method,root,cfg,gains):
    env = LongPeg(case)
    f = case.fixture
    ctl = Controller(method,f["bore_radius_m"]-f["peg_radius_m"],case.context,gains)
    name = case.group+"_"+method
    limits = Bounds(**case.context[-1].base["example_limits"])
    pre = loads(env.prefix[:,8:])
    failure = "prefix_overload" if min(pre.margins(limits).values())<0 else ""
    result = env.outcome()
    flags = episode.terminal(result,failure)
    rows,views = [],[]
    for i in range(cfg["segments"]):
        if flags:
            break
        start = perf_counter_ns()
        view = env.view()
        cmd,reason = ctl.decide(view)
        ms = (perf_counter_ns()-start)*1e-6
        views.append(view)
        executed = cmd is not None and ms<cfg["budget_ms"]
        if executed:
            env.advance(cmd)
            result = env.outcome()
            flags = episode.terminal(result,env.failure,i+1==cfg["segments"])
        else:
            flags = ["decision_timeout" if cmd else reason]
        delta = cmd.delta[:3] if cmd else (None,)*3
        rows.append(dict(episode=name,index=i,step=branch.START+i*branch.STEPS,compute_ms=ms,
                         choice=cmd.action_id if cmd else None,executed=executed,
                         dx=delta[0],dy=delta[1],dz=delta[2],depth_m=result["final_depth_m"],
                         exit=flags[0] if flags else ""))
    trace = env.trace()
    np.save(root/(name+".npy"),trace)
    _write_json(root/(name+".json"),views)
    data = episode.metrics(env)
    np.savez(root/(name+"_steps.npz"),**data)
    w = data["wrench"]
    passed = np.flatnonzero(data["progress"][:,0]*case.endpoint["target_m"]>=f["chamfer_m"])
    xy = trace[-1,4:6] if len(trace) else env.prefix[-1,1:3]
    ep = dict(episode=name,group=case.group,stratum=f["stratum"],method=method,exit=flags[0],
              flags="|".join(flags),qualified=flags[0]=="completed",executed=len(env.traces),
              recoveries=ctl.recoveries,first_throat_s=float(passed[0]*branch.DT) if len(passed) else None,
              total_s=env.step*branch.DT,net_m=result["final_depth_m"]+.00045,
              end_offset_m=np.linalg.norm(xy),preload_n=pre.resistance_max_n,
              loaded_s=np.count_nonzero(np.linalg.norm(w[:-1,:3],axis=1)>=ctl.threshold)*branch.DT,
              impulse_ns=float(np.linalg.norm(w[:-1,:2],axis=1).sum()*branch.DT),
              **loads(w)._asdict(),**result)
    return ep,rows


def fixtures(large):
    if large:
        saved = json.loads((RUN/"plan.json").read_bytes())
        result = [f for t,f in saved if t=="peg"]
        if len(result)!=20 or not all(f["split_role"]=="development" and f["seed"]==401000+i
                                     for i,f in enumerate(result)):
            raise ValueError("T40 development only")
        return result
    out = []
    for i,(label,x,y) in enumerate([("axis",0,0),("+X",1,0),("-X",-1,0),("+Y",0,1),("-Y",0,-1)]):
        seed = 532000+i
        xy = [.0006*x,.0006*y]
        out.append(dict(group_id=f"light_{seed}",seed=seed,split_role="development",stratum=label,
                        peg_radius_m=.005,bore_radius_m=.0055,clamp_rad=0.,chamfer_m=.001,friction=.3,
                        initial=xy+[ZERO+.00045],target=xy+[ZERO-.0003],delta=[0.]*3))
    return out


def group(args):
    template,settings,cfg,root,gains,f,i,large = args
    settings = deepcopy(settings)
    if not large:
        settings["sensors"]["vision"]["occluded_seq"] = []
    case = physical_pilot.prepare(template,f,settings,root)
    snap,view,prefix,original = case.initial
    if large:
        np.testing.assert_array_equal(prefix,np.load(RUN/case.group/"trace.npy")[:branch.START+1])
        if view!=json.loads((RUN/case.group/"visible.json").read_bytes()):
            raise ValueError("T40 view mismatch")
    forces = branch.disturbance(dict(case.context[0],max_segments=cfg["segments"]),f["seed"],0)
    np.testing.assert_array_equal(original,forces[:len(original)])
    case.initial = (snap,view,prefix,forces)
    probe,reason = free_choice(view,case.context)
    _write_json(root/case.group/"a1_probe.json",dict(action=probe.action_id if probe else None,reason=reason))
    start = i%len(METHODS)
    return [play(case,m,root,cfg,gains) for m in METHODS[start:]+METHODS[:start]]


def run(large=False):
    with record_run("translation_large" if large else "translation_light",CONFIG) as rec:
        cfg = rec.parameters
        if (any(cfg[k] is not False for k in ("training","formal","action_release"))
                or tuple(cfg["methods"])!=METHODS or cfg["segments"]!=80 or cfg["budget_ms"]!=50
                or cfg["seed"]!=532000):
            raise ValueError("translation protocol mismatch")
        template = next(episode.cases(json.loads(episode.CONFIG.read_bytes())))
        jobs,_,_ = branch.inputs(template.context[0])
        gains = json.loads((ROOT/"configs/closed_loop.json").read_bytes())["controller"]
        gains["max_speed_m_s"] = [.001,.001]
        plan = fixtures(large)
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        _write_json(rec.path/"plan.json",plan)
        _write_json(rec.path/"gains.json",gains)
        eps,ds = [],[]
        with ProcessPoolExecutor(max_workers=7) as pool:
            for results in pool.map(group,[(template,jobs[0][0],cfg,rec.path,gains,f,i,large)
                                            for i,f in enumerate(plan)]):
                for ep,rows in results:
                    eps.append(ep)
                    ds.extend(rows)
                save(rec.path/"episodes.csv",eps)
                save(rec.path/"decisions.csv",ds)
        rec.summary.update(groups=len(plan),decisions=len(ds),formal=False,training=False,action_release=False,
                           qualified={m:sum(e["qualified"] for e in eps if e["method"]==m) for m in METHODS})
    return rec.path


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--large",action="store_true")
    print(run(parser.parse_args().large))
