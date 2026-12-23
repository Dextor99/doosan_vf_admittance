"""T39 paired development regression. No training, new families or robot interface."""
from collections import Counter
from dataclasses import dataclass
import json
from time import perf_counter_ns

import numpy as np

from contact_sim.placement import SlotRun
from contact_sim.snapshot import Snapshot
from contact_sim.surface import SurfaceRun
from policy.episode import screen
from policy.surface import MENU
from tasks import endpoints
from .episode_progress import progress_trace
from . import branch
from .identify import checked
from .measurability import source
from .peg_dual import save
from .records import ROOT, record_run, _write_json

CONFIG = ROOT/"configs"/"episode.json"


@dataclass
class Case:
    task: str
    group: str
    fixture: dict
    context: tuple
    endpoint: dict
    initial: tuple = ()


def cases(cfg):
    if (any(cfg[k] is not False for k in ("training","action_release","diagnostic"))
            or cfg["trial"] != 0 or cfg["budget_ms"] != 50 or cfg["validation_per_task"] != 3):
        raise ValueError("development protocol only")
    ep = json.loads(checked(ROOT/"configs"/"endpoints.json", cfg["endpoints_sha256"]).read_bytes())
    params = json.loads(source(cfg,"branch","config.json").read_bytes())
    jobs, _, context = branch.inputs(params)
    parents = {job[1]["episode_id"]:job[1] for job in jobs}
    if cfg["peg_ids"] != ["peg_r2_v1_133","peg_r2_v1_134","peg_r2_v1_210"]:
        raise ValueError("unregistered peg set")
    for eid in cfg["peg_ids"]:
        def path(name):
            return source(cfg,"branch",eid+"/"+name)
        initial = (Snapshot.load(path("initial.npz")), json.loads(path("visible.json").read_bytes()),
                   np.load(path("trace.npy"))[:branch.START+1].copy(), branch.disturbance(params,parents[eid]["seed"],cfg["trial"]))
        yield Case("peg",eid,parents[eid],context,ep["peg"],initial)
    for task in ("surface","placement"):
        stage = task+"_review"
        meta = json.loads(source(cfg,stage,"config.json").read_bytes())
        ref = {"runs": {task:(meta["source"],meta["source_hash"])}}
        settings = json.loads(source(ref,task,"config.json").read_bytes())
        plan = json.loads(source(ref,task,"plan.json").read_bytes())
        model = json.loads(source(cfg,stage,"model.json").read_bytes())
        model.update(weights=np.array(model["weights"]),radius=np.array(model["radius"]))
        if settings["endpoints_sha256"] != cfg["endpoints_sha256"] or settings["dt_s"] != branch.DT:
            raise ValueError("endpoint or clock drift")
        if task == "surface":
            settings["path_band_m"] = ep[task]["path_band_m"]
            plan = plan["families"]
        families = sorted((f for f in plan if f["split_role"]=="validation"),key=lambda f:f["group_id"])
        for f in families[:cfg["validation_per_task"]]:
            yield Case(task,f["group_id"],f,(settings,model),ep[task])


class Peg:
    limit = 4

    def __init__(self, case):
        self.case = case
        initial, self.obs, self.prefix, forces = case.initial
        run = initial.restore()
        run.forces_n = forces.copy()
        self.snap = Snapshot.capture(run,case.group)
        self.step = branch.START
        self.traces = []
        self.failure = ""

    def view(self):
        return self.obs

    def advance(self, cmd):
        self.snap, trace, self.obs = branch.segment(self.snap,cmd,self.obs)
        self.traces.append(trace)
        self.step += branch.STEPS
        if branch.measure(trace,self.case.fixture,self.case.context)["violations"]:
            self.failure = "overload"

    def outcome(self):
        xyz, pen = self.prefix[:,1:4], self.prefix[:,7]
        if self.traces:
            trace = np.vstack([t[:-1] for t in self.traces]+[self.traces[-1][-1:]])
            xyz = np.vstack((xyz[:branch.START], trace[:,4:7]))
            pen = np.r_[pen[:branch.START], trace[:,3]]
        return endpoints.peg(xyz,pen,self.case.fixture,self.case.endpoint,branch.DT,
                             fork=branch.START,first=min(self.step,branch.START+branch.STEPS))

    def trace(self):
        return np.asarray(self.traces).reshape(-1,len(branch.COLUMNS))


class LoggedSurface(SurfaceRun):
    def __init__(self, cfg, fixture):
        super().__init__(cfg,fixture)
        self.references = []

    def sense(self, pos, vel, arc, normal, load):
        self.references.append(self.previous_cmd.copy())
        super().sense(pos,vel,arc,normal,load)


class Tool:
    def __init__(self, case):
        self.case = case
        self.surface = case.task=="surface"
        self.limit = 3 if self.surface else 5
        cls = LoggedSurface if self.surface else SlotRun
        self.run = cls(case.context[0], case.fixture)
        if self.surface:
            self.run.advance(80,MENU["nominal"])
        else:
            self.run.advance((0.,0.,0.),.02)

    @property
    def step(self):
        return self.run.step

    @property
    def failure(self):
        return self.run.failure

    def view(self):
        return self.run.view()

    def advance(self, cmd):
        if self.surface:
            self.run.advance(min(400,1001-self.step),cmd)
        else:
            self.run.advance(cmd)

    def outcome(self):
        if self.surface:
            result = endpoints.surface(self.run.points,self.case.endpoint,self.run.dt)
            result.pop("intervals_m")
            return result
        return endpoints.placement(self.run.points,self.case.endpoint,self.run.dt)

    def trace(self):
        return np.asarray(self.run.trace)


def metrics(env):
    # One row per timestamp. At a shared peg boundary the new segment owns the row.
    trace = env.trace()
    if isinstance(env, Peg):
        data = env.prefix
        if len(trace):
            parts = np.vstack([t[:-1] for t in env.traces]+[trace[-1:]])
            data = np.vstack((data[:-1],parts[:,[0,4,5,6,7,8,9,3,10,11,12,13,14,15]]))
        pos, ref, load = data[:,1:4],data[:,4:7].copy(),data[:,8:]
        if not len(trace):
            # No command was issued at the fork. Do not copy the old branch target.
            ref[-1] = ref[-2]
    elif env.surface:
        pos, ref, load = trace[:,1:4], np.array(env.run.references), trace[:,10:16]
    else:
        pos, ref, load = trace[:,1:4], trace[:,4:7], trace[:,7:13]
    log = progress_trace(env.case, pos, data[:,7] if isinstance(env,Peg) else env.run.points)
    if len(log)!=len(pos):
        raise ValueError("progress clock mismatch")
    return dict(progress=np.asarray(log),following_m=pos-ref,wrench=load)


def terminal(result, failure="", last=False):
    flags = list(dict.fromkeys(filter(None,(failure,result["failure"]))))
    success = result.get("constrained",False) or result["completed"]
    if success:
        flags.append("constrained" if result.get("constrained") else "completed")
    elif last and "timeout" not in flags:
        flags.append("timeout")
    return flags


def play(case, method, out, budget_ms=50):
    start = perf_counter_ns()
    env = Peg(case) if case.task=="peg" else Tool(case)
    eid = case.group+"_"+method
    key = dict(episode_id=eid,group_id=case.group,task=case.task,method=method,
               seed=case.fixture["seed"],split_role="development")
    history, decisions = [], []
    result = env.outcome()
    flags = terminal(result,env.failure)
    for i in range(env.limit):
        if flags:
            break
        cutoff = env.step
        t0 = perf_counter_ns()
        view = env.view()
        t1 = perf_counter_ns()
        menu = screen(case.task,method,view,case.context,i)
        t2 = perf_counter_ns()
        choice = menu.choose(view,case.context,method)
        t3 = perf_counter_ns()
        expired = (t3-t0)*1e-6 >= budget_ms
        history.append(view)
        if expired:
            flags = ["decision_timeout"]
        elif not choice:
            flags = ["invalid_observation" if menu.phase=="missing" else "empty"]
        else:
            env.advance(menu.commands[choice])
            result = env.outcome()
            flags = terminal(result,env.failure,i+1==env.limit)
        end = perf_counter_ns()
        decisions.append(dict(key,index=i,cutoff_step=cutoff,cutoff_s=cutoff*branch.DT,phase=menu.phase,
                              candidates=len(menu.commands)+len(menu.rejected),allowed=len(menu.commands),
                              allowed_json=json.dumps(sorted(menu.commands)),rejected_json=json.dumps(menu.rejected),
                              first_rejection=next(iter(menu.rejected.values()),""),choice=choice,
                              executed=choice if not expired else None,timeout=expired,
                              observation_ms=(t1-t0)*1e-6,screen_ms=(t2-t1)*1e-6,rank_ms=(t3-t2)*1e-6,
                              communication_ms=None,segment_ms=(end-t0)*1e-6,end_step=env.step,
                              current=result["current"],ph=result["ph"],exit_reason=flags[0] if flags else ""))
    elapsed = (perf_counter_ns()-start)*1e-6
    trace = env.trace()
    samples = metrics(env)
    np.testing.assert_allclose(samples["progress"][-1],[result["current"],result["ph"]],atol=1e-12,rtol=0)
    np.savez(out/(eid+"_steps.npz"),**samples)
    np.save(out/(eid+".npy"),trace)
    _write_json(out/(eid+".json"),history)
    return dict(key,decisions=len(decisions),exit_reason=flags[0],flags="|".join(flags),
                qualified=flags[0] in ("completed","constrained"),wall_ms=elapsed,
                trace=eid+".npy",steps=eid+"_steps.npz",views=eid+".json",**result),decisions


def reconcile(episodes, decisions):
    counts = Counter(r["episode_id"] for r in episodes)
    if any(n!=1 for n in counts.values()) or any(r["episode_id"] not in counts for r in decisions):
        raise ValueError("duplicate or orphan")
    for ep in episodes:
        part = [r for r in decisions if r["episode_id"]==ep["episode_id"]]
        if any(r["method"]!=ep["method"] or r["task"]!=ep["task"] or
               r["allowed"]!=len(json.loads(r["allowed_json"])) or
               (r["executed"] and (r["timeout"] or r["executed"] not in json.loads(r["allowed_json"])))
               for r in part):
            raise ValueError("decision mismatch")
        if ([r["index"] for r in part]!=list(range(ep["decisions"])) or
                any(r["exit_reason"] for r in part[:-1]) or
                (part and part[-1]["exit_reason"]!=ep["exit_reason"])):
            raise ValueError("decision accounting")


def audit_views(case, method, decisions, path):
    """Countercheck both screens on each saved prefix after its episode is locked."""
    views = json.loads(path.read_bytes())
    for row, view in zip(decisions, views, strict=True):
        pair = {m:screen(case.task,m,view,case.context,row["index"]) for m in ("B1","B2")}
        if not pair["B2"].commands.keys() <= pair["B1"].commands.keys():
            raise ValueError("geometry propagation enlarged allowed set")
        if sorted(pair[method].commands)!=json.loads(row["allowed_json"]):
            raise ValueError("screen replay mismatch")
        row["removed_by_geometry"] = json.dumps(sorted(pair["B1"].commands.keys()-pair["B2"].commands.keys()))


def paired(episodes, decisions, path):
    """Check only prefixes before the first different execution or exit."""
    for group in sorted({r["group_id"] for r in episodes}):
        pair = sorted((r for r in episodes if r["group_id"]==group),key=lambda r:r["method"])
        if [r["method"] for r in pair]!=["B1","B2"]:
            raise ValueError("incomplete pair")
        a,b = pair
        streams = [[r for r in decisions if r["episode_id"]==p["episode_id"]] for p in pair]
        views = [json.loads((path/p["views"]).read_bytes()) for p in pair]
        first = None
        shared = changes = 0
        for i,(left,right) in enumerate(zip(*streams)):
            if left["cutoff_step"]!=right["cutoff_step"] or views[0][i]!=views[1][i]:
                raise ValueError("different histories before divergence")
            shared += 1
            changes += left["allowed_json"]!=right["allowed_json"]
            if (left["executed"],left["exit_reason"])!=(right["executed"],right["exit_reason"]):
                first = i
                break
        if first is None:
            if len(streams[0])!=len(streams[1]) or a["exit_reason"]!=b["exit_reason"]:
                raise ValueError("unaccounted divergence")
            np.testing.assert_array_equal(np.load(path/a["trace"]),np.load(path/b["trace"]))
        yield dict(group_id=group,task=a["task"],shared_prefixes=shared,changed_sets=changes,
                   first_disagreement=first,b1_exit=a["exit_reason"],b2_exit=b["exit_reason"])


def run():
    with record_run("episode",CONFIG) as rec:
        episodes, decisions = [], []
        for case in cases(rec.parameters):
            for method in ("B1","B2"):
                ep, part = play(case,method,rec.path,rec.parameters["budget_ms"])
                audit_views(case,method,part,rec.path/ep["views"])
                episodes.append(ep)
                decisions.extend(part)
        reconcile(episodes,decisions)
        if len(episodes)!=18:
            raise ValueError("incomplete development set")
        pairs = list(paired(episodes,decisions,rec.path))
        save(rec.path/"pairs.csv",pairs)
        save(rec.path/"episodes.csv",episodes)
        save(rec.path/"decisions.csv",decisions)
        rec.summary.update(shared_prefixes=sum(r["shared_prefixes"] for r in pairs),
                           changed_sets=sum(r["changed_sets"] for r in pairs),
                           divergent_pairs=sum(r["first_disagreement"] is not None for r in pairs),
                           episodes=len(episodes),decisions=len(decisions),
                           exits=dict(Counter(r["exit_reason"] for r in episodes)),
                           training=False,action_release=False)
    return rec.path


if __name__=="__main__":
    print(run())
