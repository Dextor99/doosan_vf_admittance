"""A6 publication and consistency checks. The controller never imports this module."""
from collections import Counter
from hashlib import sha256
import json
import platform

import mujoco
import numpy as np
import scipy
from scipy.stats import binomtest

from .a2_geometry import FIXTURES, endpoints
from .a4_evidence import group, write_csv
from .a4_protocol import ENDPOINTS
from .a5_evidence import convert
from .a5_protocol import read
from .a6_gsp import ALL, BLIND, CERTIFIED, EXIT, F1, F2, GSP, LIMIT, M1, M4, NO, PRIOR
from .a6_protocol import LOCAL, OUT, VISION_SEED, jobs, key, specs
from .a6_set_carving import DROP, INCL
from .analyze_a2 import fourfold
from .analyze_a4 import describe
from .a3_archives import records


def load(filename):
    return [{k:convert(v) for k,v in r.items()} for r in records(OUT/filename)]


def assemble():
    from .a6_diagnostics import check_geometry
    rows,trace = [],[]
    for j in jobs():
        raw = read(LOCAL/(key(j)+".json"))
        check_geometry(j,raw["summary"],{m:s for (m,),s in group(raw["trace"],"method").items()})
        for r in raw["summary"]:
            for k in ENDPOINTS:
                r["strict_"+k] = bool(r["issued"] and r[k])
                r["fallback_only_"+k] = r[k] if r["fallback"] else None
            rows.append(r)
        trace.extend(raw["trace"])
    OUT.mkdir(exist_ok=True,parents=True)
    write_csv(OUT/"summary.csv",rows)
    write_csv(OUT/"probe_trace.csv",trace)


def audit_case(j,cell,steps):
    mode,index,_ = j
    f = FIXTURES[index]
    if len(cell)!=7 or set(group(cell,"method"))!={(m,) for m in ALL}:
        raise ValueError("method mismatch")
    if len(group(cell,"prefix","camera_x","camera_y","camera_yaw","radius","angle","bevel"))!=1:
        raise ValueError("shared observation")
    if (cell[0]["bevel"],cell[0]["radius"],cell[0]["angle"])!=specs(mode,f):
        raise ValueError("condition mismatch")
    commands = {}
    prefixes = {}
    prior = next(r for r in cell if r["method"]==PRIOR)
    for r in cell:
        m,dec = r["method"],r["decision"]
        s = steps[r["case"],m]
        if (r["fixture"]!=f.key or r["mode"]!=mode or r["time_ms"]!=r["steps"]*.5 or
                r["c_out_mm"]!=f.outer or r["c_in_mm"] is not None or
                r["cap"]!=(min(.5,.5*r["bevel"]) if m in (F2,NO) else 0.) or
                r["issued"]!=(dec not in (EXIT,"probe_stop")) or r["fallback"]!=(dec==EXIT)
                or r["certified"]!=(dec in CERTIFIED)):
            raise ValueError("budget or gate")
        if (r["peak_force_N"]>12. or r["peak_moment_Nm"]>.5)!=(r["stop"]=="load"):
            raise ValueError("load stop")
        if ([p["k"] for p in s]!=list(range(len(s))) or len(s)!=r["probes_used"]+1
                or len(s)>LIMIT+1 or dec!=s[-1]["status"] or
                any(p["status"]!="probe" for p in s[:-1])):
            raise ValueError("decision order")
        if ((m in (M1,PRIOR) and len(s)!=1) or (m==M4 and len(s)!=2)
                or (m==BLIND and len(s)<2)):
            raise ValueError("control probe count")
        if m in GSP:
            if (dec not in (*CERTIFIED,EXIT,"probe_stop") or (dec=="phase_II")!=(len(s)==1)
                    or r["truth_retained_all_steps"]!=all(p["truth_retained"] for p in s)
                    or dec==EXIT and len(s)<=LIMIT and s[-1]["parts"]>0
                    or dec in ("phase_II","phase_IV") and s[-1]["margin_mm"] < -1e-8):
                raise ValueError("certification or coverage")
        if abs(r["phi"])>10 or np.hypot(r["ux"],r["uy"])>8.000001:
            raise ValueError("final action")
        path = []
        last = 1.
        for p in s:
            if (p["fixture"]!=r["fixture"] or p["mode"]!=r["mode"]
                    or (p["status"]!="probe_stop" and p["decision_ms"]<=0)):
                raise ValueError("timing")
            if m in GSP:
                if not 0<=p["area_ratio"]<=last+1e-7:
                    raise ValueError("increasing set")
                last = p["area_ratio"]
            if not p["k"]:
                continue
            if p["k"]==1 and m in (*GSP,BLIND):
                np.testing.assert_allclose([p["ux"],p["uy"]],[prior["ux"],prior["uy"]],atol=1e-7)
            if np.hypot(p["ux"],p["uy"])>8.000001 or abs(p["phi"])>10:
                raise ValueError("probe stroke")
            path.append((p["ux"],p["uy"],p["phi"]))
            token = tuple(path)
            observed = tuple(p[k] for k in ("sample","fork","z_mm","fx","fy","fz","mx","my","mz"))
            if prefixes.setdefault(token,observed)!=observed:
                raise ValueError("unequal repeated prefix")
            if p["status"]=="probe_stop":
                if p["count"] or not r["stop"]:
                    raise ValueError("missing trigger")
                continue
            d = p["depth_mm"]
            kind = "entered" if d>r["bevel"]+INCL else "top" if d<=DROP else "bevel"
            if (p["fork"]-p["sample"]!=2 or p["fork"]>r["steps"] or d!=20.-p["z_mm"]
                    or p["kind"]!=kind or p["count"] not in (1,30)
                    or (p["status"]=="entered")!=(kind=="entered")
                    or p["probe_peak_N"]>r["peak_force_N"]+1e-8):
                raise ValueError("probe window")
        if dec in ("entered","blind_bevel") and path[-1]!=(r["ux"],r["uy"],r["phi"]):
            raise ValueError("in-place transition moved")
        token = (tuple(path),r["ux"],r["uy"],r["phi"],dec in ("entered","blind_bevel"))
        if commands.setdefault(token,r["trajectory"])!=r["trajectory"]:
            raise ValueError("identical branches diverged")
        for k,value in endpoints(r).items():
            if (r[k]!=value or r["strict_"+k]!=(value and r["issued"])
                    or r["fallback_only_"+k]!=(value if r["fallback"] else None)):
                raise ValueError("endpoint mismatch")


def audit(rows,trace):
    cells,steps = group(rows,"case"),group(trace,"case","method")
    if len(rows)!=1792 or len(cells)!=256 or len(steps)!=len(rows):
        raise ValueError("incomplete matrix")
    for j in jobs():
        audit_case(j,cells[key(j),],steps)


def scores(s,pre=""):
    return [sum(r[pre+k] for r in s) for k in ENDPOINTS]


def stats(s):
    issued = [r for r in s if r["issued"]]
    cert = [r for r in s if r["certified"]]
    exits = [r for r in s if r["fallback"]]
    def errors(block):
        return [(len(block)-n)/len(block) for n in scores(block)] if block else None
    return dict(n=len(s),strict=scores(issued),with_fallback=scores(s),fallback_only=scores(exits),
                issued=len(issued),certified=len(cert),certification_rate=len(cert)/len(s),
                certified_success=scores(cert),conditional_error_rate=errors(issued),
                certified_error_rate=errors(cert),abstained=len(exits),
                load=sum(r["stop"]=="load" for r in s),
                fallback_load=sum(r["stop"]=="load" for r in exits),
                decisions=dict(Counter(r["decision"] for r in s)),
                reasons=dict(Counter(r["reason"] for r in s)),
                probes_mean=np.mean([r["probes_used"] for r in s]),
                probes_used=describe([r["probes_used"] for r in s]),
                probe_histogram=[sum(r["probes_used"]==k for r in s) for k in range(5)],
                assembly_ms=describe([r["time_ms"] for r in s]),
                peak_force_N=describe([r["peak_force_N"] for r in s]),
                peak_moment_Nm=describe([r["peak_moment_Nm"] for r in s]),
                truth_retained_all_steps=sum(r["truth_retained_all_steps"] for r in s)
                if s[0]["method"] in GSP else None)


def pairs(rows):
    result = []
    for (mode,),s in group(rows,"mode").items():
        methods = group(s,"method")
        for right in (F1,F2):
            for left in (M1,PRIOR,M4,BLIND,NO):
                ref = {r["case"]: r for r in methods[left,]}
                block = methods[right,]
                delta = np.mean([r["probes_used"]-ref[r["case"]]["probes_used"] for r in block])
                for policy,pre in (("strict","strict_"),("with_fallback","")):
                    for k in ENDPOINTS:
                        a = [ref[r["case"]][pre+k] for r in block]
                        b = [r[pre+k] for r in block]
                        counts = fourfold(a,b)
                        discordant = counts["right_only"]+counts["left_only"]
                        p = binomtest(counts["right_only"],discordant).pvalue if discordant else 1.
                        result.append(dict(mode=mode,left=left,right=right,policy=policy,endpoint=k,
                                           **counts,net_rate=(sum(b)-sum(a))/len(a),probe_delta=delta,
                                           mcnemar_exact_p=p))
    return result


def progression(s):
    blocks = list(group(s,"case").values())
    out = []
    for k in range(LIMIT+1):
        at_risk = [t[k] for t in blocks if len(t)>k]
        current = [t[min(k,len(t)-1)] for t in blocks]
        out.append(dict(k=k,n=len(blocks),observed=len(at_risk),
                        retained=sum(t["truth_retained"] for t in at_risk),
                        area_mean=np.mean([t["area_ratio"] for t in current]),
                        certified=sum(t["status"] in CERTIFIED for t in current)))
    return out


def strata(rows,trace,keys):
    groups = group(trace,*keys)
    data = {}
    for k,s in group(rows,*keys).items():
        cell = stats(s)
        steps = groups[k]
        cell["step_ms"] = describe([r["decision_ms"] for r in steps if r["decision_ms"]>0])
        if k[-1] in GSP:
            cell["progress"] = progression(steps)
        data["/".join(k)] = cell
    return data


def metrics(rows,trace):
    return dict(versions=dict(python=platform.python_version(),mujoco=mujoco.__version__,
                              numpy=np.__version__,scipy=scipy.__version__),
                seed=VISION_SEED,endpoint_order=ENDPOINTS,n=len(rows),probe_records=len(trace)-len(rows),
                distinct_trajectories=len(group(rows,"trajectory")),
                conditions=strata(rows,trace,["mode","method"]),
                fixtures=strata(rows,trace,["mode","fixture","method"]))


def timing(trace):
    def times(s):
        return describe([p["decision_ms"] for p in s if p["decision_ms"]>0])
    return dict(unit="ms",clock="perf_counter_ns",schedule="online, concurrent rollouts",
                includes="initialization or update, LP, action choice; excludes simulation and diagnostics",
                methods={m:times(s) for (m,),s in group(trace,"method").items()},
                steps={"/".join((c,m,str(int(k)))):times(s)
                       for (c,m,k),s in group(trace,"mode","method","k").items()})


def analyze():
    rows,trace = load("summary.csv"),load("probe_trace.csv")
    audit(rows,trace)
    write_csv(OUT/"pairs.csv",pairs(rows))
    data = metrics(rows,trace)
    data["sha256"] = {p.name:sha256(p.read_bytes()).hexdigest() for p in sorted(OUT.glob("*.csv"))}
    for file,obj in (("metrics.json",data),("timing.json",timing(trace))):
        (OUT/file).write_text(json.dumps(obj,indent=2,allow_nan=False)+"\n")
    from .a6_figures import draw
    draw(data)
    print("Checked all paired cases, probes, gates, scores and timing",len(rows),len(trace))


if __name__=="__main__":
    assemble()
    analyze()
