"""Derived summaries of the B development archives, never a formal comparison."""
from collections import Counter
import json
from pathlib import Path
from statistics import mean

import numpy as np

from .check_translation import LIGHT,check,read
from .translation_v53 import METHODS,ZERO,branch,Bounds,episode
from .records import ROOT,record_run
from .peg_dual import save

LARGE = ROOT/"outputs/translation_large/20261223T024444_298042Z_a5c67390b87b"
CONFIG = ROOT/"configs/translation_v53.json"
NAMES = ("轴向推进","视觉对中","XY 导纳","退回重对中")
COLORS = ("#354b68","#007f73","#965aa0","#cb5d25")


def report(batch,rows):
    labels = ["all"]+sorted({e["stratum"] for e in rows})
    if batch=="light":
        labels.insert(1,"eccentric")
    for label in labels:
        group = [e for e in rows if label=="all" or label==e["stratum"]
                 or (label=="eccentric" and e["stratum"]!="axis")]
        for method in METHODS:
            data = [e for e in group if e["method"]==method]
            # All starts, including early exits. Never count an early exit as time saved.
            result = dict(batch=batch,stratum=label,method=method,starts=len(data),
                          completed=sum(e["qualified"]=="True" for e in data),
                          exits=json.dumps(Counter(e["exit"] for e in data)),
                          recoveries=sum(int(e["recoveries"]) for e in data))
            for key in ("total_s","loaded_s","impulse_ns","resistance_max_n","lateral_max_n",
                        "ph","final_depth_m","final_hold_s","end_offset_m","preload_n"):
                values = [float(e[key]) for e in data]
                result["mean_"+key] = mean(values)
                result["max_"+key] = max(values)
            yield result


def pairs(batch,eps):
    for group in sorted({e["group"] for e in eps}):
        lookup = {e["method"]:e for e in eps if e["group"]==group}
        a = lookup["axial"]
        for m in METHODS[1:]:
            row = lookup[m]
            yield dict(batch=batch,group=group,stratum=row["stratum"],method=m,
                       axial_exit=a["exit"],method_exit=row["exit"],
                       both_completed=a["qualified"]==row["qualified"]=="True",
                       **{"delta_"+key:float(row[key])-float(a[key]) for key in
                          ("ph","total_s","loaded_s","impulse_ns","resistance_max_n","final_depth_m")})


def trajectory(root,group,method):
    data = np.load(root/(group+"_"+method+".npy")).reshape(-1,401,16)
    if not len(data):
        return None
    t = np.vstack([*data[:,:-1],data[-1,-1:]])
    return ((t[:,0]-branch.START)*branch.DT,t[:,2]*1000,np.linalg.norm(t[:,4:6],axis=1)*1000,
            np.linalg.norm(t[:,7:9],axis=1)*1000,(ZERO-t[:,9])*1000,-t[:,12]*1000)


def plot(folder,examples):
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt, font_manager
    font = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    if font.exists():
        font_manager.fontManager.addfont(font)
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=font).get_name()
    plt.rcParams.update({"axes.spines.top":False,"axes.spines.right":False,
                         "axes.spines.left":False,"axes.edgecolor":"#b3c0cc","axes.unicode_minus":False})
    for root,group,label in examples:
        fixture = next(f for f in json.loads((root/"plan.json").read_bytes()) if f["group_id"]==group)
        fig,axes = plt.subplots(3,4,figsize=(13,7),sharex=True,sharey="row",layout="constrained")
        for col,(m,color,title) in enumerate(zip(METHODS,COLORS,NAMES)):
            axes[0,col].set_title(title,color=color)
            for ax in axes[:,col]:
                ax.set_xlim(0,8)
                ax.grid(alpha=.18)
            series = trajectory(root,group,m)
            if series is None:
                axes[0,col].text(.5,.5,"初态退出",transform=axes[0,col].transAxes,ha="center")
                continue
            t,z,xy,ref_xy,ref_z,force = series
            for ax,actual,cmd,base in ((axes[0,col],z,ref_z,(ZERO-fixture["target"][2])*1000),
                                      (axes[1,col],xy,ref_xy,np.linalg.norm(fixture["target"][:2])*1000)):
                ax.axhline(base,ls=":",color="#647588",lw=1.5)
                ax.plot(t,cmd,ls="--",lw=1.4,color="#222f42")
                ax.plot(t,actual,lw=1.6,color=color)
            axes[2,col].plot(t,force,color=color,lw=.9)
            axes[2,col].set_xlabel("分叉后时间 / s")
        for axis,title in zip(axes[:,0],("插深 / mm","横向偏心 / mm","轴向阻力 / mN")):
            axis.set_ylabel(title)
        fig.suptitle(f"{group}   {label}    |    彩色实线为实际值，虚线为实发目标，点线为原路径",fontsize=14)
        fig.savefig(folder/(group+".png"),dpi=145,bbox_inches="tight")
        plt.close(fig)


def diagnose(root,eps,limits):
    fixtures = {f["group_id"]:f for f in json.loads((root/"plan.json").read_bytes())}
    for e in eps:
        f = fixtures[e["group"]]
        gap = f["bore_radius_m"]-f["peg_radius_m"]
        trace = np.load(root/(e["episode"]+".npy"))
        peak = Bounds(*(float(e[k]) for k in Bounds._fields))
        violated = [k for k,v in peak.margins(limits).items() if v<0]
        if bool(violated)!=("overload" in e["flags"]):
            raise ValueError("load exit mismatch")
        at = np.flatnonzero(-trace[:,12]>limits.resistance_max_n)
        yield dict(episode=e["episode"],method=e["method"],stratum=e["stratum"],exit=e["exit"],
                   friction=f["friction"],channels="|".join(violated),gap_mm=gap*1000,
                   first_resistance_s=trace[at[0],0]*branch.DT if len(at) else None,
                   peak_resistance_mn=1000*peak.resistance_max_n,
                   peak_bending_mnm=1000*peak.bending_max_nm,
                   start_ref_mm=1000*np.linalg.norm(f["target"][:2]),
                   end_ref_mm=1000*np.linalg.norm(trace[-1,7:9]) if len(trace) else None,
                   end_offset_mm=1000*float(e["end_offset_m"]),end_depth_mm=1000*float(e["final_depth_m"]))


def run():
    tables,comparisons = [],[]
    examples,details = [],[]
    case = next(episode.cases(json.loads(episode.CONFIG.read_bytes())))
    limits = Bounds(**case.context[-1].base["example_limits"])
    for batch,root in (("light",LIGHT),("large",LARGE)):
        eps = check(root,batch=="large")
        details.extend(diagnose(root,eps,limits))
        tables.extend(report(batch,eps))
        comparisons.extend(pairs(batch,eps))
        for stratum in sorted({e["stratum"] for e in eps}):
            if batch=="large" or stratum=="+X":
                group = min(e["group"] for e in eps if e["stratum"]==stratum)
                examples.append((root,group,stratum))
    with record_run("translation_report",CONFIG) as rec:
        save(rec.path/"strata.csv",tables)
        save(rec.path/"paired.csv",comparisons)
        save(rec.path/"loads.csv",details)
        plot(rec.path/"figures",examples)
        rec.summary.update(light=LIGHT.name,large=LARGE.name,formal=False,
                           training=False,action_release=False)
    return rec.path


if __name__=="__main__":
    print(run())
