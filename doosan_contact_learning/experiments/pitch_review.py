"""Independent C1 audit and prescribed-translation replay with a rigid grasp."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from math import radians
from pathlib import Path
from xml.etree import ElementTree as ET
import json

import mujoco as mj
import numpy as np

from contact_sim.pitch import model_for
from contact_sim.wrench import peg_loads
from tasks.pitch_geometry import H, axis, measure, score, required_gap
from .check_v53 import read, verify
from .pitch_v53 import ROOT, design, CONFIG, commands
from .peg_dual import save
from .records import record_run
from .identify import checked

SOURCE = ROOT/"outputs/pitch_v53/20261223T025327_909334Z_7bc6b2a748f6"


def rigid(cfg,variant,angle,raw,ep):
    """Impose the same initial grasp angle as a geometric rotation. No pitch DOF."""
    _,fixture,xml = model_for(cfg,variant,hinge=False)
    root = ET.fromstring(xml)
    root.find(".//geom[@name='peg']").set("euler",f"0 {angle} 0")
    m = mj.MjModel.from_xml_string(ET.tostring(root,encoding="unicode"))
    d = mj.MjData(m)
    d.qpos[:] = raw[0,:3]
    q = np.empty((len(raw),4))
    q[:,3] = angle
    pen = np.zeros(len(q))
    peak = np.zeros(3)
    contacts = 0
    for i,r in enumerate(raw):
        q[i,:3] = d.qpos
        d.ctrl[:] = r[8:11]
        if i==len(raw)-1:
            mj.mj_forward(m,d)
        else:
            mj.mj_step(m,d)
        if d.ncon:
            _,_,_,w,_ = peg_loads(m,d)
            contacts += int(np.linalg.norm(w.force)>0 and i<len(raw)-1)
            pen[i] = max(0.,-min(c.dist for c in d.contact))
            peak = np.maximum(peak,[w.force[2],np.linalg.norm(w.force[:2]),np.linalg.norm(w.moment[:2])])
    if d.warning.number.any():
        raise ValueError("rigid dynamics")
    depth,valid,_ = measure(q,pen,fixture,ep)
    result = score(depth,valid,m.opt.timestep,ep)
    if angle==0:
        np.testing.assert_allclose(q,raw[:,:4],rtol=0,atol=1e-12)
    return dict(rigid_contact_s=contacts*m.opt.timestep,rigid_resistance_n=peak[0],
                rigid_lateral_n=peak[1],rigid_bending_nm=peak[2],rigid_geometry=result["terminal"],
                rigid_hold_s=result["hold_s"],rigid_depth_m=result["final_depth_m"])


def check_group(args):
    source,cfg,ep,idx,kind,x,deg,variant,records,decisions = args
    model,fixture,xml = model_for(cfg,variant)
    if xml!=(source/(variant+".xml")).read_text():
        raise ValueError("model drift")
    angle = radians(deg)
    dt = model.opt.timestep
    stride,lag = round(.1/dt),round(.04/dt)
    traces = {}
    row = dict(group=idx,kind=kind,x_mm=x,deg=deg,variant=variant)
    for active in (False,True):
        name = "active" if active else "lock"
        eid = f"c{idx:02d}_{name}"
        e = records[eid]
        ds = decisions[eid]
        with np.load(source/(eid+".npz")) as data:
            raw = traces[name] = data["trace"]
            depth,valid,gap = measure(raw[:,:4],raw[:,18],fixture,ep)
            np.testing.assert_array_equal(gap,data["gap"])
        result = score(depth,valid,dt,ep)
        if result["terminal"]!=e["terminal"] or len(raw)!=sum(r["executed"]=="True" for r in ds)*stride+1:
            raise ValueError("inconsistent outcome")
        for key in ("final_depth_m","hold_s","best_m"):
            np.testing.assert_allclose(result[key],float(e[key]),rtol=0,atol=1e-12)
        ref = np.array([x*.001,0.,.00545,angle])
        insert = False
        for i,r in enumerate(ds):
            state = raw[max(0,i*stride-lag)]
            observed = state[:3]-H*axis(state[3])
            ctrl,ref,insert,phase = commands(ref,observed,angle,active,kind,i,insert)
            if int(r["index"])!=i or r["phase"]!=phase:
                raise ValueError("misaligned decision")
            if r["executed"]=="True":
                if float(r["compute_ms"])>=cfg["budget_ms"]:
                    raise ValueError("late execution")
                np.testing.assert_allclose(raw[i*stride:(i+1)*stride,8:12],
                                           np.repeat(ctrl,stride//5,axis=0),atol=1e-14,rtol=0)
        row.update({name+"_"+k:float(e[k]) for k in ("contact_s","time_s","final_depth_m",
                    "resistance_max_n","lateral_max_n","bending_max_nm","tracking_deg")})
        row[name+"_exit"] = e["exit"]
    np.testing.assert_array_equal(traces["lock"][0,:8],traces["active"][0,:8])
    if deg==0:
        np.testing.assert_array_equal(traces["lock"],traces["active"])
    if kind=="limited":
        # e0 is the lower end at the nominal 5 mm goal; traverse upwards to the neck.
        row["ideal_gap_mm"] = 1000*required_gap(x*.001,angle,.004,0.)
    row.update(rigid(cfg,variant,angle,traces["lock"],ep))
    return row


def plot(source,out):
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt,font_manager
    font = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    if font.exists():
        font_manager.fontManager.addfont(font)
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=font).get_name()
    plt.rcParams.update({"axes.spines.top":False,"axes.spines.right":False,"axes.unicode_minus":False})
    fig,axes = plt.subplots(3,2,figsize=(10,7),layout="constrained",sharex=True,sharey="row")
    for col,(idx,label) in enumerate([(8,"允许视觉对中   +0.60 mm"),(12,"限制横移   +0.36 mm")]):
        for method,color,title in [("lock","#a44b22","保持初角"),("active","#007d76","主动回正")]:
            raw = np.load(source/f"c{idx:02d}_{method}.npz")["trace"]
            t = np.arange(len(raw))*.00025
            axes[0,col].plot(t,np.degrees(raw[:,3]),color=color,label=title)
            axes[1,col].plot(t,(.005-raw[:,2]+H*np.cos(raw[:,3]))*1000,color=color)
            axes[2,col].plot(t,np.linalg.norm(raw[:,12:14],axis=1)*1000,color=color)
        axes[0,col].set_title(label)
        axes[2,col].set_xlabel("时间 / s")
        for ax in axes[:,col]:
            ax.grid(alpha=.18)
    for ax,label in zip(axes[:,0],("实际倾角 / °","端面中心插深 / mm","横向接触力 / mN")):
        ax.set_ylabel(label)
    axes[0,0].legend(loc="center right")
    fig.suptitle("世界 Y 轴初始倾角 +2°   |   同一列内比较两种控制，跨列初态不同")
    fig.savefig(out/"pitch.png",dpi=150,bbox_inches="tight")
    plt.close(fig)


def mirrors(eps):
    for e in eps:
        if float(e["x_mm"])<0 or (float(e["x_mm"])==0 and float(e["angle_deg"])<=0):
            continue
        paired, = [r for r in eps if r["kind"]==e["kind"] and r["method"]==e["method"]
                   and r["variant"]==e["variant"] and float(e["x_mm"])==-float(r["x_mm"])
                   and float(e["angle_deg"])==-float(r["angle_deg"])]
        row = dict(left=e["episode"],right=paired["episode"],same_exit=e["exit"]==paired["exit"])
        for key in ("end_deg","final_depth_m","time_s","resistance_max_n","lateral_max_n",
                    "bending_max_nm","contact_s"):
            sign = -1 if key=="end_deg" else 1
            row[key] = abs(float(e[key])-sign*float(paired[key]))
        yield row


def run(source):
    verify(source,"pitch_v53")
    cfg = json.loads((source/"config.json").read_bytes())
    if cfg!=json.loads(CONFIG.read_bytes()):
        raise ValueError("C1 configuration changed")
    ep = json.loads(checked(ROOT/"configs/endpoints.json",cfg["endpoint_sha256"]).read_bytes())["peg"]
    plan = list(design())
    eps = read(source/"episodes.csv")
    records = {r["episode"]:r for r in eps}
    if len(records)!=58 or len(records)!=len(eps):
        raise ValueError("incomplete C1")
    ds = {key:[] for key in records}
    for r in read(source/"decisions.csv"):
        ds[r["episode"]].append(r)
    with record_run("pitch_review",CONFIG) as out:
        with ProcessPoolExecutor(max_workers=4) as pool:
            rows = list(pool.map(check_group,[(source,cfg,ep,i,*job,records,ds)
                                              for i,job in enumerate(plan)]))
        save(out.path/"pairs.csv",rows)
        save(out.path/"mirror.csv",list(mirrors(eps)))
        plot(source,out.path/"figures")
        out.summary.update(source=source.name,conditions=len(rows),replays=sum(int(e["replays"]) for e in eps),
                           formal=False,training=False,action_release=False)
    return out.path


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--source",type=Path,default=SOURCE)
    print(run(parser.parse_args().source))
