"""Verify T32d physical traces without re-running the plant."""
import json
import os
import numpy as np

from .recheck import archive,rows
from .records import ROOT,record_run
from .peg_dual import save
from .identify import checked
from contact_sim.placement import outline,walls
from tasks.endpoints import placement,SlotPoint

CONFIG = ROOT/"configs"/"placement_audit.json"


def replay(trace,f,cfg,ep,dt):
    # Reconstruct support against the polygon directly in slot coordinates.
    poly = outline(cfg)
    n,_,bounds = walls(poly)
    yaw = -f["yaw_rad"]
    c,s = np.cos(yaw),np.sin(yaw)
    projected = poly@np.array([[c,s],[-s,c]])@n.T
    slack = bounds+f["clearance_m"]-projected.max(axis=0)
    excess = (trace[:,1:3]@n.T-slack).max(axis=1)
    np.testing.assert_allclose(excess,trace[:,14],atol=1e-12,rtol=0.)
    if not np.array_equal(trace[:,0],np.arange(len(trace))):
        raise ValueError("discontinuous clock")
    points = []
    for row,e in zip(trace,excess):
        valid = row[13]<=cfg["penetration_m"] and (row[3]<=0 or e<=cfg["penetration_m"])
        hit = np.linalg.norm(row[7:10])>cfg["max_force_n"] or np.linalg.norm(row[10:13])>cfg["max_moment_nm"]
        points.append(SlotPoint(tuple(row[1:4]),yaw,bool(valid),False,"overload" if hit else ""))
    return placement(points,ep,dt)


def plot(src,cfg,dest):
    os.environ.setdefault("MPLCONFIGDIR",str(ROOT/".tmp"/"matplotlib"))
    from matplotlib.figure import Figure
    from matplotlib import rc_context, font_manager
    font = next(f.name for f in font_manager.fontManager.ttflist if f.name.startswith("Noto Sans CJK"))
    with rc_context({"font.family":font,"axes.unicode_minus":False,
                     "axes.spines.top":False,"axes.spines.right":False}):
        fig = Figure(figsize=(10,3.7),layout="constrained")
        ax,b = fig.subplots(1,2,gridspec_kw={"width_ratios":[1,1.6]})
        poly = outline(cfg)*1000
        n,_,bounds = walls(poly)
        slot = np.array([np.linalg.solve(n[[i-1,i]],bounds[[i-1,i]]+.15) for i in range(len(n))])
        ax.fill(*slot.T,color="#9bd7d1",edgecolor="#126c65",label="槽口")
        ax.fill(*poly.T,color="#f8fcfc",edgecolor="#23567d",label="正确方向")
        ax.plot(*np.vstack((-poly,-poly[0])).T,"--",color="#b55722",label="反向")
        ax.set(aspect="equal",xlabel="X (mm)",ylabel="Y (mm)",title="俯视图  ·  单边余量 0.15 mm")
        ax.legend(fontsize=8,loc="lower right")
        for k,label,color,style in (("aligned","保持合格","#006b68","-"),("short_hold","仅保持 7 ms","#c37819","--"),
                                    ("bridged","架住","#ab3644","-"),("reversed","反向","#44327a",":")):
            t = np.load(src/(k+".npy"))
            b.plot(t[:,0]*cfg["dt_s"]*1000,t[:,3]*1000,style,color=color,label=label)
            b.scatter(t[-1,0]*cfg["dt_s"]*1000,t[-1,3]*1000,s=18,color=color)
        b.axhline(1,color="#8696a0",lw=.9,ls="--")
        b.axhspan(2.9,3.1,color="#d3eeeb",zorder=0)
        b.set(xlabel="时间 (ms)",ylabel="实测入槽深度 (mm)",title="始终夹持  ·  反向与架住的轨迹重合")
        b.legend(fontsize=9,loc="lower right")
        fig.savefig(dest/"placement.png",dpi=160)


def run():
    with record_run("placement_audit",CONFIG) as rec:
        settings = rec.parameters
        src = ROOT/"outputs"/"placement_review"/settings["source"]
        review = archive(src,settings["source_hash"],"placement_review")["parameters"]
        raw = ROOT/"outputs"/"placement"/review["source"]
        cfg = archive(raw,review["source_hash"],"placement")["parameters"]
        ep = json.loads(checked(ROOT/"configs"/"endpoints.json",cfg["endpoints_sha256"]).read_bytes())["placement"]
        plan = {f["group_id"]:f for f in json.loads((raw/"plan.json").read_bytes()) if f["split_role"]=="validation"}
        checks = rows(src/"screen.csv")
        expected = {(r["group_id"],r["action"]) for r in checks if r["allowed"]=="True"}
        verified = []
        for name in ("outcomes","episodes"):
            for r in rows(src/(name+".csv")):
                group = r["group_id"]
                if name=="outcomes":
                    expected.remove((group,r["first"]))
                key = "episode_"+r["method"] if name=="episodes" else r["first"]
                dt = cfg["dt_s"]/2 if key=="episode_B0_half_dt" else cfg["dt_s"]
                t = np.load(src/group/(key+".npy"))
                result = replay(t,plan[group],cfg,ep,dt)
                for k in ("constrained","completed","phase","failure"):
                    if str(result[k])!=r[k]:
                        raise ValueError("terminal status mismatch")
                for k in ("current","ph","final_depth_m","final_hold_s","final_position_error_m"):
                    if abs(float(r[k])-result[k])>1e-12:
                        raise ValueError("measurement mismatch")
                verified.append(dict(group_id=group,kind=name,trace=key,**result))
        if expected or len(plan)!=12:
            raise ValueError("missing admissible branch")
        save(rec.path/"endpoints.csv",verified)
        plot(src,cfg,rec.path/"figures")
        rec.summary.update(verified=len(verified),constrained=sum(r["constrained"] for r in verified),
                           completed=sum(r["completed"] for r in verified),action_release=False,training=False)
    return rec.path


if __name__=="__main__":
    print(run())
