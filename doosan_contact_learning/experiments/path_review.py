"""D2/E audit. Reconstruct latency, physical progress and executed paths."""
from collections import defaultdict
import json
import numpy as np
from contact_sim.fixture import ChamferBore
from tasks.biaxial_geometry import H,R,direction
from policy.path_v53 import choose,recover
from .path_v53 import CFG,design,initial,pose
from .records import ROOT,record_run
from .check_v53 import read,verify
from .identify import checked
from .peg_dual import save

PATH = ROOT/"outputs/path_v53/20261223T032943_779685Z_459951028240"
REFRESH = ROOT/"outputs/refresh_v53/20261223T033036_960861Z_b05b2325b72b"


def audit():
    checked(PATH/"manifest.json","9d21c90f50d15e4a42380faa0e2b61254142f982147f78dd297c41beb56fd7a8")
    checked(REFRESH/"manifest.json","bde5c8a31ab0cf4a6d65139ce44105bf5d64072892a7582c831ab827ee9e1a8c")
    verify(PATH,"path_v53")
    verify(REFRESH,"refresh_v53")
    cfg = json.loads((PATH/"config.json").read_bytes())
    events = {e["id"]:e for e in read(PATH/"events_branch.csv")}
    episodes = {e["id"]:e for e in read(PATH/"episodes.csv")}
    rows = []
    for exp,mode,c,methods in design():
        xy,true,obs,a = initial(c,mode)
        f = ChamferBore(bore_radius_m=.005+c["gap"]*.001,rotation_rad=np.pi/32 if c["variant"]=="seam" else 0.)
        prior = {}
        for method in methods:
            name = f'{exp}_{mode}_{c["case"]:02}_{method}'
            ep = episodes.pop(name)
            with np.load(PATH/(name+".npz")) as data:
                tr = data["trace"]
                phases = data["phase"]
            if len(tr)!=80*len(phases)+1 or not np.isfinite(tr).all():
                raise ValueError(name)
            if prior:
                np.testing.assert_array_equal(tr[0,:10],next(iter(prior.values()))[0,:10])
            q = tr[:,:5]
            n = direction(q[:,3:])
            tip = q[:,:3]-H*n
            depth = .005-tip[:,2]
            reach = np.flatnonzero(depth>=.005)
            seat = depth-.001-R*np.linalg.norm(n[:,:2],axis=1)
            if ep["qualified"]=="True" and (len(reach)==0 or min(depth[reach[0]:])<.005 or min(seat[-401:])<.0039):
                raise ValueError("functional endpoint")
            ctrl = tr[:,10:15]
            cmd = ctrl[:,:3]-H*direction(ctrl[:,3:])
            realized = np.linalg.norm(np.diff(cmd[:,:2],axis=0),axis=1).sum()
            nominal = ctrl-(pose(np.r_[xy,.00545,true])-pose(np.r_[obs,.00545,a]))
            target = nominal[:,:2]-H*direction(nominal[:,3:])[:,:2]
            path = np.linalg.norm(np.diff(target,axis=0),axis=1).sum()
            over = None if c["budget"] is None else max(0.,realized*1e6-c["budget"])
            if exp!="C" and c["budget"] is not None and path>c["budget"]*1e-6+1e-12:
                raise ValueError("command budget")
            force = tr[:-1,15:18]
            contact = np.flatnonzero(np.linalg.norm(force,axis=1)>0)
            onset = contact[0] if len(contact) else len(force)
            if np.any(tr[:onset,18:21]):
                raise ValueError("pre-contact moment")
            impulse = np.linalg.norm(force[onset:,:2],axis=1).sum()*.00025
            np.testing.assert_allclose(impulse,float(ep["lateral_ns"]),rtol=1e-12)
            if len(contact):
                np.testing.assert_allclose(depth[onset],float(ep["first_m"]))
            if bool(len(contact))!=bool(ep["first_m"]):
                raise ValueError("touch mismatch")
            extra = {}
            if exp=="C":
                e = events[name]
                k = round(float(e["decision_s"])*4000)
                p = round(float(e["available_sample_s"])*4000)
                if p!=k-160 or p<onset or np.linalg.norm(force[p])<.003:
                    raise ValueError("noncausal or missing force")
                for other in prior.values():
                    np.testing.assert_array_equal(other[:k],tr[:k])
                if method=="moment":
                    M = tr[p,18:21]
                    real = recover(tip[p,:2],q[p,3:],depth[p],f,force[p],M)
                    if real[0]!=e["action"]:
                        raise ValueError("moment decision mismatch")
                    # Resolution stress only. Mx is unverified, so test My and Mz separately.
                    rounded = M.copy()
                    rounded[1:] = np.round(rounded[1:],3)
                    quant = recover(tip[p,:2],q[p,3:],depth[p],f,force[p],rounded)
                    extra.update(same_trace=np.array_equal(prior["force"],tr),quantized_action=quant[0],
                                 residual_uNm=real[1]*1e6,quantized_residual_uNm=quant[1]*1e6)
            prior[method] = tr
            before = slice(0,onset+1)
            xy_err = np.linalg.norm(tip[before,:2]-cmd[before,:2],axis=1)
            err = float(ep["first_m"])-float(ep["predicted_first_m"]) if ep["first_m"] and ep["predicted_first_m"] else None
            rows.append(dict(id=name,exp=exp,mode=mode,method=method,case=c["case"],command_mm=path*1000,effective_over_um=over,
                             before_xy_um=max(xy_err)*1e6,first_error_um=None if err is None else err*1e6,
                             contact=bool(len(contact)),forecast=bool(ep["predicted_first_m"]),
                             authorized_clear=ep["clear"]=="True",pass_endpoint=ep["qualified"]=="True",
                             margin_um=float(ep["min_margin_m"])*1e6,force_error_mN=1000*(float(ep["force"])-float(ep["lateral_max_n"])),
                             impulse_mNs=impulse*1000,time_s=float(ep["time_s"]),axial_mN=float(ep["resistance_max_n"])*1000,
                             **extra))
    if episodes or len(rows)!=228:
        raise ValueError("incomplete")
    return rows


def figure(folder,cfg):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    f = ChamferBore(bore_radius_m=.00545)
    fig,axes = plt.subplots(1,2,figsize=(10,4),layout="constrained",sharey=True)
    grid = []
    for ax,method in zip(axes,("select","robust")):
        results = []
        for u in range(0,121,5):
            row = []
            for r in range(260,561,5):
                p,_ = choose(np.array([.8,-.6])*r*1e-6,np.radians([1.2,1.6]),u*1e-6,f,cfg,method)
                row.append(int(p["frac"]*2) if p["clear"] else 3)
                grid.append(dict(method=method,r_um=r,u_um=u,frac=p["frac"],clear=p["clear"],need_um=p["need"]*1e6))
            results.append(row)
        img = ax.imshow(results,origin="lower",extent=(257.5,562.5,-2.5,122.5),aspect="auto",
                        interpolation="nearest",cmap=ListedColormap(["#007d79","#82cfc4","#efab47","#78354b"]),vmin=-.5,vmax=3.5)
        ax.set(title=method,xlabel="Tip offset (µm)")
    axes[0].set_ylabel("Tip command budget (µm)")
    fig.colorbar(img,ax=axes,ticks=range(4)).ax.set_yticklabels(["Keep","Half","Full","Unconfirmed"])
    fig.savefig(folder/"region.png",dpi=160)
    save(folder/"region.csv",grid)


def run():
    with record_run("path_review",CFG) as rec:
        rows = audit()
        save(rec.path/"audit.csv",rows)
        groups = defaultdict(list)
        for e in rows:
            groups[(e["exp"],e["mode"],e["method"])].append(e)
        table = []
        for (exp,mode,method),sub in groups.items():
            table.append(dict(exp=exp,mode=mode,method=method,n=len(sub),
                    passed=sum(r["pass_endpoint"] for r in sub),contact=sum(r["contact"] for r in sub),
                    false_clear=sum(r["contact"] and r["authorized_clear"] for r in sub),
                    **{key:np.mean([e[key] for e in sub]) for key in ("impulse_mNs","time_s","axial_mN")}))
        save(rec.path/"summary.csv",table)
        figure(rec.path,rec.parameters)
        rec.summary.update(starts=len(rows),no_branch_difference=sum(e.get("same_trace",False) for e in rows),
                           quantized_unload=sum(e.get("quantized_action")=="unload" for e in rows))
        print(rec.summary)
    print(rec.path)


if __name__=="__main__":
    run()
