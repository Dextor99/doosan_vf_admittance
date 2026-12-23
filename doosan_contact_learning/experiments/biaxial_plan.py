"""D1 static predictions. No integration."""
import numpy as np
from contact_sim.pitch import model_for
from tasks.biaxial_geometry import H,direction,normals,face_excess,least_shift
from .records import ROOT,record_run,_write_json
from .peg_dual import save

CONFIG = ROOT/"configs/biaxial_v53.json"
PROTOCOL = ROOT/"docs/reviews/20261223_V53_D_protocol.md"


def design():
    cases = []
    def add(kind,unit=(.8,-.6),radius=.36,angles=(1.2,1.6),budget=0.,gap=.45,mu=.3,variant="base"):
        for sign in (1,-1):
            cases.append(dict(group=len(cases),kind=kind,variant=variant,sign=sign,
                x_mm=sign*radius*unit[0],y_mm=sign*radius*unit[1],
                rx_deg=sign*angles[0],ry_deg=sign*angles[1],budget_mm=budget,gap_mm=gap,friction=mu))
    for kind,unit in dict(along=(.8,-.6),opposite=(-.8,.6),across=(.6,.8),world=(1,0)).items():
        for budget in (0.,.04,.08):
            add(kind,unit,budget=budget)
    add("wide",gap=.55)
    add("rough",mu=.7)
    add("large",radius=.6)
    add("free",radius=.6,budget=.6)
    for kind,angles in dict(zero=(0,0),pitch=(0,2),novel=(-1.5,1)).items():
        add(kind,(1,0),angles=angles)
    for v in ("fine","faces64","seam","fast"):
        add("sensitivity",variant=v)
    return cases


def settings(cfg,c):
    return dict(cfg,gap_m=c["gap_mm"]*.001,friction=c["friction"])


def predict(c,f,active,depth):
    xy = np.array([c["x_mm"],c["y_mm"]])
    a = np.radians([c["rx_deg"],c["ry_deg"]])*(1-int(active))
    q = np.r_[H*direction(a)+np.r_[xy*.001,f.plate_thickness_m/2-depth*.001],a]
    g = face_excess(q[None],f)[0]*1000
    A = normals(f)
    u = least_shift(A,-g)
    r = np.linalg.norm(xy)
    travel = min(c["budget_mm"],.1*np.ceil(max(0.,r-.25)/.1))
    excess = max(g-A@xy*travel/r)
    return dict(**c,method="active" if active else "lock",depth_mm=depth,
                minimum_mm=np.inf if u is None else np.linalg.norm(u),
                feasible=u is not None and np.linalg.norm(u)<=c["budget_mm"]+1e-10,
                travel_mm=travel,excess_um=1000*excess,contact=excess>0,sensitive=abs(excess)<=.055)


def run():
    with record_run("biaxial_plan",CONFIG) as rec:
        cases = design()
        _write_json(rec.path/"cases.json",cases)
        (rec.path/"protocol.md").write_bytes(PROTOCOL.read_bytes())
        rows = []
        for c in cases:
            f = model_for(settings(rec.parameters,c),c["variant"],False)[1]
            rows.extend(predict(c,f,a,d) for d in (5.,5.1) for a in (False,True))
        save(rec.path/"predictions.csv",rows)
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig,ax = plt.subplots(figsize=(10,4),layout="constrained")
        for method,marker in (("lock","o"),("active","x")):
            sub = [r for r in rows if r["method"]==method and r["depth_mm"]==5 and r["sign"]==1]
            ax.scatter(range(len(sub)),[r["minimum_mm"] for r in sub],label=method,marker=marker)
        ax.scatter(range(len(sub)),[r["budget_mm"] for r in sub],label="budget",marker="_",s=150)
        ax.set_xticks(range(len(sub)),[str(r["group"])+" "+(r["variant"] if r["kind"]=="sensitivity" else r["kind"]) for r in sub],rotation=60,ha="right")
        ax.set_ylabel("Tip shift (mm) at 5 mm depth")
        ax.legend()
        fig.savefig(rec.path/"minimum.png",dpi=160)
        plt.close(fig)
        rec.summary.update(groups=len(cases),predictions=len(rows))
    return rec.path


if __name__=="__main__":
    print(run())
