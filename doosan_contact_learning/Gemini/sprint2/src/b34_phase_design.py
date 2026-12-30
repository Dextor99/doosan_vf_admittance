"""Offline B3.4. No devices, no simulation, no changes to imported S1 modules."""
import csv
import hashlib
import json
import sys
from functools import lru_cache
from pathlib import Path
from types import FunctionType

import numpy as np

ROOT=Path(__file__).resolve().parents[3]
S1=ROOT/"Gemini/sprint1"
B3=ROOT/"Gemini/sprint2/results/B3"
OUT=B3/"b34_phase_design"
A5=S1/"results/A5/phase_grid.csv"
ERRORS=B3/"b33_grid/b33_errors.csv"
METRICS=B3/"b33_grid/b33_metrics.json"
HAND=B3/"handeye/handeye_verify.json"
# On the acquisition interpreter the matching cp310 MuJoCo wheel is only
# installed in the offline interpreter. Read dependencies without installing.
old_path=sys.path[:]
try:
    sys.path.insert(0,str(ROOT))
    sys.path.append(str(ROOT/".venv-win/Lib/site-packages"))
    from Gemini.sprint1.src import (s1_final_geometry as geo, s1_final_policy as pg,
        continuous_fusion as cf, a3_theorem, a6_set_carving)
    from Gemini.sprint1.src.a2_geometry import Fixture, tolerance
    from Gemini.sprint1.src.a6_set_carving import Vision,initial
finally:
    sys.path[:]=old_path

G2="G2_d_outer_only"
G4="G4_cut_rect"
NAMES=("D","R84")
DESIGN="C_linear_B_single"
WIDTHS=(.5,1.,2.)
GAPS=tuple(i/10 for i in range(4,31))
TOL=.15
DEPTH=20.
TILT=float(a3_theorem.TILT)
SCHEMES=((3.,2.),(.6,2.),(.4,.5))


def digest(path):
    return hashlib.sha256(path.read_bytes().replace(b"\r\n",b"\n")).hexdigest()


def budgets():
    metrics=json.loads(METRICS.read_text())
    if metrics["scope"]!="relative_consistency_only":
        raise ValueError("Unexpected B3.3 scope")
    with ERRORS.open(encoding="utf8") as file:
        rows=[r for r in csv.DictReader(file) if r["mode"]=="single" and r["point"][0]=="P"]
    if len(rows)!=250:
        raise ValueError("Expected 250 main frames")
    counts={}
    groups=[]
    for i in range(1,26):
        key=f"P{i:02}"
        group=np.array([[float(r[k]) for k in ("dx_mm","dy_mm","dyaw_deg")] for r in rows
                        if r["point"]==key and r["status"]=="ok"])
        counts[key]=len(group)
        if not 7<=len(group)<=10:
            raise ValueError(key)
        groups.append(group)
    def aggregate(group,median):
        xy=(np.median if median else np.mean)(group[:,:2],axis=0)
        yaw=np.angle(np.mean(np.exp(1j*np.deg2rad(group[:,2]))),deg=True)
        if median:
            yaw+=np.median((group[:,2]-yaw+180)%360-180)
        return np.hypot(*xy),abs((yaw+180)%360-180)
    rel={}
    for mode in ("median10","mean10","single"):
        m=metrics[mode]["errors"]
        for layer,q in (("A","P95"),("B","Max")):
            rel[layer+"_"+mode]=[m[k][q] for k in ("xy_mm","dyaw_deg")]
        if mode!="single":
            values=[aggregate(g,mode=="median10") for g in groups]
            full=[x for x,g in zip(values,groups) if len(g)==10]
            for layer,q in (("A",95),("B",100)):
                np.testing.assert_allclose(np.percentile(full,q,axis=0),rel[layer+"_"+mode],atol=1e-9)
                rel[layer+"_"+mode+"_n7"]=np.percentile(values,q,axis=0).tolist()
    t=json.loads(HAND.read_text())["train23"]
    h=t["solvers"]["horaud"]
    proxy=[h["vs_fit"]["xy_mm"]["rms"],h["ax_xb"]["rotation_deg"]["rms"]]
    if len(t["fit"])!=23 or len(t["evaluation"])!=7 or not np.allclose(proxy,[.521,.164],atol=.0005):
        raise ValueError("Wrong hand-eye reference")
    result=dict(rel)
    for key,pair in rel.items():
        result["C_rss_"+key]=np.hypot(pair,proxy).tolist()
        result["C_linear_"+key]=np.add(pair,proxy).tolist()
    return result,counts,proxy


@lru_cache(None)
def profile(name):
    if name=="D":
        # Measured box. Two 17 x 17 flats inferred from nominal G2, to gauge before release.
        x,y=61.78/2,86.20/2
        p=np.array([[-x,-y],[x-17,-y],[x,-y+17],[x,y-17],[x-17,y],[-x,y]])
    else:
        p=geo.cad(Fixture(G4,None,1.))[0]*(1.4 if name=="R84" else 1.)
        if name not in ("R84",G4):
            raise ValueError(name)
    edges=np.roll(p,-1,axis=0)-p
    n=edges[:,[1,0]]*[1.,-1.]
    n/=np.linalg.norm(n,axis=1)[:,None]
    return p,n,(n*p).sum(axis=1)


def loss(name):
    r=np.linalg.norm(profile(name)[0],axis=1).max()
    return float(.5*DEPTH*np.sin(TILT)+.5*r*TILT**2)


def adapt(fn,cad):
    # S1's generic outer-wall branch uses a module-level CAD provider. Bind only
    # that input in a private namespace, without patching the original function.
    return FunctionType(fn.__code__,dict(fn.__globals__,cad=cad),fn.__name__,fn.__defaults__,fn.__closure__)


@lru_cache(None)
def kernel(name):
    p,n,b=profile(name)
    def straight(f):
        return p,n,b+f.outer-loss(name)
    def ideal(f):
        return p,n,b+f.outer
    return adapt(pg.solve,straight),adapt(geo.probability,ideal)


@lru_cache(None)
def certify(name,r,theta,c,cap):
    # G5 selects S1-Final's arbitrary outer polygon LP, not the G5 dimensions.
    v=Vision(Fixture(geo.G5,None,c),2*cap,(0.,0.,0.),r,theta)
    action,margin,ok=kernel(name)[0](v,initial(v),cap)
    if np.linalg.norm(action[:2])>8.000001 or abs(action[2])>10:
        raise ArithmeticError("Invalid stroke")
    return dict(margin_mm=margin,action=list(map(float,action)),certified=ok)


@lru_cache(None)
def funnel(name,r,theta,mouth,step=.25):
    # S1 ideal centered prior depends only on c+w, not on its split.
    return kernel(name)[1](Fixture(geo.G5,None,mouth),0.,r,theta,step)


def route(name,pair,c,w,*,rigid=False,step=.25):
    r,t=pair
    cap=0. if rigid else min(.5,w/2)
    cert=certify(name,r,t,c,cap)
    phi=funnel(name,r,t,round(c+w,10),step)
    return dict(**cert,cap_mm=cap,phi=phi,tier=pg.tier(cert["certified"],phi))


def bracket(name,pair,c,w,controlled=False):
    # Inclusion is monotone inside each S1 tolerance branch. Split at c=1.
    a,b=round(c-TOL,8),round(c+TOL,8)
    edges=[a,b]
    if a<1<=b:
        edges.extend([float(np.nextafter(1.,0.)),1.])
    bounds=[certify(name,*pair,x,min(.5,y/2)) for x in edges for y in (w-TOL,w+TOL)]
    margins=[z["margin_mm"] for z in bounds]
    delta=TOL if controlled else 2*TOL
    phi=[funnel(name,*pair,round(c+w+d,9),.0625) for d in (-delta,delta)]
    tiers=[pg.tier(z["certified"],p) for z in bounds for p in phi]
    return dict(tier_bounds=[min(tiers),max(tiers)],margin_bounds_mm=[min(margins),max(margins)],
                phi_bounds=phi,net_c=[a,b],mouth=[c+w-delta,c+w+delta])


def scan(name,pair):
    # Preserve the complete ordered vector for each width.
    rows={}
    for w in WIDTHS:
        rr=[route(name,pair,c,w) for c in GAPS]
        rows[str(w)]=dict(tiers=[x["tier"] for x in rr],
            margins_mm=[round(x["margin_mm"],8) for x in rr],phi=[round(x["phi"],8) for x in rr])
    return rows


def reference_checks():
    result=[]
    for name in (G2,G4):
        for c,w,r,t in ((.4,.5,1.126,1.99),(.7,2.,1.126,1.99),(2.9,2.,1.126,1.99)):
            f=Fixture(name,None,c)
            v=Vision(f,w,(0.,0.,0.),r,t)
            ctl=pg.Controller(v)
            ctl.start()
            q=ctl.route
            raw=geo.cad(f)
            ext=Vision(Fixture(geo.G5,None,c),w,v.camera,r,t)
            _,m,ok=adapt(pg.solve,lambda _:raw)(ext,initial(ext),q["cap"])
            p=adapt(geo.probability,lambda _:raw)(ext.fixture,w,r,t)
            if abs(m-q["margin"])>1e-8 or abs(p-q["p_hit"])>1e-8 or pg.tier(ok,p)!=q["tier"]:
                raise AssertionError("Frozen LP/PG mismatch")
            result.append(dict(name=name,c=c,w=w,**q))
    return result


def design(name,c,w,pairs,index):
    p,n,b=profile(name)
    net=[float(x) for x in np.ptp(p,axis=0)]
    budget=pairs[DESIGN]
    nominal=route(name,budget,c,w,step=.0625)
    optional=bracket(name,budget,c,w,True)
    ordinary=bracket(name,budget,c,w)
    if nominal["tier"]!=index or optional["tier_bounds"]!=[index,index]:
        raise ValueError("Cannot certify requested routing interval")
    return dict(tier=index,c_mm=c,w_mm=w,straight_box_mm=[x+2*c for x in net],
                mouth_box_mm=[x+2*(c+w) for x in net],halfspace_limits_mm=(b+c).tolist(),
                nominal=nominal,zero_cap=route(name,budget,c,w,rigid=True),
                rigid_low=route(name,budget,round(c-TOL,8),w-TOL,rigid=True),
                independent=ordinary,controlled=optional,
                require_mouth_gauge=ordinary["tier_bounds"]!=[index,index],
                budgets={k:route(name,pair,c,w) for k,pair in pairs.items()})


def compute():
    pairs,counts,proxy=budgets()
    checks=reference_checks()
    res=dict(scope="offline_conditional_design_only",calibration="7cc7b7b",grid="58dc02e",
             inputs={p.name:digest(p) for p in (HAND,METRICS,ERRORS,A5,Path(pg.__file__),
                     Path(geo.__file__),Path(cf.__file__),Path(a6_set_carving.__file__))},
             frozen_crosscheck=checks,proxy=proxy,budget_units=["mm","deg"],budgets=pairs,
             valid_per_point=counts,design_budget=DESIGN,depth_mm=DEPTH,z0_mm=0.,
             tilt_deg=float(np.degrees(TILT)),s_max_mm=8.,stroke_faces=len(cf.STROKE),
             capture_vertices=len(cf.CAPTURE),clearance_grid_mm=GAPS,bevel_grid_mm=WIDTHS,
             net_tolerance_mm=TOL,gripper_open_mm=70.,parts={})
    for name in NAMES:
        p,n,b=profile(name)
        jaw=float(min(np.ptp(p,axis=0)))
        res["parts"][name]=part=dict(profile_mm=p.tolist(),normals=n.tolist(),
            part_height_mm=40.10 if name=="D" else 40.,jaw_span_mm=jaw,
            jaw_spare_total_mm=70-jaw-2*TOL,tilt_loss_mm=loss(name),
            slots=[design(name,c,w,pairs,i) for i,(c,w) in enumerate(SCHEMES,1)],scans={})
        for k,pair in pairs.items():
            part["scans"][k]=scan(name,pair)
            print(name,k,flush=True)
    res["original_G4_tight"]=bracket(G4,pairs[DESIGN],.4,.5)
    return res


if __name__=="__main__":
    OUT.mkdir(parents=True,exist_ok=True)
    data=compute()
    (OUT/"b34_clearance_design.json").write_text(json.dumps(data,indent=2,allow_nan=False)+"\n",encoding="utf8")
