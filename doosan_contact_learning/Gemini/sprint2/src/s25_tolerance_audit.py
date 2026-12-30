"""Offline conditional machining sensitivities via the read-only B3.4 adapter."""
from functools import lru_cache
import numpy as np
from scipy.optimize import brentq
import b34_phase_design as b

Z=(0,5,10,15,20,30)
WIDTHS=(3.,3.2,3.5,4.)
MODES=("single","mean10","median10","mean10_n7","median10_n7")


def budgets(summary):
    _,_,proxy=b.budgets()
    result={}
    for mode in MODES:
        data=summary[mode]["errors"]
        if data["xy_mm"] is None:
            continue
        for stat in ("P95","Max"):
            p=[data[k][stat] for k in ("xy_mm","dyaw_deg")]
            key=mode+"_"+stat
            result[key]=p
            result[key+"_rss"]=np.hypot(p,proxy).tolist()
            result[key+"_linear"]=np.add(p,proxy).tolist()
    return result


@lru_cache(None)
def critical(name,r,yaw):
    def gap(d):
        return b.funnel(name,r,yaw,d,.125)-.5
    return brentq(gap,0.,r+2*np.ptp(b.profile(name)[0],axis=0).max()*np.radians(yaw)+1,xtol=1e-6)


def wide(c,z,cap):
    # Rebuild wall offsets, including the z0 loss before constructing the
    # common rigid domain. Do not assume a cap always adds its nominal radius.
    p,n,h=b.profile("R84")
    def walls(f):
        return p,n,h+f.outer-b.loss("R84")-abs(z)*np.sin(b.TILT)
    pair=b.budgets()[0][b.DESIGN]
    v=b.Vision(b.Fixture(b.geo.G5,None,c-b.TOL),2*cap,(0.,0.,0.),*pair)
    _,g,ok=b.adapt(b.pg.solve,walls)(v,b.initial(v),cap)
    return dict(g_min=g,certified=ok)


def fillet(c,part):
    if c<0 or part<0:
        raise ValueError("negative dimension")
    return part+c/(1-1/np.sqrt(2))


def radius_table():
    rows=[]
    for name in b.NAMES:
        for c in ((.4,.6,3.) if name=="D" else (.4,.6,*WIDTHS)):
            for part in (0.,.5,1.):
                rows.append(dict(part=name,c=c,part_radius=part,nominal=fillet(c,part),
                                 low=fillet(c-b.TOL,part)))
    return rows


def slot(name,pair,w):
    if w<b.TOL:
        return dict(w=w,feasible=False)
    return dict(w=w,feasible=True,nominal=b.route(name,pair,.4,w,step=.0625),
                independent=b.bracket(name,pair,.4,w),mouth_control=b.bracket(name,pair,.4,w,True))


def link(args):
    version,key,pair=args
    row=dict(version=version,key=key,budget=pair)
    for name in b.NAMES:
        star=critical(name,*pair)
        row[name]=dict(critical=star,tight=slot(name,pair,.5))
        if name=="D":
            row[name].update(D4=slot(name,pair,2.),D5=slot(name,pair,round(star-.4,3)))
    return row


def mechanical():
    return dict(wide=[dict(c=c,z=z,rigid=wide(c,z,0.),nominal=wide(c,z,.5))
                      for c in WIDTHS for z in Z],radii=radius_table())


def compute(summaries,best):
    from concurrent.futures import ProcessPoolExecutor
    jobs=[(v,k,p) for v in ("C0",best) for k,p in budgets(summaries[v]).items()]
    with ProcessPoolExecutor(5) as pool:
        return dict(link=list(pool.map(link,jobs)),**mechanical())
