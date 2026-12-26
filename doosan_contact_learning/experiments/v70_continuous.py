"""D11 replay of the archived high-alignment decisions, no simulator changes."""
import csv
from pathlib import Path
import numpy as np
from assembly_lab.studies import table
from assembly_lab.v7_height import inputs
from policy.v70_joint import LATERAL, RESIDUAL
from policy.v70_continuous import choose, bounds

BASE = Path(__file__).resolve().parents[1]/"docs/V70/work"


def menu(camera):
    actions = np.array([[x,y,a-camera[2]] for x,y in LATERAL for a in RESIDUAL])
    scale = np.array([1.,1.,25*np.pi/180])
    cost = np.sum(((actions+camera)*scale)**2,axis=1)+.001*np.sum((actions*scale)**2,axis=1)
    return actions,cost


def main():
    with (BASE/"height/flat/summary.csv").open(encoding="utf-8-sig") as stream:
        records = [r for r in csv.DictReader(stream) if r["method"]=="V7"]
    rows = []
    for r in records:
        i = int(r["parent"])
        xy,camera,err,_ = inputs(i)
        actions,cost = menu(camera)
        truth = np.r_[xy,camera[2]+err]
        exact = bounds(truth,actions,0,0)[0]
        j = int(r["goal"]) if r["goal"] else None
        if j is not None:
            np.testing.assert_allclose(actions[j],list(map(float,[r["dx"],r["dy"],r["turn"]])))
        for radius,span in [(5.,3.),(3.,1.5),(1.,1.),(.5,.5)]:
            choices,data = choose(camera,actions,cost,radius,span)
            covered = bool(np.linalg.norm(xy-camera[:2])<=radius and abs(err)<=span)
            if covered and (exact<data["robust"]-1e-9).any():
                raise ValueError("violated planar lower bound")
            a,k = choices["A"],choices["C"]
            rows.append(dict(parent=i,height=r["height"],radius=radius,span=span,
                             covered=covered,legacy=j,legacy_worst=r["worst"],
                             legacy_bound=data["robust"][j] if j is not None else None,
                             legacy_target=r["target_gap"],legacy_result=r["reason"],
                             **choices,r0=data["robust"][a],best=max(data["robust"]),
                             r_star=data["robust"][k] if k is not None else None,
                             penalty=cost[k]-cost[a] if k is not None else None))
    if len(rows)!=192:
        raise ValueError("incomplete flat archive")
    table(BASE/"continuous/ledger.csv",rows)
    for radius in (5,3,1,.5):
        sub=[r for r in rows if r['radius']==radius]
        print(radius,"covered",sum(r["covered"] for r in sub),"accepted",
              sum(r["C"] is not None for r in sub),"best",max(r["best"] for r in sub))


if __name__=="__main__":
    main()
