"""Independent LP upper bounds for the registered planar robust surrogate."""
from math import pi
import numpy as np
from scipy.optimize import linprog
from assembly_lab.studies import table
from assembly_lab.geometry import offset, profile
from .v70_projection import OUT,S4,read,camera_at


def upper(camera):
    # Circumscribed polygons for BOTH disks enlarge the feasible set.
    a = np.arange(128)*2*pi/128
    u = np.column_stack([np.cos(a),np.sin(a)])
    n,b = profile()
    v = offset(0)
    # Every angle is within 0.025 degrees of one tested center. Both error
    # endpoints are necessary. We omit interior errors for an upper bound.
    grid = np.linspace(-6,6,241)
    theta = np.radians(camera[2]+grid[:,None]+[-1.25,1.25])
    co,si = np.cos(theta),np.sin(theta)
    x,y = v.T
    verts = np.stack((co[:,:,None]*x-si[:,:,None]*y,
                      si[:,:,None]*x+co[:,:,None]*y),axis=-1)
    violation = (verts@n.T).max(axis=(1,2))
    slack = np.linalg.norm(v,axis=1).max()*np.radians(.025)
    walls = b+3-1.25-n@camera[:2]-violation+slack
    A = np.vstack((np.c_[u,np.zeros(len(u))],np.c_[u,np.ones(len(u))],np.c_[n,np.ones(len(n))]))
    common = np.r_[np.full(len(u),4.),25*np.cos(pi/48)-22-1.25-u@camera[:2]]
    values = []
    for row in walls:
        right = np.r_[common,row]
        solution = linprog([0.,0.,-1.],A,right,bounds=(None,None),method="highs")
        if not solution.success:
            raise ValueError(solution.message)
        # Nonnegative multipliers, normalized coefficient of margin. Bound
        # numerical dual residual with the original 4 mm translation radius.
        weights = np.maximum(-solution.ineqlin.marginals,0.)
        scale = weights@A[:,2]
        if scale<=0:
            raise ValueError("no dual bound")
        weights /= scale
        values.append(weights@right+4*np.linalg.norm(weights@A[:,:2])+1e-8)
    return grid,values


def main():
    rows = []
    for r in read(OUT/"refinement.csv"):
        if r["C"]!="exit":
            continue
        i,h = int(r["parent"]),int(r["height"])
        with np.load(S4/f"p{i}_h{h}.npz") as f:
            camera = camera_at(i,f["prefix"][-61])
        grid,values = upper(camera)
        if not np.isfinite(values).all() or max(values)>=.1:
            raise ValueError(("unproven",i,h,max(values)))
        rows.extend(dict(parent=i,height=h,yaw_center=y,upper_mm=x) for y,x in zip(grid,values))
    if len(rows)!=4338:
        raise ValueError("incomplete")
    table(OUT/"upper.csv",rows)
    print("bounds",len(rows),"largest",max(r["upper_mm"] for r in rows))


if __name__=="__main__":
    main()
