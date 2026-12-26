"""Conditional point-contact location bound, mm and N. No correction inference."""
import numpy as np


def invert(wrench,z,dz,r_min,r_max,eps_f=.18,eps_tau=.006):
    w = np.asarray(wrench,float)
    if (w.shape!=(6,) or not np.isfinite(w).all() or
            not np.isfinite([z,dz,r_min,r_max,eps_f,eps_tau]).all() or
            min(dz,r_min,eps_f,eps_tau)<0 or r_min>r_max):
        raise ValueError("invalid point-contact assumptions")
    if w[2]<=eps_f:
        return None
    center = (np.array([-w[4],w[3]])*1000+z*w[:2])/w[2]
    radius = (eps_tau*1000+(abs(z)+r_max)*eps_f+dz*(np.linalg.norm(w[:2])+eps_f))/w[2]
    alpha = np.degrees(np.arcsin(radius/r_min)) if radius<r_min else None
    length = np.linalg.norm(center)
    return dict(center=center,rho=radius,alpha=alpha,
                compatible=bool(r_min-radius<=length<=r_max+radius))


def post_bound(wrench,pose):
    q = np.asarray(pose,float)
    if (q.shape!=(5,) or not np.isfinite(q).all() or
            not np.isclose(np.linalg.norm(q[1:]),1,atol=1e-6)):
        raise ValueError("invalid pose")
    cosine = np.clip(1-2*(q[2]**2+q[3]**2),-1,1)
    dz = .5+28*np.sqrt(1-cosine**2)+20*(1-cosine)
    return invert(wrench,-20,dz,22,28),dz
