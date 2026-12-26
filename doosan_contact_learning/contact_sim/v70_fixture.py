"""Offline V2 fixture. World z=0 at seat. Public poses in mm, rad."""
import json
from pathlib import Path
import mujoco as mj
import numpy as np
from .placement import walls

ROOT = Path(__file__).resolve().parents[1]
FIX = json.loads((ROOT/'configs/d_fixture_concept_v2.json').read_text())
PART = json.loads((ROOT/'configs'/FIX['part']).read_text())
P = np.array(PART['outline_xy_mm'], float)
N, _, B = walls(P)
D = FIX['depth']
W = B + FIX['wall_normal_offset']
R = FIX['post_diameter']/2
H = FIX['post_height']
C = FIX['post_chamfer_45']
L = FIX['rim_chamfer_45']
# Include all outer corners in a radial decomposition of the through-hole.
angles = np.unique(np.r_[np.arange(32)*np.pi/16, np.arctan2(P[:,1], P[:,0]) % (2*np.pi)])
unit = np.c_[np.cos(angles), np.sin(angles)]
BORE = PART['bore_vertex_radius_mm']*unit
BN, _, BB = walls(BORE)
POST = R*unit
MASS = .24


def rot(a):
    return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])


def build():
    meshes, fixed, moving = [], [], []

    def mesh(vertices, group, dest):
        idx = len(meshes)
        points = ' '.join(map(str, np.asarray(vertices).ravel()*.001))
        meshes.append(f'<mesh name="g{idx}" vertex="{points}"/>')
        dest.append(f'<geom type="mesh" mesh="g{idx}" contype="{group}" conaffinity="{group}"/>')

    # Outer collision proxy only sees rim. Ring sectors only see post and floor.
    mesh([[*p,z] for p in P for z in (0, PART['height_mm'])], 1, moving)
    outside = unit*np.min(B/np.maximum(unit@N.T, 1e-12), axis=1)[:,None]
    for i in range(len(unit)):
        mesh([[*a[j],z] for j in (i-1,i) for a in (BORE,outside)
              for z in (0,PART['height_mm'])], 2, moving)
    mesh([[*(r*u),z] for u in unit for r,z in ((R,0),(R,H-C),(R-C,H))], 2, fixed)
    fixed.append('<geom type="box" size=".09 .09 .005" pos="0 0 -.005" contype="2" conaffinity="2"/>')
    for n,b in zip(N,W):
        t = np.array([-n[1], n[0]])
        mesh([[*(n*x+t*y),z] for y in (-70,70) for x,z in
              ((b,0),(b,D-L),(b+L,D),(b+12,D),(b+12,0))], 1, fixed)
    xml = f"""<mujoco><option timestep=".001" cone="elliptic"/>
    <default><geom solref=".005 1" friction=".18 0 0"/></default>
    <asset>{''.join(meshes)}</asset><worldbody>{''.join(fixed)}
    <body name="part"><inertial pos="0 0 .02" mass="{MASS}" diaginertia=".00025 .0002 .00032"/>
    <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
    <joint type="slide" axis="0 0 1"/><joint type="hinge" axis="0 0 1"/>
    {''.join(moving)}</body></worldbody></mujoco>"""
    return mj.MjModel.from_xml_string(xml)


def step(m, d, cmd, free=False):
    q = d.qpos.copy()
    d.qfrc_applied[:] = ((cmd*[.001,.001,.001,1]-q)*[1200,1200,1200,.5]
                         - d.qvel*[26,26,26,.025]+[0,0,MASS*9.81,0]) if not free else 0
    mj.mj_step(m,d)
    if d.warning.number.any() or not np.isfinite(d.qpos).all():
        raise ValueError('invalid dynamics')
    if not d.ncon:
        return np.zeros(6)
    mj.mj_rnePostConstraint(m,d)
    moment, force = d.cfrc_ext[1,:3], d.cfrc_ext[1,3:]
    return np.r_[force, moment+np.cross(d.subtree_com[1]-q[:3],force)]
