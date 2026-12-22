"""T32b fixed grasp tilt. No controllable rotation and no sorting experiment."""
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from math import cos, sin, radians, pi
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from contact_sim.fixture import StraightBore
from contact_sim.sensors import ticks
from contact_sim.wrench import peg_loads
from .peg_dual import save
from .records import ROOT, record_run

CONFIG = ROOT/"configs"/"tilt.json"
SPEC = mj.mjtState.mjSTATE_INTEGRATION


def model_for(cfg, angle, dt, segments, phase, contact_time):
    if phase not in ("face","seam") or abs(angle)>2:
        raise ValueError("invalid fixed grasp")
    fixture = StraightBore(segments=segments, rotation_rad=pi/segments if phase=="seam" else 0.)
    root = ET.fromstring(fixture.xml(timestep_s=dt))
    root.find("option").set("ccd_tolerance","1e-12")
    peg = root.find(".//geom[@name='peg']")
    peg.set("mass",str(cfg["mass_kg"]))
    peg.set("euler",f"0 {radians(angle)} 0")
    for geom in root.iter("geom"):
        geom.set("solref",f"{contact_time} 1")
        geom.set("friction",f'{cfg["friction"]} 0 0')
    xml = ET.tostring(root,encoding="unicode")
    model = mj.MjModel.from_xml_string(xml)
    if model.nv!=3 or model.nu or not np.all(model.jnt_type==mj.mjtJoint.mjJNT_SLIDE):
        raise ValueError("unexpected rotational freedom")
    return model,xml


def segment(model, data, start, end, ramp, applied):
    trace = np.empty((end-start,17))
    for i in range(start,end):
        data.qfrc_applied[0] = applied*min(1.,i/ramp)
        mj.mj_step(model,data)
        if data.warning.number.any() or not np.isfinite(data.qpos).all():
            raise ValueError("integration failed")
        points,wrist,tip,w,_ = peg_loads(model,data)
        center = data.geom("peg").xpos
        m = w.moment+np.cross(wrist-center,w.force)
        trace[i-start] = [i,*center,*w.force,*w.moment,*m,len(points),
                          max([0.]+[-c.dist for c in data.contact]),wrist[0],tip[0]]
    return trace


def simulate(job):
    cfg,folder,index,angle,applied,dt,segments,phase,contact_time = job
    model,xml = model_for(cfg,angle,dt,segments,phase,contact_time)
    data = mj.MjData(model)
    mj.mj_forward(model,data)
    if data.ncon or not np.allclose(data.geom("peg").xmat.reshape(3,3)[:,2],
                                    [sin(radians(angle)),0.,cos(radians(angle))],atol=1e-14):
        raise ValueError("invalid initial geometry")
    end,ramp,window = (ticks(cfg[k],dt) for k in ("duration_s","ramp_s","window_s"))
    split = end-window
    prefix = segment(model,data,0,split,ramp,applied)
    state = np.empty(mj.mj_stateSize(model,SPEC))
    mj.mj_getState(model,data,state,SPEC)
    tail = segment(model,data,split,end,ramp,applied)
    restored = mj.MjData(model)
    mj.mj_setState(model,restored,state,SPEC)
    np.testing.assert_array_equal(tail,segment(model,restored,split,end,ramp,applied))
    trace = np.vstack((prefix,tail))
    stem = f"tilt_{index:03d}"
    np.savez_compressed(folder/(stem+".npz"),trace=trace,state=state,xml=xml)
    force = tail[:,4:7].mean(axis=0)
    moment = tail[:,7:10].mean(axis=0)
    center = tail[:,10:13].mean(axis=0)
    lateral = np.linalg.norm(force[:2])
    if lateral<1e-9:
        raise ValueError("no sustained reaction")
    return dict(trace=stem+".npz",angle_deg=angle,applied_n=applied,dt_s=dt,segments=segments,
                phase=phase,contact_time_s=contact_time,contact_fraction=np.mean(tail[:,13]>0),penetration_m=trace[:,14].max(),
                fx_n=force[0],fy_n=force[1],fz_n=force[2],lateral_n=lateral,
                my_nm=moment[1],center_my_nm=center[1],arm_m=moment[1]/(-force[0]),
                center_arm_m=center[1]/(-force[0]),position_x_m=tail[:,1].mean(),
                z_drift_m=tail[-1,3],replay=True)


def compare(records,cfg):
    groups = {}
    for r in records:
        key = (r["applied_n"],r["dt_s"],r["segments"],r["phase"],r["contact_time_s"])
        group = groups.setdefault(key,{})
        if r["angle_deg"] in group:
            raise ValueError("duplicate tilt")
        group[r["angle_deg"]] = r
    comparisons = []
    for (force,dt,n,phase,contact_time),group in groups.items():
        if set(group)!={-2,0,2}:
            raise ValueError("missing fixed-angle control")
        for a,b in ((-2,2),(-2,0),(2,0)):
            x,y = group[a],group[b]
            diff = np.hypot(x["fx_n"]-y["fx_n"],x["fy_n"]-y["fy_n"])
            matched = diff<=cfg["relative_force_tolerance"]*abs(force)
            comparisons.append(dict(applied_n=force,dt_s=dt,segments=n,phase=phase,contact_time_s=contact_time,
                                    a_deg=a,b_deg=b,matched=bool(matched),force_diff_n=diff,
                                    axial_diff_n=abs(x["fz_n"]-y["fz_n"]),
                                    delta_my_nm=x["my_nm"]-y["my_nm"],
                                    delta_arm_m=x["arm_m"]-y["arm_m"],
                                    delta_center_arm_m=x["center_arm_m"]-y["center_arm_m"]))
    return comparisons


def run():
    with record_run("tilt",CONFIG) as rec:
        cfg = rec.parameters
        if cfg["training"] is not False or cfg["action_release"] is not False:
            raise ValueError("offline only")
        forces = [sign*f for f in cfg["forces_n"] for sign in (-1,1)]
        cases = product(cfg["angles_deg"],forces,cfg["steps_s"],cfg["segments"],cfg["phases"],cfg["contact_times_s"])
        with ProcessPoolExecutor(max_workers=8) as pool:
            records = list(pool.map(simulate,[(cfg,rec.path,i,*case) for i,case in enumerate(cases)]))
        pairs = compare(records,cfg)
        save(rec.path/"loads.csv",records)
        save(rec.path/"pairs.csv",pairs)
        rec.summary.update(traces=len(records),pairs=len(pairs),matched=sum(r["matched"] for r in pairs),
                           replay=sum(r["replay"] for r in records),rotation_dof=0,
                           action_release=False,training=False)
    return rec.path


if __name__=="__main__":
    print(run())
