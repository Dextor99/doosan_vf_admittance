"""Guided XYZ insertion in SI. The control interface uses mm, N and N m."""
from math import atan2, pi
import mujoco as mj
import numpy as np
from .placement import walls, wrench, SIGN


def plant(spec,task,yaw,friction,dt):
    radius,h,depth,gap = [spec[k+"_mm"]/1000 for k in ("radius","height","depth","clearance")]
    angles = np.linspace(pi/3,5*pi/3,25) if task=="I" else np.arange(32)*pi/16
    polygon = radius*np.column_stack((np.cos(angles),np.sin(angles)))
    normals,lengths,_ = walls(polygon)
    boxes = []
    for i,(n,length) in enumerate(zip(normals,lengths)):
        x,y = (polygon[i]+polygon[(i+1)%len(polygon)])/2+n*(gap+.006)
        boxes.append(f'<geom type="box" pos="{x} {y} {-depth/2}" size=".006 {length/2+.002} {depth/2}" euler="0 0 {atan2(n[1],n[0])}"/>')
    vertices = " ".join(f"{x} {y} {z}" for z in (0,h) for x,y in polygon)
    xml = f"""<mujoco><compiler angle="radian"/>
    <option timestep="{dt}" cone="elliptic" gravity="0 0 -9.81"/>
    <default><geom solref=".005 1" solimp=".95 .95 .001" friction="{friction} 0 0"/></default>
    <asset><mesh name="piece" vertex="{vertices}"/></asset>
    <worldbody>{''.join(boxes)}
    <geom name="seat" type="box" pos="0 0 {-depth-.005}" size=".05 .05 .005"/>
    <body name="part"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
    <joint type="slide" axis="0 0 1"/><geom name="tool" type="mesh" mesh="piece"
    mass="{spec['mass_kg']}" euler="0 0 {yaw}"/></body></worldbody></mujoco>"""
    return mj.MjModel.from_xml_string(xml),polygon,normals


def noise(cfg,c):
    p = cfg["profiles"][c["profile"]]
    rng = np.random.default_rng([cfg["seed"],c["block"],int(c["camera_mm"])])
    size = cfg["controller"]["deadline_ms"]//cfg["sampling_ms"]+1
    scale = np.array([p["force_sd_n"]]*3+[p["moment_sd_nm"]]*3)
    bias = rng.choice([-1,1],6)*np.array([p["bias_n"]]*3+[.006]*3)
    drift = np.arange(size)[:,None]*cfg["sampling_ms"]*.001*p["drift_n_s"]
    z = rng.normal(size=(size,6))
    if cfg.get("noise_ar",0):
        rho = cfg["noise_ar"]
        if not 0 < rho < 1:
            raise ValueError("noise correlation")
        for i in range(1,size):
            z[i] = rho*z[i-1]+np.sqrt(1-rho*rho)*z[i]
    return z*scale+bias+drift*rng.choice([-1,1],6)*[1,1,1,.01,.01,.01]


def correction(w,attempt,blind=False):
    # At the bottom reference point, x = -My/Fz, y = Mx/Fz.
    if blind:
        return np.array([(1,0),(0,1),(-1,0),(0,-1)][attempt])
    axis = np.array([w[4],-w[3]])
    if np.linalg.norm(axis)<.003:
        return np.zeros(2)
    return axis/np.linalg.norm(axis)


def simulate(cfg,c,method):
    spec = cfg[c["task"]]
    p = cfg["profiles"][c["profile"]]
    ctl = cfg["controller"]
    dt = cfg["dt_ms"]*.001
    m,poly,normals = plant(spec,c["task"],c["yaw"],c["mu"],dt)
    d = mj.MjData(m)
    offset = np.array([c["error_x"],c["error_y"],0.])
    ref = np.array([0.,0.,float(ctl["start_mm"])])
    d.qpos[:] = (ref+offset)*.001
    delay = round(p["delay_ms"]*.001/dt)
    period = round(cfg["sampling_ms"]*.001/dt)
    readings = noise(cfg,c)
    trace = np.zeros((round(ctl["deadline_ms"]*.001/dt)+1,22))
    mass = spec["mass_kg"]
    speed = ctl["speed_mm_s"]*dt
    history = []
    state = 0  # 0 approach, 1 retract, 2 reposition, 3 release
    pending = np.zeros(2)
    attempt = 0
    first = None
    events = []
    release = None
    reason = "timeout"
    signal = np.zeros(6)
    confirm = method in ("repeat","search")
    for i,row in enumerate(trace):
        q = d.qpos.copy()
        applied = ctl["stiffness_n_m"]*((ref+offset)*.001-q)-ctl["damping_ns_m"]*d.qvel
        applied[2] += mass*9.81
        d.qfrc_applied[:] = 0 if state==3 else applied
        mj.mj_step(m,d)
        if d.warning.number.any():
            raise ValueError("integrator warning")
        w,pen = wrench(m,d,q)
        w *= np.tile(SIGN,2)
        t = i*dt
        pos = q*1000
        row[:3],row[3:6],row[6:12] = pos,ref,w
        row[12:16] = state,attempt,pen*1000,t
        if i%period==0:
            measured = trace[max(0,i-delay),6:12]+readings[i//period]
            history.append(measured)
            if len(history)==20:
                baseline = np.mean(history,axis=0)
            if len(history)>=20:
                signal = measured if method=="single" else measured-baseline
        row[16:] = signal
        if w[:3]@w[:3]>ctl["max_n"]**2 or w[3:]@w[3:]>ctl["max_nm"]**2:
            reason = "load"
            break
        if state==3:
            if t-release>=.15:
                reason = "released"
                break
            continue
        if t<.12:
            continue
        if state==1:
            ref[2] = min(ctl["retreat_mm"],ref[2]+2*speed)
            if pos[2]>=ctl["retreat_mm"]-1 and ref[2]>=ctl["retreat_mm"]:
                state = 2
            continue
        if state==2:
            step = pending-ref[:2]
            size = np.linalg.norm(step)
            if size<=speed:
                ref[:2] = pending
                state = 0
                first = None
            else:
                ref[:2] += step*(speed/size)
            continue
        if pos[2]<=-spec["depth_mm"]+1 and ref[2]<=-spec["depth_mm"]-1:
            state = 3
            release = t
            continue
        if first is None and w[2]>=ctl["trigger_n"] and pos[2]>-6:
            first = (t,ref[2],pos[2])
        if i%period==0 and pos[2]>-6 and method!="vision":
            if method=="endpoint":
                trigger = ref[2]<=-4 and signal[2]>=ctl["trigger_n"]
            elif confirm:
                trigger = all(a[2]-baseline[2]>=ctl["trigger_n"] for a in history[-3:])
            else:
                trigger = signal[2]>=ctl["trigger_n"]
            if trigger:
                if attempt>=ctl["attempts"]-1 or (attempt+1)*ctl["step_mm"]>ctl["search_mm"]:
                    reason = "budget"
                    break
                contact = np.mean(history[-3:],axis=0)-baseline if confirm else signal
                direction = correction(contact,attempt,method=="search")
                events.append((t,attempt,*(first or (np.nan,np.nan,np.nan)),ref[2],pos[2],*direction))
                if not direction.any():
                    reason = "uncertain"
                    break
                pending = ref[:2]+direction*ctl["step_mm"]
                state = 1
                attempt += 1
                continue
        ref[2] = max(-spec["depth_mm"]-2,ref[2]-speed)
    tr = trace[:i+1]
    if not np.isfinite(tr).all():
        raise ValueError("nonfinite trace")
    a = c["yaw"]
    rotated = poly@np.array([[np.cos(a),np.sin(a)],[-np.sin(a),np.cos(a)]])
    excess = (rotated@normals.T).max(axis=0)-(poly@normals.T).max(axis=0)
    margin = spec["clearance_mm"]-(tr[:,0:2]@normals.T+excess*1000).max(axis=1)
    legal = not np.any((tr[:,2]<-1)&(margin < -1))
    held = tr[tr[:,12]==3]
    ok = reason=="released" and legal and len(held)>0 and held[:,2].max()<=1-spec["depth_mm"]
    if not legal and reason=="released":
        reason = "geometry"
    return tr,np.array(events).reshape(-1,9),bool(ok),reason
