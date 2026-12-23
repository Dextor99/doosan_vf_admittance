"""Guided insertion with independent physical worlds and a shared observable robot frame."""
from math import pi,cos,sin
import numpy as np
import mujoco as mj
from .placement import walls,wrench,SIGN
from .yaw_release import snapshot,restore
from .mm_v54 import noise


def build(spec,c,dt):
    peg = c["task"]=="P"
    radius,h,gap,depth = [spec[k+"_mm"]*.001 for k in ("radius","height","clearance","depth")]
    segments = spec.get("segments",32)
    a = np.arange(segments)*2*pi/segments if peg else np.linspace(pi/3,5*pi/3,25)
    polygon = radius*np.column_stack((np.cos(a),np.sin(a)))
    normals,lengths,limit = walls(polygon)
    # World units are metres. Only the fixture moves when the camera error changes.
    center = -np.array([c["error_x"],c["error_y"]])*.001
    bevel = c["chamfer_mm"]*.001
    thickness = spec.get("plate_mm",spec["depth_mm"])*.001
    meshes,geoms = [],[]
    for i,(n,length) in enumerate(zip(normals,lengths)):
        tangent = np.array([-n[1],n[0]])
        edge = radius+gap if peg else limit[i]+gap
        section = [(edge+bevel,0.),(edge+.012,0.),(edge+.012,-thickness),(edge,-thickness)]
        if bevel:
            section.append((edge,-bevel))
        vertices = []
        for x,z in section:
            for side in (-1,1):
                u,v = center+x*n+side*(length/2+.002)*tangent
                vertices.extend([u,v,z])
        meshes.append(f'<mesh name="w{i}" vertex="{" ".join(map(str,vertices))}"/>')
        geoms.append(f'<geom type="mesh" mesh="w{i}"/>')
    if not peg:
        geoms.append(f'<geom name="seat" type="box" pos="{center[0]} {center[1]} {-depth-.005}" size=".06 .06 .005"/>')
    verts = " ".join(f"{x} {y} {z}" for z in (0,h) for x,y in polygon)
    source = f"""<mujoco><compiler angle="radian"/>
    <option timestep="{dt}" cone="elliptic" gravity="0 0 -9.81"/>
    <default><geom solref="{spec.get('solref_s',.005)} 1" solimp=".95 .95 .001" friction="{c['mu']} 0 0"/></default>
    <asset>{''.join(meshes)}<mesh name="piece" vertex="{verts}"/></asset>
    <worldbody>{''.join(geoms)}
    <body name="part"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>
    <joint type="slide" axis="0 0 1"/><geom name="tool" type="mesh" mesh="piece"
    mass="{spec['mass_kg']}" euler="0 0 {c['yaw']}"/></body></worldbody></mujoco>"""
    rot = np.array([[cos(c["yaw"]),sin(c["yaw"])],[-sin(c["yaw"]),cos(c["yaw"])]])
    clearance = (radius if peg else limit)+gap-(polygon@rot@normals.T).max(axis=0)
    if spec.get("yaw_joint"):
        source = source.replace('<geom name="tool"','<joint name="yaw" type="hinge" axis="0 0 1"/><geom name="tool"')
    return mj.MjModel.from_xml_string(source),center*1000,normals,clearance*1000


def direction(frames,mode):
    """Only input is a causal, baseline-corrected wrist history in robot axes."""
    v = frames[-4:].mean(axis=0) if mode in ("filtered","history","active","probe") else frames[-1]
    if v[2]<1.:
        return np.zeros(2)
    if mode in ("current","filtered") or np.linalg.norm(v[3:5])<.006:
        xy = v[:2]
        if np.linalg.norm(xy)<.45:
            return np.zeros(2)
    else:
        xy = np.array([v[4],-v[3]])
    return xy/np.linalg.norm(xy)


def forced_axis(v):
    """Ungated moment direction for counterfactual first-step simulations."""
    xy = np.array([v[4], -v[3]]) if np.linalg.norm(v[3:5]) >= .006 else v[:2]
    norm = np.linalg.norm(xy)
    return xy / norm if norm else np.array([1., 0.])


class World:
    def __init__(self,cfg,c):
        self.cfg,self.case = cfg,c
        self.ctl = cfg["controller"]
        self.spec = cfg[c["task"]]
        self.dt = cfg["dt_ms"]*.001
        self.m,self.center,self.normals,self.clearance = build(self.spec,c,self.dt)
        self.d = mj.MjData(self.m)
        self.d.qpos[2] = self.ctl["start_mm"]*.001
        self.period = round(cfg["sampling_ms"]/cfg["dt_ms"])
        self.delay = round(cfg["profiles"][c["profile"]]["delay_ms"]/cfg["dt_ms"])
        self.err = noise(cfg,c)
        self.tr = np.zeros((round(self.ctl["deadline_ms"]/cfg["dt_ms"]),22))
        self.k = round(self.ctl["decision_ms"]/cfg["dt_ms"])
        self.i = 0
        self.ref = np.array([0.,0.,float(self.ctl["start_mm"])])
        self.step_mm = self.dt*self.ctl["speed_mm_s"]
        self.stop = ""
        self.baseline = np.zeros(6)
        for _ in range(self.k):
            if self.i*self.dt>=.12:
                self.ref[2] = max(-2.,self.ref[2]-self.step_mm)
            self.step(0)
            if self.stop:
                raise ValueError("common approach exceeded bound")
        self.snap = snapshot(self.m,self.d)
        self.ref0 = self.ref.copy()
        self.continuations = {}

    def step(self,phase):
        i,d = self.i,self.d
        q = d.qpos.copy()
        lag = round(self.cfg.get("control_lag_ms",0)/self.cfg["dt_ms"])
        command = self.tr[max(0,i-lag),3:6] if lag and i else self.ref
        u = self.ctl["stiffness_n_m"]*(command*.001-q)-self.ctl["damping_ns_m"]*d.qvel
        u[2] += self.spec["mass_kg"]*9.81
        d.qfrc_applied[:] = 0 if phase==6 else u
        mj.mj_step(self.m,d)
        if d.warning.number.any():
            raise ValueError("integration warning")
        w,pen = wrench(self.m,d,q)
        w[:3] *= SIGN
        w[3:] *= SIGN
        row = self.tr[i]
        row[:3],row[3:6],row[6:12] = q*1000,self.ref,w
        j = i-i%self.period
        # Before the first arrival mark missing. Never expose a future sample.
        if j>=self.delay:
            row[12:18] = self.tr[j-self.delay,6:12]+self.err[(j-self.delay)//self.period]
        row[18:] = phase,j-self.delay,j,pen*1000
        self.i += 1
        if self.i==len(self.tr):
            self.stop = "timeout"
        if w[:3]@w[:3]>self.ctl["max_n"]**2 or w[3:]@w[3:]>self.ctl["max_nm"]**2:
            self.stop = "load"

    def frames(self):
        return self.tr[self.delay:self.i:self.period,12:18]-self.baseline

    def move(self,end,phase):
        start = self.ref.copy()
        n = max(1,int(np.ceil(np.linalg.norm(end-start)/self.step_mm)))
        for k in range(1,n+1):
            if self.stop:
                return
            self.ref = start+(end-start)*(k/n)
            self.step(phase)

    def dwell(self,ms,phase):
        for _ in range(round(ms/self.cfg["dt_ms"])):
            if self.stop:
                return
            self.step(phase)

    def run(self,method,*,fixed_axis=None):
        self.d = restore(self.m,self.snap)
        self.i,self.ref,self.stop = self.k,self.ref0.copy(),""
        self.baseline = self.tr[self.delay:self.delay+20*self.period:self.period,12:18].mean(axis=0)
        frames = self.frames()
        axis = np.zeros(2)
        probe = False
        distance = 2
        lateral = {"probe_left":-1,"probe_right":1}.get(method,0)
        if fixed_axis is not None:
            axis = np.asarray(fixed_axis,dtype=float)
            if method!="mean4" or axis.shape!=(2,) or not np.isclose(np.linalg.norm(axis),1):
                raise ValueError("only a frozen 4 mm simulation direction is supported")
            distance = 4
        elif lateral:
            probe = True
        elif method in ("forced2", "forced4", "mean2", "mean4"):
            axis = forced_axis(frames[-4:].mean(axis=0) if method.startswith("mean") else frames[-1])
            distance = int(method[-1])
        elif method in ("current4","filtered4","moment4"):
            axis = direction(frames,method[:-1])
            distance = 4
        elif method in ("short","long"):
            axis = direction(frames,"history")
            distance = 1 if method=="short" else 4
        elif method in ("current","filtered","moment","history","active","probe","adaptive","force_adaptive"):
            axis = direction(frames,{"adaptive":"history","force_adaptive":"current"}.get(method,method))
            probe = method=="probe" or (method=="active" and not axis.any() and frames[-4:,2].mean()>=.6)
        elif method in ("left","right"):
            axis[0] = -1 if method=="left" else 1
        elif method=="pose":
            diff = self.tr[self.k-1,:2]-self.ref[:2]
            if np.linalg.norm(diff)>=1:
                axis = diff/np.linalg.norm(diff)
        elif method=="wait":
            self.dwell(100,1)
        elif method not in ("vision","reobserve","exit"):
            raise ValueError(method)
        revisit = None
        if probe:
            for _ in range(round(2/self.step_mm)):
                if self.stop:
                    break
                if self.i%self.period==0:
                    sample = self.frames()[-1]
                    if sample[2]>=3 or (lateral and np.linalg.norm(sample[:2])>=1.5):
                        break
                if lateral:
                    self.ref[0] += lateral*self.step_mm
                else:
                    self.ref[2] -= self.step_mm
                self.step(2)
            axis = direction(self.frames(),"history")
        if lateral or method in ("active","probe","adaptive","force_adaptive") and axis.any():
            # A large moment with weak lateral reaction is consistent with top contact.
            distance = 4 if np.linalg.norm(self.frames()[-4:,:2].mean(axis=0))<.45 else 2
        used = self.i
        stroke = self.ref0[2]-self.ref[2]
        if lateral:
            stroke = abs(self.ref[0]-self.ref0[0])
        key = (lateral,used,stroke,tuple(axis*distance),method if method in ("reobserve","exit","wait") else "")
        if key in self.continuations:
            tr,result = self.continuations[key]
            return tr,dict(result,method=method,probe=probe)
        if axis.any() or lateral or method in ("reobserve","exit"):
            self.move(np.array([self.ref[0],0.,float(self.ctl["retreat_mm"])]),3)
            if lateral:
                self.move(np.array([0.,0.,float(self.ctl["retreat_mm"])]),3)
            if method=="exit" and not self.stop:
                self.stop = "exit"
            if method=="reobserve":
                # Same nominal center on the next available frame, including its latency.
                self.dwell(self.cfg["vision_ms"]+self.cfg["vision_delay_ms"],1)
                if not self.stop:
                    revisit = self.i*self.cfg["dt_ms"]
            if axis.any():
                self.dwell(80,3)
                self.move(self.ref+np.r_[axis*distance,0.],4)
        peg = self.case["task"]=="P"
        target = self.ref.copy()
        target[2] = -self.spec["depth_mm"]-1
        self.move(target,5)
        self.dwell(self.ctl["hold_ms"],5)
        if not self.stop and not peg:
            self.dwell(150,6)
        tr = self.tr[:self.i].copy()
        result = self.score(tr)
        result.update(method=method,probe=probe,probe_mm=stroke,decision_ms=used*self.dt*1000,
            move_x=axis[0]*distance,move_y=axis[1]*distance,
            last_sample_ms=tr[used-1,19]*self.cfg["dt_ms"],arrival_ms=tr[used-1,20]*self.cfg["dt_ms"],
            camera_sample_ms=0,camera_arrival_ms=self.cfg["vision_delay_ms"],
            revisit_ms=revisit)
        self.continuations[key] = tr,result
        return tr,result

    def score(self,tr):
        spec = self.spec
        peg = self.case["task"]=="P"
        n = round(self.ctl["hold_ms"]/self.cfg["dt_ms"])
        depth = -tr[:,2]
        xy = tr[:,:2]-self.center
        outside = (xy@self.normals.T-self.clearance).max(axis=1)
        legal = not np.any((depth>self.case["chamfer_mm"]+1)&(outside>1))
        tol = spec.get("tolerance_mm",1)
        reached = (depth>=spec["depth_mm"]-(0 if peg else 1))&(outside<=1)
        if peg:
            reached &= (depth-self.case["chamfer_mm"]>=spec["engage_mm"])
        else:
            reached &= np.linalg.norm(xy,axis=1)<=tol
        end = len(tr) if peg else len(tr)-n
        held = end>=n and reached[end-n:end].all()
        stable = not peg and (tr[-n:,18]==6).all() and reached[-n:].all()
        ok = not self.stop and legal and held and (peg or stable)
        f = np.linalg.norm(tr[:,6:9],axis=1)
        return dict(completed=bool(ok),legal=bool(legal),held=bool(held),stable=bool(stable),
            reason=self.stop or ("ok" if ok else "geometry" if not legal else "unseated"),
            peak_n=f.max(),peak_nm=np.linalg.norm(tr[:,9:12],axis=1).max(),
            impulse_ns=f.sum()*self.dt,time_s=len(tr)*self.dt,depth_mm=depth[-1],
            final_error_mm=np.linalg.norm(xy[-1]),min_margin_mm=-outside.max())
