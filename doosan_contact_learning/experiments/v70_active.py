"""V7 development system identification with delayed observations."""
import csv
import json
from collections import defaultdict
import mujoco as mj
import numpy as np
from contact_sim.v70_fixture import ROOT, build, step, D, H
from policy.v70_lml import OnlineLML
from .v70_d04_review import SCALE, metrics

OUT = ROOT/'docs/V70/work/p0'
UNITS = np.array([1000,1000,1000,1])
S = np.array([1,1,1,.1])


def features(pose, w, cmd):
    p = pose/S
    u = (cmd-pose)/S
    return np.r_[p[:3],0,0,p[3],w/SCALE,u[:3],0,0,u[3],1.]


class Plant:
    def __init__(self, m, start, seed, stress=False):
        self.m, self.d = m, mj.MjData(m)
        self.d.qpos[:] = start/UNITS
        self.pose, self.w = start.copy(), np.zeros(6)
        self.raw, self.stop = [], ''
        self.previous = start.copy()
        self.stress = stress
        self.noise = np.zeros(6)
        self.rng = np.random.default_rng(seed)

    def cycle(self, cmd, free=False):
        for j in range(10):
            actual = self.previous if self.stress and j < 3 else cmd
            w = step(self.m,self.d,actual,free)
            q = self.d.qpos*UNITS
            self.raw.append([*q,*actual,*w,int(free)])
            if np.linalg.norm(w[:3]) > 12 or np.linalg.norm(w[3:]) > .5:
                self.stop = 'load'
                return
            if j == 8:
                self.pose, self.w = q,w
                if self.stress:
                    self.noise = .9*self.noise + .43589*self.rng.normal(size=6)
                    self.w = w + (
                        self.noise+len(self.raw)/3000)*np.array([.05]*3+[.001]*3)
        self.previous = cmd.copy()


def excite(m, i):
    rng = np.random.default_rng(71000+i)
    a = i*np.pi/6 + (.21 if i >= 12 else 0)
    radius,z = [(0.,0.),(2.,D),(5.4,H)][i%3]
    p = np.array([radius*np.cos(a),radius*np.sin(a),z+.5,
                  np.radians([0,6,-4][i%3])])
    world = Plant(m,p,i)
    cmd = p.copy()
    rows = []
    for k in range(140):
        if k%7 == 0:
            move = np.r_[rng.uniform(-.45,.45,2),rng.uniform(-.4,.1),
                         rng.choice([-.05,0,.05])]
        pose,w = world.pose,world.w
        cmd = pose+move
        cmd[2] = max(z-1,cmd[2])
        world.cycle(cmd)
        if world.stop:
            break
        if k:
            origin = p*[1,1,0,1]
            rows.append(np.r_[features(pose-origin,w,cmd-origin),world.w/SCALE])
    return np.array(rows),np.array(world.raw),world.stop


def fit(data):
    f,y = data[:,:19],data[:,19:]
    prior = np.zeros((6,19))
    prior[:,6:12] = np.eye(6)
    return np.linalg.solve(f.T@f+np.eye(19),f.T@y+prior.T).T


def main():
    m = build()
    series, traces, stops = [], {}, []
    for i in range(24):
        row,tr,stop = excite(m,i)
        series.append(row)
        traces[str(i)] = tr
        stops.append(stop)
    train = np.vstack(series[:12])
    test = np.vstack(series[12:])
    g = fit(train)
    errors = defaultdict(list)
    for row in series[12:]:
        model = OnlineLML(g,np.eye(19)*.001,np.eye(19)*.00001)
        for k,r in enumerate(row):
            f,y = r[:19],r[19:]
            pred = model.record_prediction(f,decision_time=k*10,available_at=k*10)
            model.update(y,executed_feature=f,measured_at=k*10+9,arrived_at=k*10+10)
            before,after = np.linalg.norm(f[6:9])>1e-6,np.linalg.norm(y[:3])>1e-6
            phase = 'switch' if before!=after else 'contact' if before else 'free'
            for method,value in [('persistence',f[6:12]),('frozen',g@f),('online',pred.value)]:
                errors[method,phase].append((value-y)*SCALE)
    result = metrics(errors)
    info = dict(stops=stops)
    for name,data in [('fit',train),('eval',test)]:
        contact = data[np.linalg.norm(data[:,6:9],axis=1)>1e-6]
        sv = np.linalg.svd(contact[:,[5,17]],compute_uv=False)
        info[name] = dict(samples=len(data),contact=len(contact),yaw_singular=sv.tolist(),
                          control_rank=int(np.linalg.matrix_rank(contact[:,[12,13,14,17]])))
        if sv[-1]<1e-6 or info[name]['control_rank']!=4:
            raise ValueError(info)
    if len({t.tobytes() for t in traces.values()})!=24:
        raise ValueError('duplicate trajectory')
    np.savez_compressed(OUT/'active.npz',model=g,**traces)
    (OUT/'active.json').write_text(json.dumps(info,indent=2))
    with (OUT/'prediction.csv').open('w') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(result[0]))
        writer.writeheader()
        writer.writerows(result)
    print(info)


if __name__ == '__main__':
    main()
