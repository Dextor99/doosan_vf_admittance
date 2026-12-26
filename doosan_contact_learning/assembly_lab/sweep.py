"""Batch mechanics, virtual six-axis sensor and causal force feedback."""
from collections import deque
from copy import deepcopy
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from .geometry import rotation
from .physics import Simulation, angles
from .protocols import interval, numbers
from .studies import FORCE, wrench_channels

ATTRIBUTES = {"质量 kg": "mass", "滑动摩擦": "friction", "密度 kg/m³": "density",
              "线刚度 N/mm": "stiffness", "角刚度 Nm/rad": "angular_k", "阻尼比": "damping",
              "释放 s": "release_s"}


def variant(design, i, key, value):
    d = deepcopy(design)
    part = d.parts[i]
    if key == "不变":
        return d
    if key == "步长 ms":
        d.step_ms = value
    elif key == "接触常数 ms":
        d.contact_ms = value
    elif key == "重力 Z":
        d.gravity = (*d.gravity[:2], value)
    elif key in ATTRIBUTES:
        attr = ATTRIBUTES[key]
        if attr in ("stiffness", "angular_k", "damping", "release_s") and part.mode != "drive":
            raise ValueError("该扫描变量要求选择伺服件")
        if attr == "density" and part.mass:
            raise ValueError("请先将质量改回 0 以启用密度计算")
        setattr(part, attr, value)
    elif "偏移" in key:
        delta = np.eye(3)["XYZ".index(key[0])]*value
        part.pos = (np.array(part.pos)+delta).tolist()
        for child in d.parts:
            if child.mode == "child" and child.parent == i:
                child.pos = (np.array(child.pos)+delta).tolist()
    else:
        rot = rotation(np.eye(3)["XYZ".index(key[2])]*value)
        part.angles = angles(rot*rotation(part.angles)).tolist()
        for child in d.parts:
            if child.mode == "child" and child.parent == i:
                child.pos = (part.pos+rot.apply(np.array(child.pos)-part.pos)).tolist()
                child.angles = angles(rot*rotation(child.angles)).tolist()
    d.validate()
    return d


def sweep(run):
    c = run.config
    if min(run.selected, run.varied) < 0:
        raise ValueError("自建实验需要先添加零件")
    if (min(c[k] for k in ("noise", "moment_noise", "delay", "force_limit", "moment_limit",
                            "seed", "control_start")) < 0 or
            min(c[k] for k in ("gain", "stroke", "sampling", "duration", "repeats")) <= 0):
        raise ValueError("请检查时间、重复次数、增益、噪声和限值")
    vals = numbers(c["values"]) if c["variable"] != "不变" else [None]
    total = len(vals)*c["repeats"]
    if total > 128:
        raise ValueError("每批最多 128 次")
    for value in vals:
        d = variant(run.design, run.varied, c["variable"], value)
        if c["sampling"] < d.step_ms:
            raise ValueError("采样周期不能小于物理步长")
        for rep in range(c["repeats"]):
            seed = c["seed"]+rep
            title = ("原始装配" if value is None else f'{c["variable"]}  {value:g}')
            if c["repeats"] > 1:
                title += f"  #{rep+1}"
            run.start(title, total)
            trial(run, d, title, value, seed)


def trial(run, design, title, value, seed):
    c = run.config
    s = Simulation(design, run.selected)
    i, b = run.selected, s.ids[run.selected]
    axis = "XYZ".find(c["axis"])
    if axis >= 0 and i not in s.drives:
        raise ValueError("开启柔顺修正时，测量件必须设为伺服")
    steps = round(c["duration"]/s.dt)
    if not 1 <= steps <= 500000 or steps*(s.model.nq+30) > 24e6:
        raise ValueError("单次运行过长或不足一步，请调整时长或步长")
    local = np.asarray(numbers(c["offset"], 3))*.001
    bias = np.r_[numbers(c["bias"], 3), [0.]*3]
    sigma = np.array([c["noise"]]*3+[c["moment_noise"]]*3)
    gap, rng = interval(c["gap"]), np.random.default_rng(seed)
    q = np.empty((steps+1, s.model.nq))
    samples = np.empty((steps+1, 36))
    velocity = np.empty(6)
    queue = deque()
    sample_ms, arrival_ms, measured = np.nan, np.nan, np.full(6, np.nan)
    next_tick, reason, trim = 0, "完成", 0.
    events = []
    released = set()
    for k in range(steps+1):
        ms = k*design.step_ms
        arm = s.data.xmat[b].reshape(3, 3) @ local
        point = s.origin+arm
        load = np.concatenate((s.load.force, s.load.moment-np.cross(arm, s.load.force)))
        if ms+1e-9 >= next_tick*c["sampling"]:
            error = bias + rng.normal(size=6)*sigma
            if not gap or not gap[0] <= ms < gap[1]:
                queue.append((ms, ms+c["delay"], load+error))
            next_tick += 1
        fresh = False
        while queue and queue[0][1] <= ms+1e-9:
            sample_ms, arrival_ms, measured = queue.popleft()
            fresh = True
        if ms-arrival_ms >= c["sampling"]+design.step_ms-1e-9 and not fresh:
            measured = np.full(6, np.nan)
        q[k] = s.data.qpos
        contacts = s.history[-1][-1]
        for j in sorted(s.released-released):
            events.append([ms, design.parts[j].name+" 释放"])
        released = s.released.copy()
        active = axis >= 0 and ms >= 1000*c["control_start"] and i not in released
        mj.mj_objectVelocity(s.model, s.data, mj.mjtObj.mjOBJ_XBODY, b, velocity, 0)
        samples[k] = (ms*.001, *(point*1000), *load, *measured, sample_ms, arrival_ms,
                      len(s.points), sum(v[3] for v in contacts.values()), trim, *s.data.xquat[b],
                      *s.origin*1000, float(active), float(i in released), *velocity)
        if c["force_limit"] and s.norm >= c["force_limit"]:
            reason = "合力超限"
            break
        if c["moment_limit"] and np.linalg.norm(load[3:]) >= c["moment_limit"]:
            reason = "力矩超限"
            break
        if k == steps:
            break
        # Hold the previous trim if a measurement is missing. Only the next
        # step can use information that arrived at the current instant.
        if active and np.isfinite(measured[axis]):
            trim = float(np.clip(trim+c["gain"]*(measured[axis]-c["target"])*s.dt,
                                 -c["stroke"], c["stroke"]))
            s.drives[i].trim[axis] = trim*.001
        s.advance()
    samples = samples[:k+1]
    t, w = samples[:, 0], samples[:, 4:10]
    channels = wrench_channels(w, samples[:, 10:16])
    channels.update(zip(("x_mm", "y_mm", "z_mm"), samples[:, 1:4].T))
    channels.update(zip(("sample_ms", "arrival_ms", "contacts", "normal_sum_N", "trim_mm",
                         "qw", "qx", "qy", "qz", "origin_x_mm", "origin_y_mm", "origin_z_mm",
                         "feedback", "released"), samples[:, 16:30].T))
    # Rotate at acquisition time, never at receipt: a moving tool may have
    # changed orientation during the sensor delay.
    axes = Rotation.from_quat(samples[:, [22, 23, 24, 21]]).inv()
    local_load = np.column_stack((axes.apply(w[:, :3]), axes.apply(w[:, 3:])))
    channels.update(zip(("local_"+name for name in FORCE), local_load.T))
    mask = np.isfinite(samples[:, 10])
    received = np.full_like(w, np.nan)
    if np.any(mask):
        indices = np.rint(channels["sample_ms"][mask]/design.step_ms).astype(int)
        received[mask, :3] = axes[indices].apply(samples[mask, 10:13])
        received[mask, 3:] = axes[indices].apply(samples[mask, 13:16])
    channels.update(zip(("obs_local_"+name for name in FORCE), received.T))
    omega = samples[:, 30:33]
    speed = samples[:, 33:36]+np.cross(omega, (samples[:, 1:4]-samples[:, 25:28])*.001)
    channels.update(zip(("v"+a+"_mm_s" for a in "xyz"), (speed*1000).T))
    channels.update(zip(("w"+a+"_deg_s" for a in "xyz"), np.degrees(omega).T))
    channels["power_W"] = np.sum(w[:, :3]*speed+w[:, 3:]*omega, axis=1)
    data = dict(reason=reason, value=value, seed=seed, time_s=t[-1], peak_n=s.peak,
                impulse_ns=np.trapz(channels["norm_N"], t),
                peak_normal_n=max(channels["normal_sum_N"]), final_z_mm=channels["origin_z_mm"][-1],
                mass_kg=s.model.body_mass[b], contact_work_J=np.trapz(channels["power_W"], t))
    for name, impulse in zip("xyz", np.trapz(w[:, :3], t, axis=0)):
        data["impulse_"+name+"_ns"] = impulse
    if axis >= 0:
        err = w[channels["feedback"] > 0, axis]-c["target"]
        data["rmse_n"] = np.sqrt(np.mean(err**2)) if len(err) else None
        channels["target_N"] = np.where(channels["feedback"] > 0, c["target"], np.nan)
        events.append([1000*c["control_start"], "开始修正"])
    if gap:
        events.extend([[gap[0], "断采"], [gap[1], "恢复采样"]])
    run.record(title, data, t, channels, qpos=q[:k+1], model=dict(kind="scene", value=value),
               events=[e for e in events if e[0] <= t[-1]*1000+1e-6])
