"""Task-frame simulated sensors. Integer physics ticks on one simulation clock."""
from copy import deepcopy
import math

import numpy as np

from .frames import insertion_frame, measure_insertion, _vec3
from .wrench import peg_loads

CHANNELS = ("vision", "wrist", "pose")


def ticks(seconds, dt):
    steps = round(seconds / dt)
    if seconds < 0 or not math.isclose(steps * dt, seconds, rel_tol=0, abs_tol=1e-12):
        raise ValueError("Sensor times must align with physics steps")
    return steps


def _admit(frames, msg, step, count, period):
    """Insert one arrival in sampling order, or return its rejection reason."""
    received = msg["received"]
    if type(received) is not int or received < 0:
        return "clock_jump"
    if received > step:
        return "not_received"
    sampled = msg["sampled"]
    if type(sampled) is int and sampled > step:
        return "future_sample"
    # Only the standalone hand examples may omit clock and sequence headers.
    clock = msg.get("clock") if period is not None else msg.get("clock", "simulation")
    if clock != "simulation":
        return "wrong_clock"
    if type(sampled) is not int or not 0 <= sampled <= received:
        return "clock_jump"
    if msg.get("channel") in ("wrist", "pose") and sampled == received:
        return "same_step_feedback"
    seq = msg.get("seq") if period is not None else msg.get("seq", sampled)
    if type(seq) is not int or seq < 0:
        return "bad_sequence"
    if any(seq == old.get("seq", old["sampled"]) for old in frames):
        return "duplicate"
    if period is not None and sampled != seq * period:
        return "clock_jump"
    if not msg["valid"]:
        return "invalid"
    # Late delivery is allowed, but sequence and sampling order must agree.
    if period is None:
        for old in frames:
            other = old.get("seq", old["sampled"])
            if (seq - other) * (sampled - old["sampled"]) <= 0:
                return "clock_jump"
    if len(frames) == count and sampled < frames[0]["sampled"]:
        return "outside_history"
    frames.append(msg)
    frames.sort(key=lambda m: m["sampled"])
    del frames[:-count]
    return None


def _window(messages, step, count, period):
    """First valid arrival wins each sequence. Keep the newest distinct samples."""
    if type(count) is not int or count < 1:
        raise ValueError("Expected a positive history length")

    def arrival(msg):
        return msg["received"] if type(msg["received"]) is int else -1

    frames, invalid = [], None
    for msg in sorted(messages, key=arrival):
        reason = _admit(frames, msg, step, count, period)
        if reason not in (None, "not_received", "future_sample"):
            invalid = msg
    return frames, invalid


def select(messages, step, max_age, count=1, *, period=None):
    """Hold a fresh latest frame. Older real samples may span a longer window."""
    frames, invalid = _window(messages, step, count, period)
    if not frames:
        return [], "invalid" if invalid else "waiting"
    if step - frames[-1]["sampled"] > max_age:
        return [], "expired"
    return deepcopy(frames), "ok" if len(frames) == count else "short_history"


class Sensors:
    """Attach to TrackingRun via observe_solve. Records survive Snapshot.restore."""

    def __init__(self, run, config=None, *, on_receive=None, on_raw_wrist=None):
        self.on_receive = on_receive
        self.on_raw_wrist = on_raw_wrist
        self.dt = run.model.opt.timestep
        self.frame = insertion_frame()
        self.seed = run.cfg["seed"]
        if "sensors" not in run.records:
            if config is None or run.step:
                raise ValueError("Start sensors at reset or restore their saved state")
            run.records["sensors"] = dict(config=deepcopy(config), pending=[], invalid={},
                delivered={k: [] for k in CHANNELS}, previous_cmd=None, filtered=None, next_step=0)
        self.state = run.records["sensors"]
        self.cfg = self.state["config"]
        if config is not None and self.cfg != config:
            raise ValueError("Cannot change sensor settings during a trajectory")
        self.period, self.delay, self.age = {}, {}, {}
        for name in CHANNELS:
            cfg = self.cfg[name]
            self.period[name] = ticks(cfg["period_s"], self.dt)
            self.delay[name] = ticks(cfg["delay_s"], self.dt)
            self.age[name] = ticks(cfg["max_age_s"], self.dt)
            if not self.period[name] or (name != "vision" and not self.delay[name]):
                raise ValueError("Need positive periods and at least one step for solved feedback")
        w, v = self.cfg["wrist"], self.cfg["vision"]
        self.history = w["history"]
        if type(self.history) is not int or self.history < 1 or not 0 < w["alpha"] <= 1:
            raise ValueError("Invalid wrist history or filter coefficient")
        for key in ("noise_std", "bias"):
            values = np.asarray(w[key], dtype=float)
            if values.shape != (6,) or not np.isfinite(values).all():
                raise ValueError("Expected six finite wrist parameters")
        _vec3(v["registration_m"])
        scales = [*w["noise_std"], *_vec3(v["half_width_m"]), v["noise_std_m"],
                  v["axis_noise_std_rad"], v["half_angle_rad"]]
        if not np.isfinite(scales).all() or min(scales) < 0:
            raise ValueError("Uncertainties must be finite and nonnegative")
        # A T18 checkpoint may still have occlusions in the delivered queues.
        if "invalid" not in self.state:
            self.state["invalid"] = {}
            for name, buf in self.state["delivered"].items():
                frames, invalid = _window(buf, self.state["next_step"] - 1,
                                          self._count(name), self.period[name])
                self.state["delivered"][name] = frames
                if not frames and invalid:
                    self.state["invalid"][name] = invalid

    def _count(self, name):
        return self.history if name == "wrist" else 1

    def _vision(self, row, seq):
        v = self.cfg["vision"]
        if seq in v["occluded_seq"]:
            return None
        rng = np.random.default_rng([self.seed, 0, seq])
        center = [row[a+"_m"] for a in "xyz"]
        tip = self.frame.point_to_task(measure_insertion(center).tip_world_m)
        # Four independent estimates of the same tip. Scatter is observable.
        points = tip + v["registration_m"] + rng.normal(0, 2*v["noise_std_m"], (4, 3))
        mean = points.mean(axis=0)
        axis = np.r_[rng.normal(0, v["axis_noise_std_rad"], 2), 1.]
        return dict(tip_m=mean.tolist(), axis=(axis/np.linalg.norm(axis)).tolist(),
                    residual_m=float(np.sqrt(np.mean(np.sum((points-mean)**2, axis=1)))),
                    half_width_m=list(v["half_width_m"]), half_angle_rad=v["half_angle_rad"])

    def _wrist(self, model, data, seq):
        cfg = self.cfg["wrist"]
        load = peg_loads(model, data)[3].task(self.frame)
        rng = np.random.default_rng([self.seed, 1, seq])
        measured = np.r_[load.force, load.moment] + cfg["bias"] + rng.normal(0, cfg["noise_std"])
        if self.on_raw_wrist is not None:
            self.on_raw_wrist(seq, measured.tolist())
        prev = self.state["filtered"]
        if prev is not None:
            measured = cfg["alpha"]*measured + (1-cfg["alpha"])*np.array(prev)
        self.state["filtered"] = measured.tolist()
        return dict(wrench=measured.tolist())

    def _pose(self, row):
        # row is the pre-integration sample. data.qpos has already advanced.
        def point(prefix):
            return self.frame.point_to_task([row[prefix+a+"_m"] for a in "xyz"])
        pos, ref = point(""), point("ref_")
        vel = self.frame.vector_to_task([row["v"+a+"_m_s"] for a in "xyz"])
        return dict(center_m=pos.tolist(), velocity_m_s=vel.tolist(), reference_m=ref.tolist(),
                    previous_cmd_m=self.state["previous_cmd"], error_m=(pos-ref).tolist())

    def __call__(self, model, data, row):
        step = row["step"]
        state = self.state
        if type(step) is not int or step != state["next_step"]:
            raise ValueError("Missing or repeated physics step")
        state["next_step"] += 1
        for name in CHANNELS:
            seq, remainder = divmod(step, self.period[name])
            if remainder:
                continue
            if name == "vision":
                value = self._vision(row, seq)
            elif name == "wrist":
                value = self._wrist(model, data, seq)
            else:
                value = self._pose(row)
            state["pending"].append(dict(channel=name, clock="simulation", seq=seq,
                sampled=step, received=step+self.delay[name], valid=value is not None, value=value))
        if row["command_update"]:
            cmd = [row["cmd_"+a+"_m"] for a in "xyz"]
            state["previous_cmd"] = self.frame.point_to_task(cmd).tolist()
        pending = []
        for msg in state["pending"]:
            if type(msg["received"]) is int and msg["received"] > step:
                pending.append(msg)
                continue
            name = msg["channel"]
            buf = state["delivered"][name]
            if msg["received"] != step:
                # A newly injected, backdated packet cannot precede a real arrival.
                reason = "clock_jump"
            else:
                reason = _admit(buf, msg, step, self._count(name), self.period[name])
            if buf:
                state["invalid"].pop(name, None)
            elif reason != "future_sample":
                state["invalid"][name] = msg
            if self.on_receive is not None:
                self.on_receive(step, msg, reason)
        state["pending"] = pending

    def observation(self):
        step = self.state["next_step"] - 1
        result = dict(step=step, time_s=step*self.dt)
        times = []
        for name in CHANNELS:
            frames, status = select(self.state["delivered"][name], step, self.age[name],
                                    self._count(name), period=self.period[name])
            if status == "waiting" and name in self.state["invalid"]:
                status = "invalid"
            age = None
            if frames:
                times.append(frames[-1]["sampled"])
                age = (step-times[-1])*self.dt
            result[name] = dict(status=status, age_s=age, frames=frames)
        result["skew_s"] = (max(times)-min(times))*self.dt if len(times)==3 else None
        return result
