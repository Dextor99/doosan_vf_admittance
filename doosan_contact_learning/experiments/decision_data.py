"""V1 observation adapter. Only the projected sensor values cross the policy boundary."""
import csv
from copy import deepcopy
import json
import math
from pathlib import Path

from contact_sim.frames import SI_UNITS, validate_units
from contact_sim.sensors import CHANNELS, select, ticks
from .records import ROOT, _sha256, _unique_keys

FIELDS = {
    "vision": {"tip_m": 3, "axis": 3, "half_width_m": 3, "half_angle_rad": 0, "residual_m": 0},
    "wrist": {"wrench": 6},
    "pose": {"center_m": 3, "velocity_m_s": 3, "reference_m": 3, "previous_cmd_m": 3, "error_m": 3},
}
FRAMES = {"peg": ("peg_task", "peg_upper_end"), "surface": ("surface_local", "tool_wrist"),
          "placement": ("slot_local", "part_wrist")}
HEADER = {"channel", "clock", "seq", "sampled", "received", "valid", "value"}


def require(ok, detail):
    if not ok:
        raise ValueError(detail)


def value_for(name, value):
    fields = FIELDS[name]
    require(isinstance(value, dict) and value.keys() == fields.keys(), f"{name} value whitelist")
    for key, size in fields.items():
        vector = value[key] if size else [value[key]]
        require(isinstance(vector, list) and len(vector) == (size or 1) and all(
            type(x) in (int, float) and math.isfinite(x) for x in vector), f"{name}.{key}")
    if name == "vision":
        require(math.isclose(math.hypot(*value["axis"]), 1., abs_tol=1e-9) and
                min(value["half_width_m"]) >= 0 and value["residual_m"] >= 0 and
                0 <= value["half_angle_rad"] <= math.pi, "vision direction or uncertainty")
    if name == "pose":
        error = [a-b for a, b in zip(value["center_m"], value["reference_m"])]
        require(all(math.isclose(x, y, rel_tol=0, abs_tol=1e-12)
                    for x, y in zip(error, value["error_m"])), "pose.error_m")
    return {key: value[key] for key in fields}


def project(messages, step, dt, limits, *, selected=False):
    """Select from a stream, or strictly verify an already selected decision slice."""
    require(type(step) is int and step >= 0 and math.isfinite(dt) and dt > 0, "decision clock")
    if selected:
        require(set(messages) == set(CHANNELS), "unknown channels")
    visible, latest = {}, []
    for name in CHANNELS:
        stream = messages[name]
        if selected:
            for m in stream:
                require(set(m) == HEADER and m["channel"] == name and m["clock"] == "simulation"
                        and type(m["seq"]) is int and m["valid"] is True, f"{name} header")
                require(type(m["sampled"]) is int and type(m["received"]) is int
                        and 0 <= m["sampled"] <= m["received"] <= step, f"{name} future/clock")
        cfg = limits[name]
        count = cfg.get("history", 1)
        period = ticks(cfg["period_s"], dt) if "period_s" in cfg else None
        used, status = select(stream, step, ticks(cfg["max_age_s"], dt), count, period=period)
        if selected:
            require(status == "ok" and used == stream, f"{name} invalid history or {status}")
        if status != "ok":
            return None
        require(all(m["valid"] is True and m["channel"] == name and m["clock"] == "simulation"
                    for m in used), f"{name} invalid source")
        values = [value_for(name, m["value"]) for m in used]
        last = used[-1]["sampled"]
        latest.append(last)
        visible[name] = dict(age_s=(step-last)*dt, values=values)
        if name == "wrist":
            visible[name].update(relative_s=[(m["sampled"]-step)*dt for m in used],
                                 span_s=(last-used[0]["sampled"])*dt)
    visible["skew_s"] = (max(latest)-min(latest))*dt
    return visible


def archive(row):
    run_id = row["source_run_id"]
    require(Path(run_id).name == run_id and run_id not in ("", ".."), "bad source ID")
    path = ROOT/"outputs"/"sensors"/run_id
    meta = json.loads((path/"manifest.json").read_bytes())
    require(meta["stage"] == "sensors" and meta["status"] == "completed" and
            meta["run_id"] == run_id and row["task_id"] == "peg", "wrong source")
    sources = {}
    for name in ("config.json", "observations.jsonl", "timing_audit.csv"):
        sources[name] = _sha256(path/name)
        require(sources[name] == meta["artifact_sha256"][name], f"source digest {name}")
    cfg = json.loads((path/"config.json").read_bytes())
    motion = cfg["plant"]["motion"]
    validate_units(motion["units"])
    dt, step = motion["physics_dt_s"], row["decision_step"]
    with (path/"observations.jsonl").open() as stream:
        matches = [(i, obs) for i, line in enumerate(stream, 1)
                   if (obs := json.loads(line, object_pairs_hook=_unique_keys))["step"] == step]
    require(len(matches) == 1, "missing or duplicate source decision")
    line, obs = matches[0]
    frames = {k: obs[k]["frames"] for k in CHANNELS}
    with (path/"timing_audit.csv").open(newline="") as stream:
        used = [r for r in csv.DictReader(stream) if r["used_step"] == str(step)]
    audit = sorted((r["channel"], int(r["seq"]), int(r["sampled"]), int(r["received"]),
                    r["clock"], r["valid"], r["decision_step"], r["reason"]) for r in used)
    expected = sorted((k, m["seq"], m["sampled"], m["received"], m["clock"], "True", str(step), "")
                      for k in CHANNELS for m in frames[k])
    require(audit == expected, f"observations.jsonl:{line} audit mismatch")
    visible = project(frames, step, dt, cfg["sensors"], selected=True)
    require(obs["time_s"] == step*dt and obs["skew_s"] == visible["skew_s"] and all(
        obs[k]["status"] == "ok" and visible[k]["age_s"] == obs[k]["age_s"] for k in CHANNELS),
        f"observations.jsonl:{line} age or skew")
    limits = {k: {field: cfg["sensors"][k][field] for field in ("max_age_s", "period_s", "history")
                  if field in cfg["sensors"][k]} for k in CHANNELS}
    return frames, dt, limits, line, sources


def fixture(row):
    """Two hand-authored interface examples, with a single wrist reading each."""
    data = deepcopy(row["fixture"])
    point, ref = data["center"], data["reference"]
    values = dict(vision=dict(tip_m=data["point"], axis=[0, 0, 1], residual_m=0.,
                              half_width_m=[.0001]*3, half_angle_rad=.01),
                  wrist=dict(wrench=data["wrench"]),
                  pose=dict(center_m=point, reference_m=ref, velocity_m_s=[0]*3,
                            previous_cmd_m=ref, error_m=[x-y for x, y in zip(point, ref)]))
    frames = {k: [dict(channel=k, clock="simulation", seq=0, sampled=t, received=r,
                       valid=True, value=values[k])]
              for k, t, r in (("vision", 70, 90), ("wrist", 96, 100), ("pose", 96, 98))}
    limits = {k: dict(max_age_s=age) for k, age in zip(CHANNELS, (.030, .010, .012))}
    return frames, .001, limits, None, {}


def sample(row):
    if row["source_kind"] == "sensors":
        frames, dt, limits, line, sources = archive(row)
    elif row["source_kind"] == "synthetic_fixture":
        frames, dt, limits, line, sources = fixture(row)
    else:
        raise ValueError("Unsupported data source for T21")
    step = row["decision_step"]
    frame, point = FRAMES[row["task_id"]]
    data = dict(decision_id=f"d{step}", decision_step=step, dt_s=dt, decision_s=step*dt,
                units_json=dict(SI_UNITS), frame=frame, reference_point=point,
                clock_map="simulation_ticks_v1", frames_json=frames,
                visible_json=project(frames, step, dt, limits, selected=True))
    return data, line, sources, limits
