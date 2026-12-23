"""T43. Reconcile two pinned free-6d traces with their untimed stop notes, offline."""
import json
from math import atan2, cos, degrees, dist, hypot, isclose, isfinite, radians, sin
import re
from statistics import median

from .identify import checked
from .measurability import LEGACY, source
from .peg_dual import save
from .recheck import rows
from .records import ROOT, record_run

CONFIG = ROOT / "configs" / "hardware_log_audit.json"
LOGS = {"153058": "logs/sdu_6d_20261112_153058_64855.csv",
        "154440": "logs/sdu_6d_20261112_154440_66032.csv"}


def verify(cfg):
    if cfg["training"] is not False or cfg["action_release"] is not False:
        raise ValueError("read-only audit")
    old = json.loads(source(cfg, "measurability", "config.json").read_bytes())["history"]
    ref = {r["source"]: r for r in rows(source(cfg, "measurability", "tracking.csv"))}
    names = [name + suffix for name in LOGS.values() for suffix in ("", ".config.txt", ".stop.txt")]
    names += ["src/sdu_adapter.cpp", "docs/evidence/SDU_6d_20261112.md"]
    catalog = {name: old[name] for name in names}
    catalog.update(cfg["additional_sources"])
    for name, digest in catalog.items():
        checked(LEGACY / name, digest)
    return catalog, ref


def stop_note(text):
    # The two sidecars have no timestamp, pose or feedback key. Never append a CSV frame.
    lines = text.splitlines()
    if len(lines) != 2 or lines[0] != "mode=free-6d":
        raise ValueError("ambiguous stop note")
    reason = lines[1]
    record = dict(stop_record=reason, trigger_time_s=None, trigger_row=None,
                  trigger_sequence=None, root_cause="unknown", running_build="unverified")
    if reason == "Robot TCP tracking error exceeded 15 mm":
        return dict(record, stop_kind="position_exceeded", stop_limit_mm=15,
                    stop_timeout_s=None, stop_error_mm=None, stop_error_deg=None)
    match = re.fullmatch(r"6D controller did not catch held target within 2 s: "
                         r"position error=(\d+\.\d+) mm, rotation error=(\d+\.\d+) deg\. "
                         r"Check controller setpoints/joints in CSV\.", reason)
    if not match:
        raise ValueError("unrecognized stop note")
    return dict(record, stop_kind="hold_timeout", stop_limit_mm=None, stop_timeout_s=2,
                stop_error_mm=float(match[1]), stop_error_deg=float(match[2]))


def vector(r, prefix, fields):
    return tuple(float(r[f"{prefix}_{k}"]) for k in fields)


def pose(r, prefix):
    xyz = vector(r, prefix, ("x_mm", "y_mm", "z_mm"))
    if prefix == "controller":
        # Legacy pose_math.hpp, ZYZ in degrees. Do not subtract Euler angles.
        a, b, c = (radians(x)/2 for x in vector(r, prefix, ("a_deg", "b_deg", "c_deg")))
        q = (cos(b)*cos(a+c), -sin(b)*sin(a-c), sin(b)*cos(a-c), cos(b)*sin(a+c))
    else:
        q = vector(r, prefix, ("qw", "qx", "qy", "qz"))
    length = hypot(*q)
    if not 0.98 <= length <= 1.02:
        raise ValueError("invalid orientation")
    return xyz, tuple(x/length for x in q)


def difference(left, right):
    # Quaternion chord lengths remain accurate near zero. q and -q are equivalent.
    a, b = left[1], right[1]
    short, long = sorted((dist(a, b), dist(a, tuple(-v for v in b))))
    return dist(left[0], right[0]), degrees(4*atan2(short, long))


def hold_state(since, now, mm, deg):
    """Check the archived governor against visible rows only, using last_sent."""
    if since is None and (mm >= 5 or deg >= .7):
        return now, "enter"
    if since is not None:
        if mm <= 2 and deg <= .3:
            return None, "resume"
        if now - since > 2:
            return since, "timeout"
    return since, ""


def timeline(data, settings):
    if len(data) < 2 or settings["mode"] != "free-6d":
        raise ValueError("expected free-6d")
    extended = settings.get("tracking_governor") == "1"
    start = tuple(map(float, settings["start_tcp_mm_deg"].split()[:3]))
    last_target = last_feedback = seq = seq_time = since = None
    previous_s = 0.
    trace = []
    for i, r in enumerate(data, 1):
        if (r["mode"] != "free-6d" or ("robot_sequence" in r) != extended
                or not all(isfinite(float(v)) for k, v in r.items() if k != "mode")):
            raise ValueError(f"invalid record {i}")
        t, dt, skew = map(float, (r["time_s"], r["dt_s"], r["skew_ms"]))
        if dt <= 0 or t <= previous_s or abs(t - previous_s - dt) > 1e-8 or skew < 0:
            raise ValueError(f"invalid host clock {i}")
        target, actual = pose(r, "target"), pose(r, "actual")
        mm, deg = difference(target, actual)
        item = dict(row=i, time_s=t, dt_s=dt, skew_ms=skew, state=r["state"], safety=r["safety"],
                    access=r["access"], host_from_start_mm=dist(target[0], start),
                    actual_from_start_mm=dist(actual[0], start), host_actual_mm=mm, host_actual_deg=deg)
        if extended:
            controller = pose(r, "controller")
            number = int(r["robot_sequence"])
            joints = tuple(f"j{j}_deg" for j in range(1, 7))
            joint_delta = [abs(x-y) for x, y in zip(vector(r, "controller", joints),
                                                    vector(r, "actual", joints))]
            feedback = (actual, controller, vector(r, "actual", joints), vector(r, "controller", joints),
                        vector(r, "feedback_task_velocity", range(1, 7)))
            repeat = number == seq
            if seq is not None and (number < seq or (repeat and feedback != last_feedback)):
                raise ValueError(f"inconsistent callback {i}")
            gap = None
            if not repeat:
                gap = t - seq_time if seq_time is not None else None
                seq_time = t
            prev_mm = prev_deg = None
            event = ""
            if last_target is not None:
                prev_mm, prev_deg = difference(last_target, actual)
                since, event = hold_state(since, t, prev_mm, prev_deg)
            if (r["tracking_hold"] != str(int(since is not None)) or event == "timeout"
                    or (since is not None and target != last_target)):
                raise ValueError(f"inconsistent hold {i}")
            item.update(robot_sequence=number, repeat=None if seq is None else repeat,
                        seq_gap_s=gap, tracking_hold=int(r["tracking_hold"]), transition=event,
                        hold_elapsed_s=t-since if since is not None else None,
                        prior_host_actual_mm=prev_mm, prior_host_actual_deg=prev_deg,
                        host_xyz_changed=last_target is not None and target[0] != last_target[0],
                        controller_from_start_mm=dist(controller[0], start),
                        max_joint_delta_deg=max(joint_delta),
                        recorded_mm=float(r["tracking_error_mm"]),
                        recorded_deg=float(r["rotation_tracking_error_deg"]))
            item["controller_actual_mm"], item["controller_actual_deg"] = difference(controller, actual)
            item["host_controller_mm"], item["host_controller_deg"] = difference(target, controller)
            seq, last_feedback = number, feedback
        # Preserve original pose units and precision. 'target' is the host command.
        item.update({k: v for k, v in r.items() if k.startswith(("target_", "actual_", "controller_"))})
        trace.append(item)
        last_target, previous_s = target, t
    return trace


def summarize(name, trace, settings, stop):
    last = trace[-1]
    extended = "robot_sequence" in last
    if extended != (stop["stop_kind"] == "hold_timeout"):
        raise ValueError("wrong sidecar for this trace")
    gaps = [r["seq_gap_s"] for r in trace if r.get("seq_gap_s") is not None]
    peak = max(trace, key=lambda r: r["host_actual_mm"])
    result = dict(source=name, rows=len(trace), first_s=trace[0]["time_s"], last_s=last["time_s"],
                  median_row_s=median(r["dt_s"] for r in trace[1:]),
                  max_host_skew_ms=max(r["skew_ms"] for r in trace),
                  last_mm=last["host_actual_mm"], last_deg=last["host_actual_deg"],
                  max_mm=peak["host_actual_mm"], peak_row=peak["row"],
                  max_deg=max(r["host_actual_deg"] for r in trace),
                  last_host_from_start_mm=last["host_from_start_mm"],
                  last_actual_from_start_mm=last["actual_from_start_mm"],
                  sensor_to_tcp_m=settings["sensor_to_tcp_m"].strip(), **stop)
    if not extended and peak["host_actual_mm"] > stop["stop_limit_mm"]:
        raise ValueError("unexpected visible threshold crossing")
    if extended:
        if not last["tracking_hold"]:
            raise ValueError("expected a final visible hold")
        result.update(first_seq=trace[0]["robot_sequence"], last_seq=last["robot_sequence"],
                      repeated_seq=sum(r["repeat"] is True for r in trace),
                      repeats_with_host_xyz_change=sum(r["repeat"] is True and r["host_xyz_changed"] for r in trace),
                      seq_changes=len(gaps), median_update_s=median(gaps) if gaps else None,
                      hold_rows=sum(r["tracking_hold"] for r in trace),
                      hold_entries=sum(r["transition"] == "enter" for r in trace),
                      resumes=sum(r["transition"] == "resume" for r in trace),
                      last_visible_hold_s=last["hold_elapsed_s"],
                      max_record_delta_mm=max(abs(r["host_actual_mm"]-r["recorded_mm"]) for r in trace),
                      max_record_delta_deg=max(abs(r["host_actual_deg"]-r["recorded_deg"]) for r in trace))
        result["peak_joint_delta_deg"] = max(r["max_joint_delta_deg"] for r in trace)
        for field in ("controller_actual_mm", "controller_actual_deg", "host_controller_mm",
                      "host_controller_deg"):
            result[f"last_{field}"] = last[field]
            result[f"peak_{field}"] = max(r[field] for r in trace)
    return result


def milestones(tag, trace, stop):
    peak = max(trace, key=lambda r: r["host_actual_mm"])
    skew = max(trace, key=lambda r: r["skew_ms"])
    for i, r in enumerate(trace):
        for label, condition in (("first", i == 0), ("max_skew", r is skew), ("peak", r is peak),
                                 ("before_hold", i+1 < len(trace) and trace[i+1].get("transition") == "enter"),
                                 ("hold_enter", r.get("transition") == "enter"),
                                 ("hold_last", r.get("tracking_hold") and
                                  (i+1 == len(trace) or not trace[i+1]["tracking_hold"])),
                                 ("resume", r.get("transition") == "resume"), ("last", i+1 == len(trace))):
            if condition:
                fields = ("row", "time_s", "robot_sequence", "tracking_hold", "hold_elapsed_s",
                          "prior_host_actual_mm", "prior_host_actual_deg", "host_actual_mm",
                          "host_actual_deg", "host_controller_mm", "controller_actual_mm", "skew_ms")
                yield dict(log=tag, source="csv", event=label, **{k: r.get(k) for k in fields})
    yield dict(log=tag, source="stop.txt", event=stop["stop_kind"], stop_record=stop["stop_record"],
               stop_error_mm=stop["stop_error_mm"], stop_error_deg=stop["stop_error_deg"])


def run():
    with record_run("hardware_log_audit", CONFIG) as rec:
        catalog, refs = verify(rec.parameters)
        save(rec.path/"inventory.csv", [dict(path=k, sha256=v) for k, v in catalog.items()])
        audit, events = [], []
        for tag, name in LOGS.items():
            settings = dict(line.split("=", 1) for line in
                            (LEGACY/(name+".config.txt")).read_text().splitlines() if line)
            stop = stop_note((LEGACY/(name+".stop.txt")).read_text())
            trace = timeline(rows(LEGACY/name), settings)
            result = summarize(name, trace, settings, stop)
            ref = refs[name]
            if (len(trace) != int(ref["rows"]) or str(result.get("repeated_seq", "")) != ref["repeated_sequence"]
                    or not isclose(result["median_row_s"], float(ref["median_row_s"]), abs_tol=1e-9)
                    or (ref["median_update_s"] and not isclose(result["median_update_s"],
                                                               float(ref["median_update_s"]), abs_tol=1e-9))
                    or not isclose(result["last_mm"], 1000*float(ref["last_error_m"]), abs_tol=1e-9)
                    or not isclose(result["max_mm"], 1000*float(ref["max_error_m"]), abs_tol=1e-9)):
                raise ValueError("T32e tracking mismatch")
            save(rec.path/f"timeline_{tag}.csv", trace)
            audit.append(result)
            events.extend(milestones(tag, trace, stop))
        save(rec.path/"hardware_log_audit.csv", audit)
        save(rec.path/"milestones.csv", events)
        rec.summary.update(verified=len(catalog), rows=sum(r["rows"] for r in audit),
                           stops=[r["stop_kind"] for r in audit],
                           visible_trigger_frames=sum(r["trigger_row"] is not None for r in audit),
                           unknown_causes=sum(r["root_cause"] == "unknown" for r in audit),
                           training=False, action_release=False)
    return rec.path


if __name__ == "__main__":
    print(run())
