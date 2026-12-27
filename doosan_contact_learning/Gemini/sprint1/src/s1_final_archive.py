"""Create paired evidence. Reuse A6 only after exact replay of the selected path."""
from functools import lru_cache
from hashlib import sha256
import json
from time import perf_counter_ns

import numpy as np

from .a2_geometry import Fixture, endpoints
from .a4_evidence import group, write_csv
from .a4_protocol import ENDPOINTS
from .a5_protocol import read
from .a6_evidence import load as a6_load
from .a6_gsp import BLIND, F2, M4, PRIOR, EXIT
from .a6_protocol import OUT as A6, jobs as old_jobs, key as old_key, setup as old_setup, checksum
from .a6_set_carving import Reading, Vision
from .run_a2 import cohort
from .s1_final_policy import Controller, METHODS, PG, RIGID, probability
from .s1_final_run import OUT, LOCAL, initial_pose, jobs, key, setup

SCORE = ("stop", "release_step", "steps", "tol_out_mm", "min_outer_margin_mm", "pre_mm",
         "post_mm", "min_floor_N", "side_peak_N", "slip_mm", "depth_error_mm",
         "peak_force_N", "peak_moment_Nm", "trajectory", "time_ms", *ENDPOINTS)
STRICT = F2+"_strict"


def digest(x):
    return sha256(np.asarray(x, dtype="<f8").tobytes()).hexdigest()


def replay(v, method, probes, action, decision):
    """Replay only arrived readings. Return individual decision times in ms."""
    t = perf_counter_ns()
    controller = Controller(v, method)
    d = controller.start()
    times = [(perf_counter_ns()-t)/1e6]
    stopped = False
    for i, obs in enumerate(probes):
        if (d.status != "probe" or tuple(d.action) != tuple(obs[:3]) or
                np.hypot(*obs[:2]) > 8.000001 or abs(obs[2]) > 10 or i >= 4):
            raise ValueError("probe path mismatch")
        if obs[5] == 0:
            stopped = True
            break
        if obs[4]-obs[3] != 2 or obs[5] not in (1, 30) or len(obs) != 13:
            raise ValueError("observation chronology")
        signal = Reading(obs[6], tuple(obs[7:]))
        t = perf_counter_ns()
        d = controller.observe(d, signal)
        times.append((perf_counter_ns()-t)/1e6)
    if (tuple(d.action) != tuple(action) or decision != ("probe_stop" if stopped else d.status)
            or np.hypot(*action[:2]) > 8.000001 or abs(action[2]) > 10):
        raise ValueError("final command mismatch")
    return controller.route, times


def archive():
    for name, digest0 in read(A6/"metrics.json")["sha256"].items():
        if sha256((A6/name).read_bytes()).hexdigest() != digest0:
            raise ValueError("A6 digest")
    data = group(a6_load("summary.csv"), "case", "method")
    trace = group(a6_load("probe_trace.csv"), "case", "method")
    for j in old_jobs():
        root, noise, v, _ = old_setup(j)
        prefix, case = checksum(root), old_key(j)
        branches = {}
        for m in (*METHODS[:-1], F2):
            r, = data[case, m]
            if (tuple(r["camera_"+k] for k in ("x", "y", "yaw")) != v.camera
                    or prefix != r["prefix"] or v.fixture.key != r["fixture"]
                    or (r["radius"], r["angle"], r["bevel"]) != (v.radius, v.yaw_error, v.bevel)):
                raise ValueError("A6 observation or common prefix changed")
            probes = [[s[k] for k in ("ux", "uy", "phi", "sample", "fork", "count", "z_mm",
                                      "fx", "fy", "fz", "mx", "my", "mz")]
                      for s in trace[case, m][1:]]
            branches[m] = dict(r, probes=probes, action=[r["ux"], r["uy"], r["phi"]])
        # No endpoint is consulted in choosing the A6 trajectory.
        pg = Controller(v)
        pg.start()
        source = {1: F2, 2: M4, 3: BLIND}[pg.route["tier"]]
        branches[PG] = dict(branches[source], method=PG, route=pg.route)
        yield case, j[0], v, cohort(j[1])[0][j[2]], prefix, digest(noise), branches


def held():
    for j in jobs():
        raw = read(LOCAL/(key(j)+".json"))
        root, noise, v = setup(j)
        if (tuple(raw["camera"]) != v.camera or raw["prefix"] != checksum(root)
                or raw["noise"] != digest(noise)):
            raise ValueError("held-out branch point")
        branches = {b["method"]: b for b in raw["branches"]}
        if len(raw["branches"]) != len(METHODS) or tuple(branches) != METHODS:
            raise ValueError("held-out arms")
        yield key(j), j[0], v, initial_pose(j), raw["prefix"], raw["noise"], branches


@lru_cache(None)
def sensitivity(f, bevel, radius, angle):
    return dict(p_hit_32=probability(f, bevel, radius, angle, polygon=True),
                p_hit_fine=probability(f, bevel, radius, angle, step=.0625))


def vision(a):
    return Vision(Fixture(a["shape"], None, a["c_out_mm"]), a["bevel"],
                  tuple(a["camera_"+k] for k in ("x", "y", "yaw")), a["radius"], a["angle"])


def publish_case(dataset, case, mode, v, pose, prefix, noise, branches):
    audit = dict(case=case, dataset=dataset, mode=mode, shape=v.fixture.name,
                 c_out_mm=v.fixture.outer, bevel=v.bevel, radius=v.radius, angle=v.yaw_error,
                 camera_x=v.camera[0], camera_y=v.camera[1], camera_yaw=v.camera[2],
                 pose_hash=digest(pose), prefix=prefix, noise_hash=noise)
    result = []
    for m, r in branches.items():
        if m != F2:
            route, times = replay(v, m, r["probes"], r["action"], r["decision"])
            if m == PG:
                if route != r["route"]:
                    raise ValueError("route changed")
                audit.update(route)
        else:
            times = []
        info = {k:r.get(k) for k in SCORE}
        info["stop"] = info["stop"] or None
        result.append(dict(case=case, dataset=dataset, mode=mode, shape=v.fixture.name,
                           method=m, decision=r["decision"], probes_used=len(r["probes"]),
                           ux=r["action"][0], uy=r["action"][1], phi=r["action"][2],
                           probes=json.dumps(r["probes"], separators=(",", ":")),
                           serial_ms=json.dumps(times), c_out_mm=v.fixture.outer,
                           c_in_mm=None, min_post_margin_mm=None, load=info["stop"] == "load", **info))
    rigid = Controller(v, RIGID)
    start = rigid.start()
    audit.update({"rigid_"+k: rigid.route[k] for k in ("tier", "phase_II", "margin")})
    audit.update(sensitivity(v.fixture, v.bevel, v.radius, v.yaw_error))
    source = {1:PRIOR, 2:M4, 3:BLIND}[rigid.route["tier"]]
    ref = branches[source]
    if start.status == "phase_II":
        if tuple(start.action) != tuple(ref["action"]) or ref["probes"]:
            raise ValueError("rigid certificate mismatch")
    else:
        replay(v, RIGID, ref["probes"], ref["action"], ref["decision"])
    audit.update(rigid_source=source, rigid_trajectory=ref["trajectory"])
    source = {1:F2 if dataset == "A" else PG, 2:M4, 3:BLIND}[audit["tier"]]
    if any(branches[source].get(k) != branches[PG].get(k) for k in ("probes", "action", "decision", *SCORE)):
        raise ValueError("selected branch mismatch")
    audit.update(source=source, trajectory=branches[PG]["trajectory"])
    return audit, result


def publish():
    rows, audit = [], []
    OUT.mkdir(parents=True, exist_ok=True)
    for dataset, cases in (("A", archive()), ("B", held())):
        for i, data in enumerate(cases, 1):
            route, block = publish_case(dataset, *data)
            rows.extend(block)
            audit.append(route)
            if i%32 == 0:
                print("serial replay", dataset, i, flush=True)
    write_csv(OUT/"summary.csv", rows)
    write_csv(OUT/"routing_audit.csv", audit)


if __name__ == "__main__":
    publish()
