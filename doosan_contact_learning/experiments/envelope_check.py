"""R1. Independent geometric reference and regression checks of frozen T25."""
import csv
import json
from itertools import product
from math import pi, radians

import numpy as np

from policy.envelope import Bounds, Envelope, Prediction, Uncertainty, assess, peg_predictions
from policy.load_model import TIMES
from . import envelope as replay
from .identify import checked
from .peg_dual import save
from .records import ROOT, record_run

CONFIG = ROOT/"configs"/"envelope_check.json"
Z = (0, 0, 1)
ZERO = (0, 0, 0)
FIXED = Uncertainty(Z, ZERO, 0, 0)
LIMITS = Bounds(-1, 1, 1, -.01, .01, .01)


def grid(load, column=ZERO, radius=0, mode="m"):
    c = np.zeros((6, 3))
    c[:3, 0] = column
    return [Prediction(mode, t, np.asarray(load), c, radius, 0.) for t in TIMES]


def directions(axis, angle, cfg):
    n = np.asarray(axis)/np.linalg.norm(axis)
    x = np.cross(n, np.eye(3)[np.argmin(abs(n))])
    x /= np.linalg.norm(x)
    az = np.arange(cfg["azimuth_count"])*2*pi/cfg["azimuth_count"]
    ring = np.outer(np.cos(az), x) + np.outer(np.sin(az), np.cross(n, x))
    polar = np.linspace(0., angle, cfg["polar_intervals"]+1)[1:]
    return np.vstack([n]+[np.cos(a)*n + np.sin(a)*ring for a in polar]) if angle else n[None]


def reference(pred, u, cfg):
    """Direct dot product and orthogonal remainder. Unit scale only."""
    d = np.asarray(u.half_width_m)
    errors = np.array(list(product(np.linspace(-1, 1, cfg["box_points_per_axis"]), repeat=3)))*d
    axes = directions(u.axis, min(pi, u.fixed_rad+u.scalable_rad), cfg)
    loads = pred.nominal + errors @ pred.sensitivity.T
    for start, radius in ((0, pred.force_radius_n), (3, pred.moment_radius_nm)):
        v = loads[:, None, start:start+3]
        axial = np.sum(v*axes, axis=-1)
        if not start:
            axial = -axial
        side = np.linalg.norm(v - np.sum(v*axes, axis=-1)[..., None]*axes, axis=-1)
        for i, values in enumerate((axial, axial, side)):
            j = np.argmin(values) if i == 0 else np.argmax(values)
            a, b = np.unravel_index(j, values.shape)
            yield (values[a, b] + (-radius if i == 0 else radius),
                   errors[a].tolist(), axes[b].tolist(), values.size)


def compare(case, predictions, u, cfg):
    env = Envelope(predictions, [predictions[0].mode], u, LIMITS)
    for p, r in zip(predictions, env.check(1).rows, strict=True):
        for i, (sample, error, axis, count) in enumerate(reference(p, u, cfg)):
            analytic = r.bounds[i]
            absolute = cfg["absolute_n" if i < 3 else "absolute_nm"]
            tol = absolute + cfg["relative"]*max(abs(sample), abs(analytic))
            slack = sample-analytic if i in (0, 3) else analytic-sample
            yield dict(case=case, mode=p.mode, ms=p.ms, constraint=Bounds._fields[i],
                       unit="N" if i < 3 else "N·m", analytic=analytic, sampled=sample,
                       min_slack=slack, absolute=absolute, relative=cfg["relative"],
                       tolerance=tol, covered=bool(slack >= -tol), error_m=json.dumps(error),
                       direction=json.dumps(axis), pairs=count)


def examples():
    matrix = np.array([[80, -30, 10], [20, 90, 0], [-70, 40, 30],
                       [1, 0, 2], [-1, 3, 1], [2, -3, 4]])
    for name, angle in (("fixed", 0), ("cross", pi/3), ("near_pi", pi-1e-9)):
        rows = [Prediction("fixture", t, np.array([.04, -.03, -.02, .001, .002, -.001]),
                           matrix, .003, .00005) for t in TIMES]
        yield name, rows, Uncertainty((1, 2, 3), (.0001, .0002, .0003), 0, angle)


def limit_cases():
    def check(name, rows, status, passed, u=FIXED, modes=("m",), limits=LIMITS, target=None):
        result = assess(rows, modes, u, limits, cap=3, precision=3/2**40)
        one = result.at_one
        first = one.first_failure if one else None
        ok = (result.status == status and (one.passed if one else None) == passed
              and not result.action_release)
        if target is not None:
            ok = ok and abs(result.lower-target) <= 5e-9
        return dict(case=name, status=result.status, lower=result.lower, upper=result.upper,
                    expected_lower=target, passed_at_one=one.passed if one else None,
                    first_ms=first.ms if first else None, ok=ok)

    zero = grid([0]*6)
    yield check("empty", [], "invalid", None)
    yield check("cap", zero, "capped", True)
    yield check("nominal", grid([0, 0, -2, 0, 0, 0]), "nominal_failure", False)
    box = Uncertainty(Z, (1, 0, 0), 0, 0)
    yield check("equality", grid([0]*6, Z), "finite", True, box, target=1.)
    other = grid([0]*6, mode="other")
    other[2].nominal[3] = 1
    row = check("middle_second_mode", zero+other, "nominal_failure", False, modes=("m", "other"))
    row["ok"] &= row["first_ms"] == 60
    yield row
    # V3 apps/s0.cpp uses positive axial projection. Flip the axis for resistance.
    # Disabled constraints use 10, larger than all attainable norms through cap 3.
    p = .5
    for name, center, col, deg, radius, limits, target, passed in (
        ("insertion", [.04+.14*p, 0, .65+.10*p], (.12, 0, 0), 3, .02,
         (-10, 1.25, .27), .89530273, False),
        ("surface", [.10+.40*p, 0, 1.], (0, 0, .04), 10, .03,
         (.85, 1.15, 10), 1.10972853, True)):
        u = Uncertainty((0, 0, -1), (1, 0, 0), 0, radians(deg))
        yield check(name, grid(center+[0]*3, col, radius), "finite", passed, u,
                    limits=Bounds(*limits, -10, 10, 10), target=target)


def counterexamples():
    # Change mode instead of growing a fixed set: failure becomes success.
    bad = Envelope(grid([2, 0, 0, 0, 0, 0]), ["m"], FIXED, LIMITS)
    good = Envelope(grid([0]*6, mode="free"), ["free"], FIXED, LIMITS)
    yield dict(case="mode_switch", first_pass=bad.check(0).passed,
               second_pass=good.check(1).passed, ok=not bad.check(0).passed and good.check(1).passed)
    for name, width, angle, error, gain in (("outside_box", .0001, 0, .0002, 0),
                                             ("response_change", 0., .1, 0, 3)):
        response = 1000*error + gain*angle
        u = Uncertainty(Z, (width, 0, 0), 0, angle)
        upper = Envelope(grid([0]*6, (1000, 0, 0)), ["m"], u, LIMITS).check(1).rows[0].bounds.lateral_max_n
        yield dict(case=name, predicted_n=upper, actual_n=response, error_m=error,
                   angle_rad=angle, example_limit_n=.15, ok=upper <= .15 < response)
    flat = np.ones(80)*.125
    pulse = np.zeros(80)
    pulse[73] = 10
    yield dict(case="same_mean", mean_n=flat.mean(), pulse_mean_n=pulse.mean(),
               flat_peak_n=flat.max(), pulse_peak_n=pulse.max(),
               ok=bool(flat.mean() == pulse.mean() and flat.max() < pulse.max()))


def archived():
    base = json.loads(replay.CONFIG.read_bytes())
    _, scope, model, radii, source, groups, read = replay.frozen_inputs(base)
    eid = "peg_diagnostic_v1_071"
    group = next(g for g in groups if g["episode_id"] == eid)
    _, view, modes = next(replay.observations(source, [group], read, model["source"]["variant"]))
    vision = view["vision"]["values"][-1]
    u = Uncertainty(vision["axis"], vision["half_width_m"], base["fixed_angle_rad"], vision["half_angle_rad"])
    rows = list(peg_predictions(model, radii, modes, view, [-scope["step_m"], 0, 0]))
    first = Envelope(rows, modes, u, Bounds(**base["example_limits"])).check(1).first_failure
    folder = ROOT/"outputs"/"calibrate"/base["calibration_run"]
    meta = json.loads((folder/"manifest.json").read_bytes())
    key = "missed_peaks.csv"
    with checked(folder/key, meta["artifact_sha256"][key]).open() as f:
        peak = next(r for r in csv.DictReader(f) if r["episode_id"] == eid and r["action"] == "-x"
                    and r["method"] == "residual" and r["model"] == scope["primary"]
                    and r["block"] == "moment" and r["ms"] == "100")
    regression = dict(case=eid, peak_nm=peak["peak"], peak_ms=peak["peak_ms"],
                      norm_upper_nm=peak["upper"], bending_first_ms=first.ms,
                      bending_upper_nm=first.bounds.bending_max_nm,
                      ok=first.ms == 60 and "bending_max_nm" in first.violations
                      and float(peak["peak_ms"]) == 98.5 and float(peak["peak"]) > float(peak["upper"]))
    return (eid, rows, u), regression


def run():
    with record_run("envelope_check", CONFIG) as rec:
        cfg = rec.parameters
        for path, digest in cfg["frozen"].items():
            checked(ROOT/path, digest)
        example, regression = archived()
        sampled = [r for args in (*examples(), example) for r in compare(*args, cfg)]
        cases = list(limit_cases())
        counters = [*counterexamples(), regression]
        save(rec.path/"analytic_vs_sampled.csv", sampled)
        save(rec.path/"limit_cases.csv", cases)
        save(rec.path/"counterexamples.csv", counters)
        failures = sum(not r["covered"] for r in sampled)
        rec.summary.update(rows=len(sampled), pairs=sum(r["pairs"] for r in sampled)//6,
                           violations=failures, limit_cases=len(cases), counterexamples=len(counters),
                           action_release=False)
        if failures or not all(r["ok"] for r in cases+counters):
            raise ValueError("R1 check failed, inspect archived rows")
    return rec.path


if __name__ == "__main__":
    print(run())
