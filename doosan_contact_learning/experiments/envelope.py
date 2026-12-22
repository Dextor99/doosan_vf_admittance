"""T25 offline replay of frozen T24 observations. No trace, refit or action release."""
from collections import Counter
import json

import numpy as np

from contact_sim.frames import validate_units
from policy.envelope import Bounds, Envelope, Uncertainty, peg_predictions
from policy.load_model import BLOCKS, TIMES
from .calibrate import diagnostics
from .calibration_data import inputs
from .decision_data import project
from .identify import checked
from .peg_dual import save
from .peg_pilot import ACTIONS, classify, ticks
from .records import ROOT, record_run

CONFIG = ROOT/"configs"/"envelope_v1.json"


def frozen_inputs(cfg):
    folder = ROOT/"outputs"/"calibrate"/cfg["calibration_run"]
    path = checked(folder/"manifest.json", cfg["calibration_manifest_sha256"])
    meta = json.loads(path.read_bytes())
    if meta["stage"] != "calibrate" or meta["status"] != "completed":
        raise ValueError("invalid calibration archive")

    def read(name):
        return json.loads(checked(folder/name, meta["artifact_sha256"][name]).read_bytes())

    summary = read("summary.json")
    calibration = read("calibration.json")
    scope, models, source = inputs(meta["parameters"])
    validate_units(source.cfg["motion"]["units"])
    if (summary["calibration_sha256"] != meta["artifact_sha256"]["calibration.json"]
            or calibration["scope"] != scope or calibration["version"] != meta["parameters"]["version"]
            or summary["primary"] != scope["primary"]
            or scope["horizons_ms"] != list(TIMES) or scope["actions"] != list(ACTIONS)
            or scope["step_m"] != source.cfg["step_m"]
            or any(d["action_release"] is not False for d in (scope, calibration, summary))):
        raise ValueError("T24 calibration or offline scope mismatch")
    data = ROOT/"outputs"/"calibration_data"/summary["diagnostic_run"]
    checked(data/"manifest.json", summary["diagnostic_manifest_sha256"])
    groups, read_data = diagnostics(data, meta["parameters"], source)
    model = models[scope["primary"]]
    radii = calibration["radii"][scope["primary"]]
    return summary, scope, model, radii, source, groups, read_data


def observations(source, groups, read_data, variant):
    dt = source.variants[variant]
    step = ticks(source.cfg["decision_s"], dt)
    for g in groups:
        prefix = f"{variant}/{g['episode_id']}/"
        decision = read_data(prefix+"sensors.json")["decision"]
        messages = {k: decision[k]["frames"] for k in ("vision", "wrist", "pose")}
        view = project(messages, step, dt, source.cfg["sensors"], selected=True)
        modes, _ = classify(view, source.cfg)
        if not modes or view != read_data(prefix+"visible.json"):
            raise ValueError(f"observation mismatch {prefix}")
        yield g, view, modes


def verify(envelope, result, cap, precision):
    """Recheck the bracket and every margin across nested boxes and cones."""
    scales = sorted({0., .5, 1., 2., cap})
    checks = {scale: envelope.check(scale) for scale in scales}
    margins = [[list(row.margins.values()) for row in c.rows] for c in checks.values()]
    passed = [c.passed for c in checks.values()]
    if (np.any(np.diff(margins, axis=0) > 1e-13) or passed != sorted(passed, reverse=True)
            or checks[1.] != result.at_one or result.action_release):
        raise ValueError("non-monotone margins, inconsistent unit scale or release")
    if result.status == "finite":
        valid = (0 <= result.lower < result.upper <= cap
                 and result.upper-result.lower <= precision
                 and envelope.check(result.lower).passed and not envelope.check(result.upper).passed)
    elif result.status == "capped":
        valid = result.lower == cap and result.upper is None and checks[cap].passed
    else:
        valid = result.status == "nominal_failure" and not checks[0.].passed
    if not valid:
        raise ValueError("invalid tolerance bracket")
    return checks


def diagnose(view, modes, model, radii, scope, cfg):
    vision = view["vision"]["values"][-1]
    uncertainty = Uncertainty(vision["axis"], vision["half_width_m"],
                              cfg["fixed_angle_rad"], vision["half_angle_rad"])
    limits = Bounds(**cfg["example_limits"])
    # Same observation for all seven T24 actions. No access to the assigned action.
    hold = {}
    for action in scope["actions"]:
        delta = [0., 0., 0.]
        if action != "zero":
            delta["xyz".index(action[1])] = scope["step_m"] * (1 if action[0] == "+" else -1)
        predictions = list(peg_predictions(model, radii, modes, view, delta))
        nominal = {(p.mode, p.ms): p.nominal for p in predictions}
        if action == "zero":
            hold = nominal
        envelope = Envelope(predictions, modes, uncertainty, limits)
        result = envelope.tolerance(cap=cfg["cap"], precision=cfg["precision"])
        checks = verify(envelope, result, cfg["cap"], cfg["precision"])
        check = result.at_one
        first = check.first_failure
        candidate = dict(action=action, status=result.status, lower=result.lower, upper=result.upper,
                         passed_at_zero=checks[0.].passed, passed_at_half=checks[.5].passed,
                         passed_at_one=check.passed, passed_at_two=checks[2.].passed,
                         passed_at_cap=checks[cfg["cap"]].passed, action_release=result.action_release,
                         first_mode=first.mode if first else "", first_ms=first.ms if first else None,
                         first_violation=first.violations[0] if first else "")
        rows = []
        for row in check.rows:
            key = row.mode, row.ms
            diff = nominal[key] - hold[key]
            rows.append(dict(action=action, mode=row.mode, ms=row.ms,
                             half_angle_rad=check.half_angle_rad, **row.bounds._asdict(),
                             **{"margin_"+k: v for k, v in row.margins.items()},
                             violations="|".join(row.violations),
                             gap_force_n=float(np.linalg.norm(diff[BLOCKS["force"]])),
                             gap_moment_nm=float(np.linalg.norm(diff[BLOCKS["moment"]]))))
        yield candidate, rows


def run():
    with record_run("envelope", CONFIG) as rec:
        cfg = rec.parameters
        summary, scope, model, radii, source, groups, read_data = frozen_inputs(cfg)
        candidates, bounds = [], []
        for g, view, modes in observations(source, groups, read_data, model["source"]["variant"]):
            if not set(modes) <= {*scope["modes"], scope["negative_control"]}:
                raise ValueError("mode outside T24 scope")
            ids = dict(episode_id=g["episode_id"], group_id=g["group_id"], modes="|".join(modes))
            for candidate, rows in diagnose(view, modes, model, radii, scope, cfg):
                candidates.append({**ids, **candidate})
                bounds.extend({**ids, **row} for row in rows)
        save(rec.path/"candidates.csv", candidates)
        save(rec.path/"bounds.csv", bounds)
        by_modes = {}
        for modes in sorted({c["modes"] for c in candidates}):
            part = [c for c in candidates if c["modes"] == modes]
            changes = [r for r in bounds if r["modes"] == modes and r["action"] != "zero"]
            by_modes[modes] = dict(
                control=scope["negative_control"] in modes.split("|"),
                families=len({c["group_id"] for c in part}), candidates=len(part),
                passed_at_one=sum(c["passed_at_one"] for c in part),
                first_violations=dict(Counter(c["first_violation"] for c in part if not c["passed_at_one"])),
                statuses=dict(Counter(c["status"] for c in part)),
                nonzero_rows=len(changes),
                median_gap_force_n=float(np.median([r["gap_force_n"] for r in changes])),
                median_gap_moment_nm=float(np.median([r["gap_moment_nm"] for r in changes])))
        rec.summary.update(model=scope["primary"], calibration_sha256=summary["calibration_sha256"],
                           diagnostic_run=summary["diagnostic_run"], families=len(groups),
                           candidates=len(candidates), rows_at_one=len(bounds), by_modes=by_modes,
                           monotonicity_and_brackets_checked=len(candidates),
                           action_release=False)
    return rec.path


if __name__ == "__main__":
    print(run())
