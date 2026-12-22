"""T24b. Paired geometry and residual ablations on frozen R2 diagnostics."""
from dataclasses import replace
import json
from math import atan2, hypot

import numpy as np

from contact_sim.fixture import PEG_HALF_LENGTH_M
from policy.envelope import Bounds, Envelope, Uncertainty, peg_predictions
from policy.load_model import BLOCKS, vector
from . import peak_audit as audit
from .calibrate import box_radius, wilson
from .identify import checked
from .peak_calibrate import SIGN, family
from .peak_data import read
from .peg_dual import save
from .peg_pilot import FRAME
from .records import ROOT, record_run
from .split import write_rows

CONFIG = ROOT/"configs"/"error_budget.json"
# Switch position box and direction cone together. The residual ball is separate.
METHODS = {
    "nominal": (False, None),
    "geometry": (True, None),
    "nominal_residual": (False, "residual"),
    "geometry_nominal_residual": (True, "residual"),
    "geometry_conditional_residual": (True, "conditional"),
}


def check_geometry(vision, center, recorded):
    """Offline truth only. The sensor tip includes registration, age and noise."""
    tip = FRAME.point_to_task(center) + [0., 0., PEG_HALF_LENGTH_M]
    e = tip - vector(vision["tip_m"], (3,))
    if not np.allclose(e, vector(recorded, (3,)), rtol=0, atol=1e-14):
        raise ValueError("recorded error disagrees with decision pose")
    width = vector(vision["half_width_m"], (3,))
    axis = vector(vision["axis"], (3,))
    if min(width) < 0 or abs(hypot(*axis)-1) > 1e-9:
        raise ValueError("invalid vision geometry")
    angle = atan2(hypot(*axis[:2]), axis[2])
    return dict(ex_m=e[0], ey_m=e[1], ez_m=e[2], axis_error_rad=angle,
                box_ok=bool(np.all(abs(e) <= width)), cone_ok=angle <= vision["half_angle_rad"],
                max_box_excess_m=max(0., float(np.max(abs(e)-width))))


def forecast(predictions, vision, limits, params, method):
    """Use only pre-action predictions, visible uncertainties and fixed radii."""
    geometry, kind = METHODS[method]
    width = vision["half_width_m"] if geometry else (0.,)*3
    u = Uncertainty(vision["axis"], width, 0., vision["half_angle_rad"] if geometry else 0.)
    balls = [params[kind+"_"+block]["radius"] if kind else 0. for block in BLOCKS]
    rows = [replace(p, force_radius_n=balls[0], moment_radius_nm=balls[1]) for p in predictions]
    check = Envelope(rows, [rows[0].mode], u, limits).check(1.)
    # Spherical outer budget for T24-style vector coverage; screening uses exact
    # vertex projections, not the enclosing ball.
    radius = np.array([[box_radius(p.sensitivity[sl], width) if geometry else 0.
                        for sl in BLOCKS.values()] for p in rows]) + balls
    return radius, np.array([row.bounds for row in check.rows])*SIGN


def split_energy(nominal, conditional):
    """Check ||r_nom||² = ||Ce||² + ||r_cond||² + 2 Ce·r_cond."""
    ce = nominal-conditional
    def power(v):
        return float(np.mean(np.sum(v*v, axis=-1)))
    cross = 2*float(np.mean(np.sum(ce*conditional, axis=-1)))
    return dict(nominal_sq=power(nominal), conditional_sq=power(conditional),
                geometry_sq=power(ce), cross=cross)


def analyze(rows, predictions, vision, limits, params, method):
    details = {}
    hold = np.stack([p.nominal for p in predictions["zero"]])
    for action, r in rows.items():
        radius, upper = forecast(predictions[action], vision, limits, params, method)
        error = np.column_stack([np.linalg.norm(r["residual"][:, sl], axis=1)
                                 for sl in BLOCKS.values()])
        mean = r["mean"]
        actual = np.column_stack((mean[:, 2], -mean[:, 2], np.linalg.norm(mean[:, :2], axis=1),
                                  -mean[:, 5], mean[:, 5], np.linalg.norm(mean[:, 3:5], axis=1)))
        delta = np.stack([p.nominal for p in predictions[action]]) - hold
        gap = np.column_stack([np.linalg.norm(delta[:, sl], axis=1) for sl in BLOCKS.values()])
        details[action] = dict(radius=radius, gap=gap, error=error, projected=actual <= upper,
                               peaks=r["peak"] <= upper, passed=bool(np.all(upper <= SIGN*limits)),
                               actual_ok=bool(np.all(r["peak"] <= SIGN*limits)),
                               depth_delta_m=r["depth"]-rows["zero"]["depth"])
    return details


def summarize(details, names):
    part = [details[k] for k in sorted(names)]
    radius = np.stack([r["radius"] for r in part])
    error = np.stack([r["error"] for r in part])
    covered = np.all(error <= radius, axis=(0, 1))
    gap = np.stack([r["gap"] for r in part])
    ratios = {}
    for j, k in enumerate(BLOCKS):
        valid = gap[:, :, j] > 1e-12
        ratios[k+"_ratios"] = int(valid.sum())
        ratios[k+"_width_ratio"] = (float(np.median(2*radius[:, :, j][valid]/gap[:, :, j][valid]))
                                    if valid.any() else None)
    return dict(force=bool(covered[0]), moment=bool(covered[1]), joint=bool(covered.all()),
                directional_mean=all(r["projected"].all() for r in part),
                directional_peak=all(r["peaks"].all() for r in part),
                full_width_n=float(np.mean(2*radius[:, :, 0])),
                full_width_nm=float(np.mean(2*radius[:, :, 1])), **ratios, **audit.screen(part))


def aggregate(families):
    for row in audit.screen_table(families, METHODS):
        part = [f for f in families if all(f[k] == row[k] for k in ("mode", "method", "subset"))]
        for k in ("force", "moment", "joint", "directional_mean", "directional_peak"):
            row[k] = sum(f[k] for f in part)
            row[k+"_lo"], row[k+"_hi"] = wilson(row[k], len(part))
        for k in ("full_width_n", "full_width_nm"):
            row[k] = float(np.mean([f[k] for f in part]))
        for block in BLOCKS:
            k = block+"_width_ratio"
            values = [f[k] for f in part if f[k] is not None]
            row[k] = float(np.median(values)) if values else None
            row[block+"_ratios"] = sum(f[block+"_ratios"] for f in part)
        yield row


def transitions(decisions, menus):
    """Keep the denominator and isolate actual disagreements on the same actions."""
    paired = {}
    for d in decisions:
        key = (d["mode"], d["group_id"], d["action"])
        pair = paired.setdefault(key, {})
        if d["method"] in pair:
            raise ValueError("duplicate decision")
        pair[d["method"]] = d
    for (mode, gid, action), pair in paired.items():
        if set(pair) != set(METHODS) or len({p["actual_ok"] for p in pair.values()}) != 1:
            raise ValueError("incomplete pair or inconsistent physical result")
        a = pair["geometry_nominal_residual"]
        b = pair["geometry_conditional_residual"]
        if a["passed"] != b["passed"]:
            yield dict(mode=mode, group_id=gid, action=action, menu=action in menus["menu11"],
                       actual_ok=a["actual_ok"], nominal_pass=a["passed"], conditional_pass=b["passed"])


def run():
    with record_run("error_budget", CONFIG) as rec:
        cfg = rec.parameters
        data = ROOT/"outputs"/"peak_diagnostic"/cfg["diagnostic_run"]
        checked(data/"manifest.json", cfg["diagnostic_manifest_sha256"])
        protocol = json.loads(audit.CONFIG.read_bytes())
        if cfg["action_release"] is not False or protocol["error_budget"] != list(METHODS):
            raise ValueError("unregistered comparison")
        selected, split, model, radii, base, meta, cal = audit.diagnostic_inputs(data, protocol)
        limits = Bounds(**base["example_limits"])
        menus = audit.subsets(split)
        geometry, energy, families, decisions = [], [], [], []
        for job in selected:
            eid = job[1]["episode_id"]
            view = read(data, meta, eid+"/visible.json")
            vision = view["vision"]["values"][-1]
            status = read(data, meta, eid+"/status.json")
            key = eid+"/zero.npy"
            center = np.load(checked(data/key, meta["artifact_sha256"][key]))[0, 2:5]
            geo = check_geometry(vision, center, [status["e"+k+"_m"] for k in "xyz"])
            for gid, mode, rows in family(job, model, radii, base, meta):
                ids = dict(group_id=gid, episode_id=eid, mode=mode)
                geometry.append(dict(ids, **geo))
                params = cal["params"][mode]
                predictions = {k: list(peg_predictions(model, radii, [mode], view, d))
                               for k, d in split["actions"].items()}
                for block, sl in BLOCKS.items():
                    nominal = np.stack([r["residual"][:, sl] for r in rows.values()])
                    conditional = np.stack([r["conditional"][:, sl] for r in rows.values()])
                    energy.append(dict(ids, block=block, **split_energy(nominal, conditional),
                                       residual_ok=bool(np.linalg.norm(nominal, axis=-1).max()
                                                        <= params["residual_"+block]["radius"]),
                                       conditional_ok=bool(np.linalg.norm(conditional, axis=-1).max()
                                                           <= params["conditional_"+block]["radius"])))
                for method in METHODS:
                    details = analyze(rows, predictions, vision, limits, params, method)
                    for name, item in details.items():
                        decisions.append(dict(ids, action=name, method=method, passed=item["passed"],
                                              actual_ok=item["actual_ok"], action_release=False))
                    for subset, names in menus.items():
                        families.append(dict(ids, subset=subset, method=method, **summarize(details, names)))
        table = list(aggregate(families))
        changes = list(transitions(decisions, menus))
        write_rows(rec.path/"changes.csv", ["mode", "group_id", "action", "menu", "actual_ok",
                                           "nominal_pass", "conditional_pass"], changes)
        for name, rows in (("error_budget", table), ("family_budget", families), ("geometry", geometry),
                           ("energy", energy), ("decisions", decisions)):
            save(rec.path/(name+".csv"), rows)
        rec.summary.update(calibration_sha256=audit.FROZEN, diagnostic=data.name, families=len(selected),
                           branches=len(selected)*len(split["actions"]), methods=list(METHODS),
                           box_hits=sum(g["box_ok"] for g in geometry),
                           cone_hits=sum(g["cone_ok"] for g in geometry), action_release=False)
    return rec.path


if __name__ == "__main__":
    print(run())
