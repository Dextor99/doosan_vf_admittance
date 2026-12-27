"""Recompute S1-A3 coverage, ranks and plots from the compact ledger."""
from collections import Counter
from hashlib import sha256
import json
import platform

import matplotlib
import mujoco
import numpy as np
import scipy

from .a3_archives import D12, OUT, records
from .a3_theorem import EPS_F, EPS_TAU, TILT, Z_MM, wrap
from .run_a2 import OUT as A2
from .run_a3 import write_table

TEXT = {"case", "group", "key", "prefix_sha256", "legacy_status", "true_mode", "mode_result"}
STEPS = ("flat_anchor_geom_deg", "multipoint_centroid_deg", "tilt_projection_deg",
         "multipoint_wrench_deg", "height_force_deg", "intrinsic_torque_deg", "sensor_deg",
         "window_median_deg", "legacy_height_deg")


def decode(k, v):
    if k in TEXT:
        return v
    if v in ("True", "False"):
        return v == "True"
    if not v:
        return None
    value = float(v)
    if not np.isfinite(value):
        raise ValueError("nonfinite audit field")
    return value


def load():
    return [{k: decode(k, v) for k, v in r.items()} for r in records(OUT/"inversion_audit.csv")]


def groups(rows):
    for group in ("D12_level", "D12_tilt", "G1", "G2", "G3", "G4"):
        block = [r for r in rows if r["group"] == group]
        if group.startswith("D12"):
            yield group, [r for r in block if r["legacy_status"] == "post_direction"]
            yield group+"_rejected", [r for r in block if r["legacy_status"] != "post_direction"]
        else:
            for tau in sorted({int(r["contact_ms"]) for r in block}, reverse=True):
                yield f"{group}_{tau}ms", [r for r in block if r["contact_ms"] == tau]


def audit(rows):
    if (len(rows) != 544 or len({r["case"] for r in rows}) != 544
            or sum(r["frames_checked"] for r in rows) != 3369):
        raise ValueError("incomplete window or snapshot accounting")
    base = {r["case"]+"-"+r["contact_ms"]+"ms": r for r in records(A2/"summary.csv")}
    reference = {f"D12-{int(r['parent']):02d}-H{r['height']}": r for r in records(D12/"windows.csv")}
    if set(base) | set(reference) != {r["case"] for r in rows}:
        raise ValueError("archive IDs changed")
    for r in rows:
        case = r["case"]
        if case in base:
            a = base[case]
            if (r["prefix_sha256"] != a["prefix_sha256"] or r["tick"] != decode("tick", a["sample"])
                    or r["trigger"] != bool(a["sample"]) or r["key"] != a["key"]
                    or r["group"] != a["key"][:2] or r["contact_ms"] != float(a["contact_ms"])):
                raise ValueError(f"changed A2 input {case}")
        else:
            a = reference[case]
            if (r["legacy_status"] != a["status"] or r["tick"] != 2*float(a["sample_ms"])
                    or r["frames_checked"] != int(a["frames"]) or not r["trigger"]
                    or r["legacy_error_deg"] != decode("error_deg", a["error_deg"])):
                raise ValueError(f"changed D12 input {case}")
        if not r["trigger"]:
            if r["n_contacts"] is not None or r["frames_checked"] != 0:
                raise ValueError("invented contact")
            continue
        if (r["n_contacts"] < 1 or r["is_multipoint"] != (r["n_contacts"] > 1)
                or r["max_replay_force_delta_N"] > 1e-7 or r["max_replay_moment_delta_Nm"] > 1e-8):
            raise ValueError("bad point reconstruction")
        geom = wrap(r["true_contact_deg"]-r["correction_deg"])
        inv = wrap(r["estimated_contact_deg"]-r["true_contact_deg"])
        err = np.hypot(r["estimated_x_mm"]-r["center_x_mm"], r["estimated_y_mm"]-r["center_y_mm"])
        changes = [r[k] for k in STEPS]
        np.testing.assert_allclose(
            [geom, abs(inv), abs(wrap(geom+inv)), err, wrap(sum(changes[:3])),
             wrap(sum(changes[:7])), abs(wrap(sum(changes)))],
            [r["geom_offset_deg"], r["contact_azimuth_err_deg"], r["correction_dir_err_deg"],
             r["contact_point_err_mm"], geom, wrap(geom+inv), r["legacy_direct_err_deg"]], atol=1e-8)
        for tilt, rk, ak, pk, ck in (
                (True, "rho_bound_mm", "alpha_bound_deg", "covered_contact", "covered_azimuth"),
                (False, "rho_zero_mm", "alpha_zero_deg", "covered_zero", "covered_zero_azimuth")):
            dz = r["r_max_mm"]*np.sin(TILT) if tilt else 0.
            rho = (EPS_TAU*1000+(abs(Z_MM)+r["r_max_mm"])*EPS_F
                   + dz*(r["measured_fxy_N"]+EPS_F))/r["measured_fz_N"]
            alpha = float(np.degrees(np.arcsin(rho/r["r_min_mm"]))) if rho < r["r_min_mm"] else None
            if (not np.isclose(r[rk], rho) or r[ak] != alpha or r[pk] != (err <= rho)
                    or r[ck] != (None if alpha is None else abs(inv) <= alpha)):
                raise ValueError(f"bad bound {case}")
        if r["single_premises"] and (r["is_multipoint"] or not r["covered_contact"]
                                      or r["covered_azimuth"] is False):
            raise ValueError(f"single-point bound violation {case}")
        if r["group"] == "G3":
            compatible = {m for m in ("post", "rim") if r[m+"_compatible"]}
            strict = r["separation_margin_mm"] > 0
            if (r["mode_covered"] != (r["true_mode"] in compatible)
                    or strict != (r["mode_result"] != "overlap")
                    or (strict and (len(compatible) > 1 or r["mode_result"] != next(iter(compatible), "empty")))):
                raise ValueError(f"inconsistent mode {case}")


def quantile(values):
    if not values:
        return {}
    return dict(zip(("p50", "p95", "max"), np.percentile(values, [50, 95, 100]).tolist()))


def counts(s, k):
    valid = [r[k] for r in s if r[k] is not None]
    return [sum(valid), len(valid)]


def summarize(s):
    fields = ("covered_contact", "covered_zero", "covered_azimuth", "covered_zero_azimuth",
              "covered_correction", "initial_state_covered", "frame_state_covered")
    errors = ("contact_point_err_mm", "contact_azimuth_err_deg", "geom_offset_deg",
              "correction_dir_err_deg", "mapped_geom_deg", "mapped_correction_deg",
              "height_err_mm", "rho_bound_mm", "alpha_bound_deg")
    return dict(n=len(s), modes=dict(Counter(r["true_mode"] for r in s)),
                single_premises=sum(r["single_premises"] for r in s),
                outside_noise=sum(not r["noise_ok"] for r in s),
                outside_height=sum(abs(r["height_err_mm"]) > r["dz_bound_mm"] for r in s),
                coverage={k: counts(s, k) for k in fields},
                absolute={k: quantile([abs(r[k]) for r in s if r[k] is not None]) for k in errors})


def split(s):
    return {"all": s, "single": [r for r in s if not r["is_multipoint"]],
            "multi": [r for r in s if r["is_multipoint"]],
            "single_premises": [r for r in s if r["single_premises"]]}


def mode_stats(s):
    return dict(n=len(s), strict_post=sum(r["mode_result"] == "post" for r in s),
                strict_rim=sum(r["mode_result"] == "rim" for r in s),
                overlap=sum(r["mode_result"] == "overlap" for r in s),
                empty=sum(r["mode_result"] == "empty" for r in s),
                pointwise=dict(Counter("both" if r["post_compatible"] and r["rim_compatible"]
                                       else "post" if r["post_compatible"] else "rim"
                                       if r["rim_compatible"] else "empty" for r in s)),
                covered=counts(s, "mode_covered"), false_unique=counts(s, "false_unique"),
                max_separation_margin_mm=max(r["separation_margin_mm"] for r in s),
                max_edge_only_margin_mm=max(r["edge_only_margin_mm"] for r in s))


def metrics(rows):
    used = [r for r in rows if r["trigger"]]
    g3 = [r for r in used if r["group"] == "G3"]
    files = [D12/"windows.npz", D12/"windows.csv", A2/"summary.csv", OUT/"inversion_audit.csv"]
    return dict(environment=dict(python=platform.python_version(), numpy=np.__version__,
                                 scipy=scipy.__version__, mujoco=mujoco.__version__,
                                 matplotlib=matplotlib.__version__),
                sha256={p.name: sha256(p.read_bytes()).hexdigest() for p in files},
                eps_force_N=EPS_F, eps_tau_Nm=EPS_TAU, tilt_limit_deg=np.degrees(TILT), z_mm=Z_MM,
                windows=len(rows), triggers=len(used), no_trigger=[r["case"] for r in rows if not r["trigger"]],
                checked_frames=int(sum(r["frames_checked"] for r in rows)),
                max_force_delta_N=max(r["max_replay_force_delta_N"] for r in used),
                max_moment_delta_Nm=max(r["max_replay_moment_delta_Nm"] for r in used),
                groups={k: {"windows": len(s), **{label: summarize(v) for label, v in
                         split([r for r in s if r["trigger"]]).items()}} for k, s in groups(rows)},
                G3={"all": mode_stats(g3), **{k: mode_stats([r for r in g3 if r["key"] == k])
                                               for k in sorted({r["key"] for r in g3})}},
                misses={k: [r["case"] for r in used if r[k] is False] for k in
                        ("covered_contact", "covered_azimuth", "initial_state_covered", "frame_state_covered")})


def compare(rows):
    table = []
    for group, block in groups([r for r in rows if r["trigger"]]):
        for label, s in split(block).items():
            if not s:
                continue
            for method in ("alpha_bound_deg", "alpha_zero_deg", 15, 25, 35):
                angles = [r[method] if isinstance(method, str) else method for r in s]
                finite = [(r, a) for r, a in zip(s, angles) if a is not None]
                matched = [(r, a) for r, a in finite if r["alpha_bound_deg"] is not None]
                field = "contact_azimuth_err_deg"
                n = len(finite)
                hits = sum(r[field] <= a for r, a in finite)
                table.append(dict(group=group, subset=label, bound=method, n=len(s),
                                  finite_n=n, finite_contact_hits=hits,
                                  finite_contact_rate=hits/n if n else None,
                                  finite_mean_width_deg=np.mean([2*a for _, a in finite]) if n else None,
                                  full_circle_n=len(s)-n, fallback_contact_hits=hits+len(s)-n,
                                  fallback_mean_width_deg=np.mean([360 if a is None else 2*a for a in angles]),
                                  direct_hits=sum(r["correction_dir_err_deg"] <= a for r, a in finite),
                                  mapped_hits=sum(r["mapped_correction_deg"] <= a for r, a in finite),
                                  matched_n=len(matched), matched_hits=sum(r[field] <= a for r, a in matched),
                                  legacy_n=sum(r["legacy_error_deg"] is not None for r, a in finite),
                                  legacy_hits=sum(r["legacy_error_deg"] is not None and
                                                  r["legacy_error_deg"] <= a for r, a in finite)))
    return table


def worst(rows):
    table = []
    for group, block in groups([r for r in rows if r["trigger"]]):
        if group == "D12_tilt":
            rankings = ["legacy_error_deg", "correction_dir_err_deg"]
        elif group.startswith(("G2_", "G4_")):
            rankings = ["correction_dir_err_deg", "mapped_correction_deg", "legacy_mapped_err_deg",
                        "contact_azimuth_err_deg"]
        else:
            continue
        for k in rankings:
            for i, r in enumerate(sorted(block, key=lambda r: -r[k])[:5], 1):
                table.append(dict(ranked_by=k, rank=i, **r))
    return table


def analyze():
    rows = load()
    audit(rows)
    data = metrics(rows)
    write_table("coverage_comparison.csv", compare(rows))
    write_table("error_decomposition.csv", worst(rows))
    (OUT/"metrics.json").write_text(json.dumps(data, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    from .a3_figure import plot
    plot(dict(groups([r for r in rows if r["trigger"]])), OUT/"figures")
    print("Verified archives, angular decompositions, point and azimuth bounds, and G3 modes.")


if __name__ == "__main__":
    analyze()
