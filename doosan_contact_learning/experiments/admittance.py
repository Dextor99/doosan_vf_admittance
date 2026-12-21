"""T14 open-loop force pulse tests for the fixed task-frame admittance."""

import argparse
import csv
from dataclasses import replace
import math
import os
from pathlib import Path

from contact_sim.admittance import AdmittanceConfig, LateralAdmittance
from contact_sim.fixture import positive_number
from contact_sim.frames import validate_units
from .records import ROOT, record_run


CONFIG = ROOT / "configs" / "admittance.json"


def load_settings(raw):
    fields = {"schema_version", "units", "controller", "load_duration_s", "release_duration_s",
              "linear_force_n", "saturating_force_n"}
    if set(raw) != fields or type(raw["schema_version"]) is not int or raw["schema_version"] != 1:
        raise ValueError("Expected T14 configuration version 1")
    validate_units(raw["units"])
    keys = set(AdmittanceConfig.__dataclass_fields__)
    if not isinstance(raw["controller"], dict) or raw["controller"].keys() != keys:
        raise ValueError("Expected all admittance controller parameters")
    config = AdmittanceConfig(**raw["controller"])
    counts = []
    for key in ("load_duration_s", "release_duration_s"):
        value = raw[key]
        positive_number(value, key)
        periods = value / config.period_s
        if not math.isfinite(periods) or periods < 1 or not math.isclose(periods, round(periods),
                                                                        rel_tol=0, abs_tol=1e-9):
            raise ValueError(f"{key} must be an integer number of controller periods")
        counts.append(round(periods))
    for key in ("linear_force_n", "saturating_force_n"):
        positive_number(raw[key], key)
    return config, *counts


def pulse(name, config, force, loaded, released):
    controller = LateralAdmittance(config)
    for sample in range(loaded + released + 1):
        active = 0 < sample <= loaded
        applied = force if active else (0.0, 0.0, 0.0)
        state = controller.step(applied) if sample else controller.state
        yield dict(
            case=name, sample=sample, time_s=sample * config.period_s,
            phase="initial" if sample == 0 else ("load" if active else "release"),
            force_x_n=applied[0], force_y_n=applied[1], force_z_n=applied[2],
            offset_x_m=state.offset_task_m[0], offset_y_m=state.offset_task_m[1],
            offset_z_m=state.offset_task_m[2], velocity_x_m_s=state.velocity_task_m_s[0],
            velocity_y_m_s=state.velocity_task_m_s[1], velocity_z_m_s=state.velocity_task_m_s[2],
            x_speed_limited=int(state.speed_limited_xy[0]), y_speed_limited=int(state.speed_limited_xy[1]),
            x_offset_limited=int(state.offset_limited_xy[0]), y_offset_limited=int(state.offset_limited_xy[1]),
        )


def summarize(traces, config, loaded):
    results = {}
    for case, rows in traces.items():
        axis = "y" if case.endswith("_y") else "x"
        offset = f"offset_{axis}_m"
        velocity = f"velocity_{axis}_m_s"
        bound = [r for r in rows if r[f"{axis}_offset_limited"]]
        released = rows[loaded + 1:]
        stiffness = config.stiffness_n_m["xy".index(axis)] if case != "damping_only" else 0.0
        results[case] = dict(
            theoretical_loaded_equilibrium_m=rows[loaded][f"force_{axis}_n"]/stiffness if stiffness else None,
            loaded_offset_m=rows[loaded][offset],
            final_offset_m=rows[-1][offset],
            final_velocity_m_s=rows[-1][velocity],
            peak_abs_offset_m=max(abs(r[offset]) for r in rows),
            peak_abs_velocity_m_s=max(abs(r[velocity]) for r in rows),
            speed_limited_samples=sum(r[f"{axis}_speed_limited"] for r in rows),
            offset_limited_samples=len(bound),
            first_offset_limit_s=bound[0]["time_s"] if bound else None,
            peak_outward_speed_at_offset_limit_m_s=max((abs(r[velocity]) for r in bound), default=0.0),
            first_release_velocity_m_s=released[0][velocity],
        )
    symmetry = {}
    for axis in "xy":
        for level in ("linear", "saturated"):
            a, b = (traces[f"{level}_{sign}_{axis}"] for sign in ("pos", "neg"))
            symmetry[f"{level}_{axis}"] = max(abs(p[f"offset_{axis}_m"]+q[f"offset_{axis}_m"])
                                               for p, q in zip(a, b, strict=True))
    return dict(cases=results, max_symmetry_error_m=symmetry,
                max_axial_offset_m=max(abs(r["offset_z_m"]) for rows in traces.values() for r in rows))


def plot(traces, config, duration, path):
    os.environ.setdefault("MPLCONFIGDIR", str(ROOT / ".tmp" / "matplotlib"))
    from matplotlib.figure import Figure

    fig = Figure(figsize=(11, 6.2))
    axes = fig.subplots(2, 2, sharex="col")
    fig.subplots_adjust(left=.10, right=.96, top=.81, bottom=.11, wspace=.27, hspace=.17)
    fig.text(.065, .93, "T14    |    Lateral admittance response", color="#16344d", fontsize=19, weight="bold")
    fig.text(.065, .871, "Task X with fixed gains, followed by force release", color="#536f84", fontsize=11)
    teal, orange, gray = "#007d76", "#d36527", "#697983"
    for col, level in enumerate(("linear", "saturated")):
        for row, (field, label) in enumerate((("offset_x_m", "Offset (mm)"), ("velocity_x_m_s", "Velocity (mm/s)"))):
            ax = axes[row, col]
            ax.axvspan(0, duration, color="#e3f3f0", zorder=-2)
            ax.axvline(duration, color=gray, ls=":", lw=1.1)
            ax.axhline(0, color="#9daab1", lw=.75)
            ax.set_ylabel(label)
            ax.spines[:].set_visible(False)
            ax.grid(color="#e8eef2")
            for sign, color in (("pos", teal), ("neg", orange)):
                trace = traces[f"{level}_{sign}_x"]
                force = trace[1]["force_x_n"]
                ax.plot([r["time_s"] for r in trace], [1000*r[field] for r in trace],
                        color=color, lw=2, label=f"{force:+.2f} N")
            if row == 0:
                ax.legend(loc="lower right", frameon=False)
                ax.set_title("Small force pulse" if col == 0 else "Pulse with saturation", loc="left")
            else:
                ax.set_xlabel("Time (s)")
            if col == 1:
                cap = config.max_offset_m[0] if row == 0 else config.max_speed_m_s[0]
                for sign in (1, -1):
                    ax.axhline(1000*sign*cap, lw=1, ls="--", color=gray)
    fig.savefig(path, dpi=140)


def run(config_path=CONFIG):
    with record_run("admittance", Path(config_path)) as rec:
        cfg, loaded, released = load_settings(rec.parameters)
        traces = {}
        for level, key in (("linear", "linear_force_n"), ("saturated", "saturating_force_n")):
            for i, axis in enumerate("xy"):
                for sign, suffix in ((1, "pos"), (-1, "neg")):
                    force = [0.0, 0.0, 0.0]
                    force[i] = sign * rec.parameters[key]
                    name = f"{level}_{suffix}_{axis}"
                    traces[name] = list(pulse(name, cfg, force, loaded, released))
        zero_k = replace(cfg, stiffness_n_m=(0.0, 0.0))
        force = (rec.parameters["linear_force_n"]/8, 0.0, 0.0)
        traces["damping_only"] = list(pulse("damping_only", zero_k, force, loaded, released))
        with (rec.path/"response.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(traces["linear_pos_x"][0]))
            writer.writeheader()
            for rows in traces.values():
                writer.writerows(rows)
        rec.summary.update(summarize(traces, cfg, loaded), period_s=cfg.period_s,
                           load_duration_s=loaded*cfg.period_s, release_duration_s=released*cfg.period_s)
        plot(traces, cfg, loaded*cfg.period_s, rec.path/"figures"/"response.png")
        rec.event("profiles_complete", f"{len(traces)} prescribed force profiles")
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    print(run(parser.parse_args().config))
