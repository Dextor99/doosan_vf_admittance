"""Shared inputs for static and dynamic peg experiments."""
import math

from contact_sim.frames import validate_units

TIMES = ("physics_dt_s", "control_dt_s", "move_duration_s", "hold_duration_s")


def validate_motion(cfg, *, fixture_id, extra_fields):
    fields = {"schema_version", "fixture_id", "units", "seed", "initial_center_world_m",
              "target_center_world_m", *extra_fields, *TIMES}
    if set(cfg) != fields:
        raise ValueError(f"Missing or unexpected fields: {sorted(fields ^ set(cfg))}")
    if type(cfg["schema_version"]) is not int or cfg["schema_version"] != 1:
        raise ValueError("Expected schema_version 1")
    if cfg["fixture_id"] != fixture_id:
        raise ValueError(f"Expected fixture_id {fixture_id}")
    validate_units(cfg["units"])
    if type(cfg["seed"]) is not int or cfg["seed"] < 0:
        raise ValueError("Expected a nonnegative integer seed")
    for key in TIMES:
        value = cfg[key]
        if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{key} must be finite and positive")
    for key in TIMES[1:]:
        base = "physics_dt_s" if key == "control_dt_s" else "control_dt_s"
        ratio = cfg[key] / cfg[base]
        if not math.isfinite(ratio) or ratio < 1 or abs(ratio - round(ratio)) > 1e-9:
            raise ValueError(f"{key} must be a positive integer multiple of {base}")
