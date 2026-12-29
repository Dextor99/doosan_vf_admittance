"""B3.2b lock and one-shot passive acquisition. Never run a fit in capture mode."""
import argparse
import json
from pathlib import Path

import b3_capture_win as passive
import b32b_v2 as algo
import b32b_diagnostics as diag
from b32b_diagnostics import PUBLIC, LOCAL, v1, require

SLOTS = [f"E{i:02d}" for i in range(1,11)]
LOCK = PUBLIC/"frozen_v2.json"


def spec():
    return dict(version="B3.2b-v2", baseline="f122230", inherited=v1.manifest(),
                hashes={Path(module.__file__).name:v1.digest(Path(module.__file__))
                        for module in (algo, diag, passive)},
                union=dict(window_mm=[33,47], diameter_mm=105, gap_mm=20,
                           area_fraction=[.50,1.25], min_pixels=200),
                reference_height_mm=40.10, min_roi_coverage=1., depth_support=[.50,1.25],
                calibration_sha256=v1.digest(passive.CAL),
                session_sha256=v1.digest(Path(__file__)),
                roi=dict(radius_mm=diag.CAD.radius_max_mm, padding_px=55, ring_samples=720),
                confidence=dict(outer075=.80, chamfer075=.75, hole075=.60, median_mm=.50,
                                yaw_separation_deg=20, relative_loss_gap=.05),
                acceptance=dict(all075=.80, p95_mm=1.20, height_error_mm=3, height_sd_mm=2,
                                require_confidence=True, silent_false_accepts=0),
                trial=dict(slots=SLOTS, nominal_deg=[0,45,90,135,180]*2,
                           tcp_z_mm=380, tcp_z_tolerance_mm=1, pairs="01/06 through 05/10",
                           background="matte wood", lighting="fixed", no_retune=True))


def verify():
    require(LOCK.exists() and json.loads(LOCK.read_text()) == spec(), "V2 lock mismatch")


def freeze():
    require(not (LOCAL/"independent").exists(), "Already sampled")
    PUBLIC.mkdir(parents=True, exist_ok=True)
    with LOCK.open("x", encoding="utf8", newline="\n") as f:
        f.write(json.dumps(spec(), indent=2, allow_nan=False)+"\n")


def capture(slot):
    verify()
    passive.SAMPLES = LOCAL/"independent"
    require(slot in SLOTS and all((passive.SAMPLES/x/"metadata.json").exists()
                                 for x in SLOTS[:SLOTS.index(slot)]), "Missing earlier sample")
    passive.capture(slot)
    meta = json.loads((passive.SAMPLES/slot/"metadata.json").read_text())
    require(abs(meta["robot"]["posx"][2]-380) <= 1 and meta["robot"]["tcp_zero_verified"],
            "Unexpected TCP; retain sample and suspend")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("operation", choices=["freeze", "check", *SLOTS])
    op = p.parse_args().operation
    if op == "freeze":
        freeze()
    elif op == "check":
        verify()
    else:
        capture(op)
