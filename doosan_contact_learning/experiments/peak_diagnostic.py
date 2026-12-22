"""Collect R2 diagnostic branches only after pinning all R2 calibration scores."""
import argparse
from pathlib import Path
import json

from .peak_data import CONFIG, inputs, jobs, read, collect
from .records import _sha256, _write_json, record_run

FROZEN = "2fc656dbadcf302ae794dcbdae3fbf34d3a4ae1cbcb0dac77e2a9df37df8e57d"


def verify(cal, selected, cfg):
    ids = {job[2]["group_id"] for job in selected}
    if (cal["config"] != cfg or cal["action_release"] is not False
            or len(set(cal["ids"])) != 42 or len(ids) != 42 or ids.intersection(cal["ids"])):
        raise ValueError("wrong calibration or diagnostic overlap")


def run(calibration):
    with record_run("peak_diagnostic", CONFIG) as rec:
        cfg = rec.parameters
        plan, split, settings, *_ = inputs(cfg)
        meta = json.loads((calibration/"manifest.json").read_bytes())
        if (meta["stage"] != "peak_calibrate" or meta["status"] != "completed"
                or _sha256(calibration/"calibration.json") != FROZEN):
            raise ValueError("unfrozen calibration")
        cal = read(calibration, meta, "calibration.json")
        verify(cal, jobs(plan, split, settings, rec.path, "diagnostic"), cfg)
        _write_json(rec.path/"calibration.json", cal)
        rec.event("calibration_verified", FROZEN)
        rec.summary.update(calibration=calibration.name, calibration_sha256=FROZEN)
        collect(rec, "diagnostic", plan, split, settings)
    return rec.path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("calibration", type=Path)
    print(run(parser.parse_args().calibration))
