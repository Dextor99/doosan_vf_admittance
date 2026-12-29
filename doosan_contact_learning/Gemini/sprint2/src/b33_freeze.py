"""Replay and freeze before any B3.3 device session."""
import json
from pathlib import Path
import numpy as np

import b32b_diagnostics as d
import b32b_session as session
import b33_v21 as v

OUT = d.PUBLIC.parent / "b33_grid"
LOCK = OUT / "frozen_v2_1.json"


def spec():
    session.verify()
    return dict(version="v2.1", baseline="02d6058", v2=session.spec(),
                v2_lock_sha256=d.v1.digest(session.LOCK),
                registration_sha256=d.v1.digest(Path(v.__file__)),
                patch="best non-neighbor coarse seed and 180 at final XY; tau 4, subpixel",
                tolerance_deg=20, minimum_gap=.05)


def verify():
    d.require(json.loads(LOCK.read_text()) == spec(), "Unexpected grid calibration/algorithm")


def replay():
    expected = json.loads((d.PUBLIC/"b32b_metrics.json").read_text())
    records = [(k,p,expected["v2"][k]) for k,p,_ in d.history()]
    records += [(k,d.LOCAL/"independent"/k,expected["independent"][k]) for k in session.SLOTS]
    results = {}
    for key, folder, old in records:
        r = v.register(*d.read(folder))
        for field in ("regions","score","height","sd","px2","median_px","p95_px","yaw"):
            d.require(old[field] == r[field], f"{key} changed {field}")
        if old["gap"] is not None:
            d.require(old["gap"] == r["gap"] and old["runner_up"] == r["runner_up"], key)
        failed = v.acceptance(r)
        d.require(failed == [x for x in old["failed"] if x != "ambiguous_yaw"], key)
        results[key] = dict(old=old["failed"], failed=failed, **{k:r[k] for k in
                            ("runner_up","gap","unanimous_starts","rival_source","score","confidence_ok")})
        print(key, failed, r["gap"],r["rival_source"],flush=True)
    d.require(len(results)==22 and {k for k,val in results.items() if val["old"]!=val["failed"]}
              == {"E04","E09"}, "Unexpected acceptance change")
    return results


if __name__ == "__main__":
    manifest = spec()
    results = replay()
    OUT.mkdir(exist_ok=True)
    if LOCK.exists():
        verify()
        d.require(json.loads((OUT/"replay22.json").read_text())==results,"Replay mismatch")
    else:
        d.v1.save(OUT/"replay22.json",results)
        with LOCK.open("x", encoding="utf8", newline="\n") as f:
            f.write(json.dumps(manifest, indent=2, allow_nan=False)+"\n")
