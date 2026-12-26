"""Offline evidence-only scoring for a separately measured V7 trial summary."""
import argparse
import json
from math import isfinite
from pathlib import Path

LIMITS = ("budget_ms","stability_ms","max_depth_error_mm","max_gap_mm","max_slip_mm")
TIMES = ("request_ms","seat_ms","release_ms","separation_ms","retreat_ms",
         "stable_start_ms","stable_end_ms")
METRICS = ("depth_error_mm","gap_mm","slip_mm")
REFS = ("protocol_id","run_id","reset_id","independent_truth_ref","calibration_ref",
        "time_map_ref","stop_log_ref","separation_ref")


def nonnegative(x):
    return type(x) in (float,int) and 0<=x and isfinite(x)


def identifier(value):
    return isinstance(value,str) and bool(value.strip())


def score(record,protocol):
    """Unstarted stays out of denominator. No pass inferred from missing evidence."""
    if not isinstance(record,dict) or type(record.get("started")) is not bool:
        raise ValueError("explicit start flag required")
    if not record["started"]:
        return dict(Y=None,reasons=["unstarted"])
    failures = []
    if record.get("protected_stop") is not False:
        failures.append("stop_or_unknown")
    if not all(identifier(record.get(k)) for k in REFS):
        failures.append("missing_evidence")
    if not isinstance(protocol,dict) or not identifier(protocol.get("protocol_id")) or (
            protocol.get("protocol_id")!=record.get("protocol_id") or
            not all(nonnegative(protocol.get(k)) for k in LIMITS) or
            min(protocol["budget_ms"],protocol["stability_ms"])<=0):
        return dict(Y=0,reasons=failures+["missing_or_mismatched_protocol"])
    for flag in ("independent_measurement","released","separated","retracted","stable","window_complete"):
        if record.get(flag) is not True:
            failures.append(flag+"_unverified")
    if not all(nonnegative(record.get(k)) for k in TIMES):
        failures.append("missing_time")
    else:
        times = [record[k] for k in TIMES]
        if times!=sorted(times):
            failures.append("out_of_order")
        if times[-1]-times[-2]<protocol["stability_ms"]:
            failures.append("short_window")
        if times[-1]-times[0]>protocol["budget_ms"]:
            failures.append("timeout")
    for k in METRICS:
        if not nonnegative(record.get(k)) or record[k]>protocol["max_"+k]:
            failures.append(k)
    return dict(Y=int(not failures),reasons=failures)


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("protocol",type=Path)
    parser.add_argument("record",type=Path)
    args = parser.parse_args()
    print(json.dumps(score(json.loads(args.record.read_text()),json.loads(args.protocol.read_text()))))
