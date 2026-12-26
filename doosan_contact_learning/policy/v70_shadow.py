"""Observation-only JSONL worker. Decisions are offline action indices only."""
import json
import sys
import numpy as np
from .v70_ablation import select

FIELDS = {"now","capture","arrival","clock_offset","ticks","height",
          "axes","frame","wrench","poses"}


def numeric_tree(x):
    if isinstance(x,list):
        return all(numeric_tree(item) for item in x)
    return type(x) in (float,int)


def decide(packet):
    def stop(reason):
        return dict(status="reject",reason=reason,goal=None)

    if not isinstance(packet,dict) or set(packet)!=FIELDS:
        return stop("schema")
    if packet["frame"] is None:
        return stop("missing")
    if packet["axes"]!="fixture_xyz_mm_yaw_deg":
        return stop("coordinates")
    if any(type(packet[k]) is not int for k in ("capture","arrival","now","clock_offset","height")):
        return stop("schema")
    now,exposure,arrival = (packet[k] for k in ("now","capture","arrival"))
    if packet["clock_offset"]!=0 or not 0<=exposure<=arrival<=now:
        return stop("clock")
    if now-exposure>60:
        return stop("stale")
    if (now<102 or packet["ticks"]!=list(range(now-102,now,20))
            or any(type(t) is not int for t in packet["ticks"])):
        return stop("queue")
    try:
        fields = ("frame","wrench","poses")
        if not all(numeric_tree(packet[k]) for k in fields):
            return stop("invalid")
        frame,w,p = (np.asarray(packet[k]) for k in fields)
        if (frame.shape!=(3,) or w.shape!=(6,6) or p.shape!=(6,5) or
                any(a.dtype.kind not in "iuf" or not np.isfinite(a).all() for a in (frame,w,p))):
            return stop("invalid")
        frame,w,p = (a.astype(float) for a in (frame,w,p))
        if (packet["height"] not in (20,30,40) or np.linalg.norm(frame[:2])>7.25
                or abs(frame[2])>9.25 or np.any((p[:,0]<19)|(p[:,0]>66))
                or not np.allclose(np.linalg.norm(p[:,1:],axis=1),1,atol=1e-6)):
            return stop("outside")
        if w[0,2]<=.35:
            return stop("trigger")
        if np.max(np.linalg.norm(w[:,:3],axis=1))>12 or np.max(np.linalg.norm(w[:,3:],axis=1))>.5:
            return stop("load")
        choices,info,_ = select("full",None,frame,w,p,packet["height"],arrival,now)
    except (ValueError,TypeError,OverflowError):
        return stop("invalid")
    if choices["C"] is None:
        return stop("no_candidate")
    return dict(status="candidate",reason=info["status"],goal=choices["C"])


def unique(pairs):
    if len(dict(pairs))!=len(pairs):
        raise ValueError("duplicate key")
    return dict(pairs)


def decode(line):
    try:
        return decide(json.loads(line,object_pairs_hook=unique))
    except (ValueError,OverflowError,RecursionError):
        return dict(status="reject",reason="malformed",goal=None)


if __name__=="__main__":
    for line in sys.stdin:
        print(json.dumps(decode(line),allow_nan=False),flush=True)
