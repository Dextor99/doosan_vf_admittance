"""T38c v1. Offline waypoint adapter, no axial compliance or claim of replication."""
from math import cos, hypot, pi, sin
from time import perf_counter_ns

from tasks.interfaces import Candidate
from . import episode
from .peg_dual import save
from .records import record_run


def waypoint(k, center, previous, pitch=.0005, cap=.000125):
    r = pitch*k/10
    if r > .001 or k < 1:
        raise ValueError("outside adapted search")
    angle = 2*pi*k/10
    dx = center[0]+r*cos(angle)-previous[0]
    dy = center[1]+r*sin(angle)-previous[1]
    scale = cap/max(cap, hypot(dx, dy))
    return Candidate(f"spiral_{k}", (dx*scale, dy*scale, 0.))


def run():
    with record_run("spiral_trial", episode.CONFIG) as rec:
        rows = []
        for case in episode.cases(rec.parameters):
            if case.task != "peg":
                continue
            env = episode.Peg(case)
            position = (0., 0.)
            initial = env.outcome()
            flags = episode.terminal(initial, env.failure)
            if flags:
                rows.append(dict(group=case.group, k=0, exit=flags[0], **initial))
                continue
            for k in range(1, env.limit+1):
                start = perf_counter_ns()
                if k == 1:
                    x, y, _ = env.view()["vision"]["values"][-1]["tip_m"]
                    center = (-x, -y)
                action = waypoint(k, center, position)
                ms = (perf_counter_ns()-start)/1e6
                if ms < 50:
                    env.advance(action)
                    position = tuple(a+b for a,b in zip(position, action.delta))
                result = env.outcome()
                flags = (["decision_timeout"] if ms >= 50 else
                         episode.terminal(result, env.failure, k == env.limit))
                rows.append(dict(group=case.group, k=k, compute_ms=ms, dx=action.delta[0],
                                 dy=action.delta[1], exit=flags[0] if flags else "", **result))
                if flags:
                    break
        save(rec.path/"trial.csv", rows)
        rec.summary.update(version="spiral_adapter_v1", training=False, action_release=False,
                           exits=[r["exit"] for r in rows if r["exit"]])
    return rec.path


if __name__ == "__main__":
    print(run())
