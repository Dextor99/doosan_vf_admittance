"""B03 offline decision branches from one immutable feedback prefix."""
from contact_sim.observation_queue import project
from policy.recovery_baselines import choose


def split_view(frames, now_ms, deadline_ms, ages, rules, *, stopped=False, reverse=False):
    frozen = tuple(frames)
    branches = {}
    for name in (('W','retry') if reverse else ('retry','W')):
        event = project(list(frozen),stage='C',now_ms=now_ms,deadline_ms=deadline_ms,
                        max_age_ms=ages,stopped=stopped,blind=name=='W')
        branches[name] = (event,choose(name,event,rules))
    return branches
