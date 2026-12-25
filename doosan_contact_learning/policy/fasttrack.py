"""Offline FastTrack development gate. Only pre-decision measurements enter routing."""
from dataclasses import dataclass
from math import cos, radians, sin, hypot, copysign, isfinite
from statistics import mean
from policy.recovery_baselines import Action, choose

SLOT = 5


@dataclass(frozen=True)
class Prefix:
    vision: tuple  # mm, mm, degrees
    tracking_error: tuple  # measured robot coordinates minus executed command


def margin(observation):
    x,y,yaw = observation.vision
    dx,dy,da = observation.tracking_error
    if not all(isfinite(v) for v in (x,y,yaw,dx,dy,da)):
        raise ValueError('nonfinite prefix')
    length = hypot(x,y)
    scale = 1-2/length if length else 1
    x,y = x*scale+dx,y*scale+dy
    angle = yaw+da-(copysign(6,yaw) if abs(yaw)>=3 else 0)
    # Exact worst support over the two-degree angular interval at each vertex.
    worst = float('inf')
    for n in (0,*range(65,296,10)):
        distance = min(abs((n-angle-p+180)%360-180) for p in range(60,301,10))
        support = 25*cos(radians(max(0,distance-2)))
        bound = 14.5 if not n else 25*cos(radians(5))+2
        worst = min(worst,bound-support-x*cos(radians(n))-y*sin(radians(n))-1)
    return worst


def stratum(obs):
    return 'covered' if margin(obs)>=0 else 'ambiguous'


def fit(paired):
    """One (high,probe) pair per historical parent and latency in this stratum."""
    if not paired:
        return None
    rows = list(zip(*paired))
    def profile(group):
        return dict(pass_rate=mean(int(r['reason']=='ok') for r in group),
                    time=mean(int(r['elapsed_ms']) for r in group),
                    impulse=mean(float(r['impulse_ns']) for r in group))
    return dict(parents=len(paired)//2,high=profile(rows[0]),probe=profile(rows[1]))


def route(obs, remaining_ms, model, rules):
    """Budget at A submission. Delay reserve is historical, never this trial's latency."""
    high = rules.settle_ms+rules.delay_ms+rules.correction_ms+rules.finish_ms+SLOT
    if remaining_ms < high:
        return Action('exit','insufficient_time')
    if remaining_ms < high+2*rules.travel_ms+SLOT:
        return Action('look','reserve')
    layer = model.get(stratum(obs))
    if not layer or layer['parents']<8:
        return Action('look','sparse')
    h,p = layer['high'],layer['probe']
    if p['pass_rate']<h['pass_rate'] or p['impulse']>h['impulse']:
        return Action('look','quality')
    if p['time']>=h['time']:
        return Action('look','no_saving')
    return Action('probe','predicted_saving')


def select(event, obs, model, rules):
    if event is None:
        return None
    if event.stage=='A':
        return route(obs,event.remaining_ms,model,rules)
    return choose('retry' if event.stage=='B' else 'B5',event,rules)
