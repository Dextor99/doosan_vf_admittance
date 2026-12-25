"""Finite joint-observation inner/outer bounds, offline synthetic examples only."""
import copy
import json
import math
from .v60_decision_theory import analyze


def bound(states, actions, inner, outer, costs, fee, mode, budget, coverage='unverified'):
    """Conditional bounds. None cost endpoint denotes +infinity; [0,None] is unknown.

    Inputs assert inner subset actual subset outer and lower <= actual <= upper.
    Coverage is metadata about evidence, never inferred from sample data.
    """
    if coverage not in ('deterministic','empirical','unverified'):
        raise ValueError('invalid coverage evidence')
    if set(inner)!=set(states) or set(outer)!=set(states) or set(costs)!=set(states):
        raise ValueError('state keys must match')
    if not isinstance(fee,(tuple,list)) or len(fee)!=2 or any(isinstance(x,bool) or not isinstance(x,(int,float)) or not math.isfinite(x) or x<0 for x in fee) or fee[0]>fee[1]:
        raise ValueError('fee bounds must be ordered, finite and nonnegative')
    low={}; high={}
    for state in states:
        if not outer[state] or not all(isinstance(z,(tuple,list)) and len(z)==2 and all(isinstance(v,str) for v in z) for z in outer[state]+inner[state]):
            raise ValueError('outer records must be nonempty joint string pairs')
        if not {tuple(z) for z in inner[state]} <= {tuple(z) for z in outer[state]}:
            raise ValueError('inner observations must be contained in outer')
        if set(costs[state])!=set(actions):raise ValueError('all action costs required')
        low[state]={};high[state]={}
        for action in actions:
            pair=costs[state][action]
            if not isinstance(pair,(tuple,list)) or len(pair)!=2:raise ValueError('cost endpoints required')
            l,u=pair
            if any(x is not None and (isinstance(x,bool) or not isinstance(x,(int,float)) or not math.isfinite(x) or x<0) for x in pair):
                raise ValueError('invalid cost endpoint')
            if (math.inf if l is None else l)>(math.inf if u is None else u):raise ValueError('cost bounds reversed')
            low[state][action]=l; high[state][action]=u
    upper=analyze(states,actions,outer,high,{'VF':fee[1],'VFM':fee[1]},mode,budget)
    inner_states=[s for s in states if inner[s]]
    if inner_states:
        lower=analyze(inner_states,actions,{s:inner[s] for s in inner_states},
                      {s:low[s] for s in inner_states},{'VF':fee[0],'VFM':fee[0]},mode,budget)
        lower_value=lower['threshold']
    else:
        # At least one actual record exists and all costs are nonnegative.
        lower=None; lower_value=fee[0]
    upper_value=upper['threshold']
    lo=math.inf if lower_value is None else lower_value
    hi=math.inf if upper_value is None else upper_value
    if lo>hi+1e-9:raise AssertionError('lower bound exceeds upper bound')
    status='FEASIBLE' if hi<=budget else 'INFEASIBLE' if lo>budget else 'UNKNOWN'
    return dict(status_under_assumptions=status,coverage_evidence=coverage,
                empirical_is_deterministic=False,mode=mode,budget=budget,
                lower_total=lower_value,upper_total=upper_value,
                infinity_encoding='null',inner_analysis=lower,outer_analysis=upper)


def run():
    states=['s1','s2'];actions=['a','b']; fees=[0,0];B=2
    costs={'s1':{'a':[1,1],'b':[None,None]},'s2':{'a':[None,None],'b':[1,1]}}
    separated={'s1':[('x','m1')],'s2':[('y','m2')]}
    overlap={'s1':[('x','m1')],'s2':[('x','m1')]}
    inflated={'s1':[('x','m1'),('y','m2')],'s2':[('x','m1'),('y','m2')]}
    cases={}
    def add(name,i,o,c=costs,f=fees,mode='VF',budget=B,coverage='unverified'):
        cases[name]={'input':dict(states=states,actions=actions,inner=i,outer=o,costs=c,
                                  fee=f,mode=mode,budget=budget,coverage=coverage),
                     'result':bound(states,actions,i,o,c,f,mode,budget,coverage)}
    add('outer_spurious_overlap',separated,inflated)
    add('witnessed_conflict',overlap,overlap)
    add('separated_pass_at_deadline',separated,separated,budget=1)
    c=copy.deepcopy(costs); c['s1']['a']=[0,None]
    add('unknown_action',separated,separated,c)
    add('uncertain_fee',separated,separated,costs,[0,2])
    add('empirical_coverage',separated,separated,coverage='empirical')
    add('empty_inner',{'s1':[],'s2':[]},inflated)
    lost={'s1':[('x','lost')],'s2':[('x','lost')]}
    add('missing_extra_channel',lost,lost,mode='VFM')
    return dict(scope='synthetic finite records, assumed bounds; abstract time units',cases=cases)


if __name__=='__main__':print(json.dumps(run(),indent=2,allow_nan=False))
