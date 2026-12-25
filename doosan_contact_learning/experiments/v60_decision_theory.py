"""Finite decision-oriented sensing model. Synthetic examples, no robot access."""
import json
import math

MODES = ('VF', 'VFM')


def validate(states, actions, observations, costs, fees):
    if not states or not actions or len(set(states)) != len(states) or len(set(actions)) != len(actions):
        raise ValueError('state and action sets must be nonempty and unique')
    if set(observations) != set(states) or set(costs) != set(states) or set(fees) != set(MODES):
        raise ValueError('missing or unexpected state or fee')
    for state in states:
        records=observations[state]
        if not records or any(not isinstance(r, (tuple, list)) or len(r)!=2 or not all(isinstance(v,str) for v in r) for r in records):
            raise ValueError('each state requires nonempty joint (VF, moment) records')
        if set(costs[state]) != set(actions): raise ValueError('every action requires a cost')
        if any(v is not None and (isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) or v<0) for v in costs[state].values()):
            raise ValueError('cost must be finite nonnegative or None for failure')
    if any(isinstance(f,bool) or not isinstance(f,(int,float)) or not math.isfinite(f) or f<0 for f in fees.values()):
        raise ValueError('fees must be finite and nonnegative')


def analyze(states,actions,observations,costs,fees,mode,budget):
    """Return exact finite-model worst-case cost and action per allowed reading.

    The records are full joint observations. No model outside these records is
    assigned an action. None represents unsuccessful outcome with infinite cost.
    """
    validate(states,actions,observations,costs,fees)
    if mode not in MODES or not isinstance(budget,(int,float)) or isinstance(budget,bool) or not math.isfinite(budget) or budget<0:
        raise ValueError('invalid mode or finite nonnegative budget')
    groups={}
    for state in states:
        for vf,moment in observations[state]:
            key=(vf,) if mode=='VF' else (vf,moment)
            groups.setdefault(key,set()).add(state)
    rows=[]
    for key, group in sorted(groups.items()):
        ranked=[]
        for action in actions:
            worst=max(math.inf if costs[s][action] is None else costs[s][action] for s in group)
            ranked.append((worst,action))
        best,action=min(ranked)
        rows.append(dict(observation=list(key),states=sorted(group), action=None if math.isinf(best) else action,
                         worst_followup=None if math.isinf(best) else best,
                         meets_budget=bool(best+fees[mode]<=budget)))
    values=[math.inf if r['worst_followup'] is None else r['worst_followup'] for r in rows]
    worst=max(values)
    return dict(mode=mode,fee=fees[mode],budget=budget,groups=rows,
                threshold=None if math.isinf(worst) else worst+fees[mode],
                guaranteed=all(r['meets_budget'] for r in rows))


def main():
    states=['left','right'];actions=['left','right','common']
    obs={'left':[('ambiguous','negative')], 'right':[('ambiguous','positive')]}
    costs={'left':{'left':2,'right':None,'common':6},
           'right':{'left':None,'right':2,'common':6}}
    conditions={
      'moment_changes_action':(costs,{'VF':0,'VFM':1},4),
      'shared_action_is_sufficient':({s:dict(c,common=2) for s,c in costs.items()},{'VF':0,'VFM':1},4),
      'extra_sensing_is_too_slow':(costs,{'VF':0,'VFM':5},6),
      'boundary_equal':(costs,{'VF':0,'VFM':1},3),
      'singleton_impossible':({**costs,'right':dict.fromkeys(actions,None)},{'VF':0,'VFM':1},10),
    }
    result={}
    for name,(cost,fees,budget) in conditions.items():
        result[name]={'input':dict(costs=cost,fees=fees,budget=budget),
                      'modes':{mode:analyze(states,actions,obs,cost,fees,mode,budget) for mode in MODES}}
    tri_states=['s1','s2','s3']; tri_actions=['A','B','C']
    tri_obs={'s1':[('a','z'),('b','z')], 's2':[('b','z'),('c','z')], 's3':[('a','z'),('c','z')]}
    tri_cost={'s1':{'A':1,'B':1,'C':None},'s2':{'A':None,'B':1,'C':1},'s3':{'A':1,'B':None,'C':1}}
    overlap=dict(states=tri_states,actions=tri_actions,observations=tri_obs,costs=tri_cost,
                 result=analyze(tri_states,tri_actions,tri_obs,tri_cost,{'VF':0,'VFM':0},'VF',1))
    return {'pairwise_overlap_counterexample':overlap, 'scope':'finite synthetic states and joint observations, arbitrary time units, illustrative only',
            'states':states,'actions':actions,'observations':obs,'cases':result}


if __name__=='__main__': print(json.dumps(main(),indent=2,allow_nan=False))
