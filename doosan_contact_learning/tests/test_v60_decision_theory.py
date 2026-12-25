import itertools
import math
import unittest
from experiments.v60_decision_theory import analyze,main


class DecisionTheory(unittest.TestCase):
    def test_declared_cases(self):
        examples=main()
        cases=examples['cases']
        def g(name,mode):return cases[name]['modes'][mode]['guaranteed']
        self.assertFalse(g('moment_changes_action','VF'))
        self.assertTrue(g('moment_changes_action','VFM'))
        self.assertTrue(g('shared_action_is_sufficient','VF'))
        self.assertTrue(g('shared_action_is_sufficient','VFM'))
        self.assertTrue(g('extra_sensing_is_too_slow','VF'))
        self.assertFalse(g('extra_sensing_is_too_slow','VFM'))
        self.assertTrue(g('boundary_equal','VFM'))
        self.assertIsNone(cases['singleton_impossible']['modes']['VFM']['threshold'])
        pair=examples['pairwise_overlap_counterexample']
        self.assertTrue(pair['result']['guaranteed'])
        self.assertEqual({tuple(x['states']) for x in pair['result']['groups']},
                         {('s1','s2'),('s1','s3'),('s2','s3')})

    def test_exhaustive_against_all_policies(self):
        states=['s0','s1'];actions=['a0','a1']; fees={'VF':0,'VFM':1}; budget=2
        possible=[('x','u'),('x','v')]
        nonempty=[list(v) for size in (1,2) for v in itertools.combinations(possible,size)]
        for obs0,obs1 in itertools.product(nonempty,repeat=2):
            observations={'s0':obs0,'s1':obs1}
            for values in itertools.product((None,1,2),repeat=4):
                costs={s:{a:values[2*i+j] for j,a in enumerate(actions)} for i,s in enumerate(states)}
                for mode in ('VF','VFM'):
                    keys=sorted({(r[0],) if mode=='VF' else tuple(r) for rs in observations.values() for r in rs})
                    feasible=False
                    for policy in itertools.product(actions,repeat=len(keys)):
                        mapping=dict(zip(keys,policy))
                        if all(costs[s][mapping[(r[0],) if mode=='VF' else tuple(r)]] is not None and
                               costs[s][mapping[(r[0],) if mode=='VF' else tuple(r)]]+fees[mode]<=budget
                               for s in states for r in observations[s]):
                            feasible=True
                            break
                    self.assertEqual(analyze(states,actions,observations,costs,fees,mode,budget)['guaranteed'],feasible)

    def test_joint_observations_preserve_correlation(self):
        states=['s0','s1']; actions=['a','b']; obs={'s0':[('0','0'),('1','1')],'s1':[('0','1'),('1','0')]}
        costs={'s0':{'a':1,'b':None},'s1':{'a':None,'b':1}}; fees={'VF':0,'VFM':0}
        self.assertFalse(analyze(states,actions,obs,costs,fees,'VF',1)['guaranteed'])
        self.assertTrue(analyze(states,actions,obs,costs,fees,'VFM',1)['guaranteed'])
        self.assertEqual(len(analyze(states,actions,obs,costs,fees,'VFM',1)['groups']),4)

    def test_invalid_model(self):
        with self.assertRaises(ValueError): analyze(['s'],['a'],{'s':[]},{'s':{'a':0}},{'VF':0,'VFM':0},'VF',1)
        with self.assertRaises(ValueError): analyze(['s'],['a'],{'s':[('z','m')]},{'s':{'a':-1}},{'VF':0,'VFM':0},'VF',1)
        with self.assertRaises(ValueError): analyze(['s'],['a'],{'s':[('z','m')]},{'s':{'a':math.inf}},{'VF':0,'VFM':0},'VF',1)

    def test_existing_box_solver_crosscheck(self):
        from docs.V60.Doosan_V60_Research_Kit.frontier_menu import solve
        a=main()['cases']
        for case in a.values():
            for mode in ('VF','VFM'):
                inputs=case['input']; costs=inputs['costs']; fees=inputs['fees']
                rows=[]
                for state,coord in [('left',-1),('right',1)]:
                    box=[[0,0]] + ([[coord,coord]] if mode=='VFM' else [])
                    rows.append(dict(id=state,box=box,costs=[costs[state][x] if costs[state][x] is not None else 'fail' for x in ('left','right','common')]))
                result=solve(dict(actions=['left','right','common'],states=rows,
                                  budget=inputs['budget'],sensing_cost=fees[mode],units='synthetic'))
                ours=case['modes'][mode]
                self.assertEqual(result['status']=='FEASIBLE',ours['guaranteed'])
                self.assertEqual(result['conservative']['total'],ours['threshold'] if ours['threshold'] is not None else 'infeasible')
