import itertools
import math
import unittest
from experiments.v60_uncertainty import bound,run
from experiments.v60_decision_theory import analyze


class Uncertainty(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.cases=run()['cases']

    def test_examples(self):
        expected={'outer_spurious_overlap':'UNKNOWN','witnessed_conflict':'INFEASIBLE',
                  'separated_pass_at_deadline':'FEASIBLE','unknown_action':'UNKNOWN',
                  'uncertain_fee':'UNKNOWN','empirical_coverage':'FEASIBLE',
                  'empty_inner':'UNKNOWN','missing_extra_channel':'INFEASIBLE'}
        for key,val in expected.items():self.assertEqual(self.cases[key]['result']['status_under_assumptions'],val)
        self.assertEqual(self.cases['empty_inner']['result']['lower_total'],0)
        self.assertEqual(self.cases['empirical_coverage']['result']['coverage_evidence'],'empirical')
        self.assertFalse(self.cases['empirical_coverage']['result']['empirical_is_deterministic'])

    def test_outer_false_conflict_two_possible_worlds(self):
        c=self.cases['outer_spurious_overlap']['input']
        actual_good=c['inner']
        actual_bad={'s1':[('x','m1')],'s2':[('x','m1'),('y','m2')]}
        exact={s:{a:(v[0] if v[0] is not None else None) for a,v in row.items()} for s,row in c['costs'].items()}
        for obs,expected in [(actual_good,True),(actual_bad,False)]:
            self.assertEqual(analyze(c['states'],c['actions'],obs,exact,{'VF':0,'VFM':0},'VF',2)['guaranteed'],expected)
        self.assertEqual(self.cases['outer_spurious_overlap']['result']['status_under_assumptions'],'UNKNOWN')

    def test_same_reading_can_hide_uncovered_state(self):
        model=analyze(['s1'],['a'],{'s1':[('x','m')]},{'s1':{'a':1}},{'VF':0,'VFM':0},'VF',1)
        self.assertTrue(model['guaranteed'])
        truth=analyze(['s1','s2'],['a'],{'s1':[('x','m')],'s2':[('x','m')]},
                      {'s1':{'a':1},'s2':{'a':None}},{'VF':0,'VFM':0},'VF',1)
        self.assertFalse(truth['guaranteed'])

    def test_exhaustive_model_completion(self):
        states=['s1','s2']; actions=['a','b']; rec=[('x','z'),('y','z')]
        options=[[],rec[:1],rec[1:],rec]
        true_options=options[1:]
        intervals=[[1,1],[None,None],[1,None]]
        outer={s:rec for s in states}; budget=1
        for inn1,inn2 in itertools.product(options,repeat=2):
            inner=dict(zip(states,(inn1,inn2)))
            for spec in itertools.product(intervals,repeat=4):
                costs={s:{a:spec[2*i+j] for j,a in enumerate(actions)} for i,s in enumerate(states)}
                output=bound(states,actions,inner,outer,costs,[0,0],'VF',budget)
                lo=math.inf if output['lower_total'] is None else output['lower_total']
                hi=math.inf if output['upper_total'] is None else output['upper_total']
                feasible_costs=[[1] if p==[1,1] else [None] if p==[None,None] else [1,None] for p in spec]
                for obs1,obs2 in itertools.product(true_options,repeat=2):
                    if not set(inn1)<=set(obs1) or not set(inn2)<=set(obs2):continue
                    observations=dict(zip(states,(obs1,obs2)))
                    for actual in itertools.product(*feasible_costs):
                        cost={s:{a:actual[2*i+j] for j,a in enumerate(actions)} for i,s in enumerate(states)}
                        exact=analyze(states,actions,observations,cost,{'VF':0,'VFM':0},'VF',budget)
                        val=math.inf if exact['threshold'] is None else exact['threshold']
                        self.assertLessEqual(lo,val)
                        self.assertLessEqual(val,hi)
                        if output['status_under_assumptions']=='FEASIBLE':self.assertTrue(exact['guaranteed'])
                        if output['status_under_assumptions']=='INFEASIBLE':self.assertFalse(exact['guaranteed'])

    def test_reject_bad_bounds(self):
        c=self.cases['outer_spurious_overlap']['input']
        with self.assertRaises(ValueError):
            bound(c['states'],c['actions'],{'s1':[('no','no')],'s2':[]},c['outer'],c['costs'],[0,0],'VF',2)
        costs={s:{a:list(v) for a,v in row.items()} for s,row in c['costs'].items()}
        costs['s1']['a']=[2,1]
        with self.assertRaises(ValueError):bound(c['states'],c['actions'],c['inner'],c['outer'],costs,[0,0],'VF',2)

    def test_existing_outer_box_solver_cannot_prove_real_conflict(self):
        from docs.V60.Doosan_V60_Research_Kit.frontier_menu import solve
        # Two different physical point observations are both contained in [0,1].
        data={'actions':['a','b'],'units':'synthetic','budget':2,'sensing_cost':0,
              'states':[{'id':'s1','box':[[0,1]],'costs':[1,'fail']},
                        {'id':'s2','box':[[0,1]],'costs':['fail',1]}]}
        outer=solve(data)
        self.assertEqual(outer['status'],'INFEASIBLE')
        result=self.cases['outer_spurious_overlap']['result']
        self.assertEqual(result['status_under_assumptions'],'UNKNOWN')
        data['states'][0]['box']=[[0,0]]
        data['states'][1]['box']=[[1,1]]
        self.assertEqual(solve(data)['status'],'FEASIBLE')
