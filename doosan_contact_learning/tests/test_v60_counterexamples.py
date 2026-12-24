"""Constructive scope checks for the single-observation claims."""
import itertools
import unittest
from docs.V60.Doosan_V60_Research_Kit.frontier_menu import solve


def menu(costs, budget=1):
    return solve(dict(actions=list(map(str,range(len(costs[0])))),
                      budget=budget, sensing_cost=0, units="proxy",
                      states=[dict(id=str(i),box=[],costs=row) for i,row in enumerate(costs)]))


class Counterexamples(unittest.TestCase):
    def test_mode_witnesses(self):
        # Each mode has a private infeasible triple. Exhibit a continuous
        # solution after every single deletion, for K=1,...,5.
        for k in range(1,6):
            for missing in range(3*k):
                mode, index = divmod(missing,3)
                x,y = [(1,0),(0,1),(0,0)][index]
                for j in range(3*k):
                    if j != missing and j//3 == mode:
                        self.assertTrue([x<=0,y<=0,x+y>=1][j%3])

    def test_grid(self):
        corners = list(itertools.product([0,1], repeat=2))
        def passes(c,p):
            return sum(abs(x-y) for x,y in zip(c,p)) >= .5
        table = [[1 if passes(c,p) else 'fail' for p in corners] for c in corners]
        self.assertTrue(all(passes(c,(.5,.5)) for c in corners))
        self.assertEqual(menu(table)['status'],'INFEASIBLE')
        for i in range(4):
            self.assertEqual(menu(table[:i]+table[i+1:])['status'],'FEASIBLE')

    def test_unknown_and_equality(self):
        for entry, result in [(1,'FEASIBLE'),(None,'UNKNOWN'),(1.00001,'INFEASIBLE')]:
            self.assertEqual(menu([[entry]])['status'],result)

    def test_correlated_and_lower_clamp(self):
        # Projected coordinate sets agree but no common joint point exists.
        a,b = {(0,0),(1,1)}, {(0,1),(1,0)}
        for i in (0,1):
            self.assertEqual({z[i] for z in a},{z[i] for z in b})
        self.assertFalse(a & b)
        # Nominal coincident points require incompatible actions even at zero.
        self.assertEqual(menu([[1,'fail'],['fail',1]])['status'],'INFEASIBLE')
        for single in ([1,'fail'],['fail',1]):
            self.assertEqual(menu([single])['status'],'FEASIBLE')
