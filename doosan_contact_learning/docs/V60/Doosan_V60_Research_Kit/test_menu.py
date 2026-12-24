import unittest,json
from pathlib import Path
from frontier_menu import solve
class Cases(unittest.TestCase):
    def setUp(self):
        self.d=json.loads(Path(__file__).with_name('menu_example.json').read_text())
    def test_three(self):
        self.assertEqual(solve(self.d)['status'],'INFEASIBLE')
    def test_missing(self):
        self.d['states'][2]['costs'][0]=None
        self.assertEqual(solve(self.d)['status'],'UNKNOWN')
    def test_separated(self):
        self.d['states'][2]['box']=[[1.01,2]]
        self.assertEqual(solve(self.d)['status'],'FEASIBLE')
        self.d['budget']=5.99
        self.assertEqual(solve(self.d)['status'],'INFEASIBLE')
    def test_touching(self):
        self.d['states'][2]['box']=[[1,2]]
        self.assertEqual(solve(self.d)['status'],'INFEASIBLE')
    def test_limit(self):
        self.assertEqual(solve(self.d,max_cells=0)['status'],'UNKNOWN')
    def test_empty_signal(self):
        for s in self.d['states']: s['box']=[]
        self.assertEqual(solve(self.d)['status'],'INFEASIBLE')
    def test_2d(self):
        for s in self.d['states']: s['box'].append([0,3])
        self.d['states'][1]['box'][1]=[-1,-.1]
        self.assertEqual(solve(self.d)['status'],'FEASIBLE')
    def test_missing_redundant(self):
        self.d['states'][2]['box']=[[1.01,2]]
        self.d['states'][0]['costs'][2]=None
        self.assertEqual(solve(self.d)['status'],'FEASIBLE')
if __name__=='__main__':
    unittest.main()
