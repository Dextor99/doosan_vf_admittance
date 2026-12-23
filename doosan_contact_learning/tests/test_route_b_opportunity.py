import unittest
from experiments.route_b_opportunity import audit,fixed_order


class OpportunityTests(unittest.TestCase):
    def setUp(self):
        self.s = [dict(group_id="s",allowed="2",G="a",B2="b",P="a")]
        self.m = [dict(group_id="s",action=k,allowed="True",actual_ok="True") for k in "ab"]
        self.y = [dict(group_id="s",action=k,p1=p,Y=y,completed=c)
                  for k,p,y,c in (("a",.3,-1,"False"),("b",.2,1,"True"))]

    def test_future_split_and_strong_baseline(self):
        _,groups,_ = audit("S",self.s,self.m,self.y)
        self.assertTrue(groups[0]["reversal"] and groups[0]["split"])
        self.assertEqual(groups[0]["gap_best"],0)
        self.m[0]["actual_ok"] = "False"
        self.assertFalse(audit("S",self.s,self.m,self.y)[1][0]["split"])

    def test_missing_or_rejected(self):
        with self.assertRaises(ValueError):
            audit("S",self.s,self.m,self.y[:1])
        self.m[0]["allowed"] = "False"
        with self.assertRaises(ValueError):
            audit("S",self.s,self.m,self.y)

    def test_order_conflict(self):
        rows = [dict(parent=i,action=a,mean_Y=float(i==a)) for i in "ab" for a in "ab"]
        self.assertEqual(fixed_order(rows)[1],.5)
        self.assertEqual(fixed_order(rows[:3])[1],0)

    def test_no_release_credit(self):
        labels = [dict(r,first=r["action"],constrained="True",completed="False") for r in self.y]
        actions,groups,_ = audit("I",self.s,self.m,labels)
        self.assertEqual(sum(a["reached"] for a in actions),2)
        self.assertFalse(groups[0]["split"])
