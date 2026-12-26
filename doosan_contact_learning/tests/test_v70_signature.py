import unittest
import numpy as np
from policy.v70_signature import classify
from experiments.v70_boundary import boundary, slack
from experiments.v70_confusion import counts


class SignatureTests(unittest.TestCase):
    def setUp(self):
        self.w = np.tile([0.,0.,1.,0.,-.022,0.],(6,1))
        self.p = np.tile([50.,1.,0.,0.,0.],(6,1))

    def test_guard(self):
        d,ix,_ = classify(self.w,self.p,30)
        np.testing.assert_allclose(d,[1,0])
        np.testing.assert_array_equal(ix,np.arange(1,6))
        self.assertIsNone(classify(self.w,self.p,40)[0])
        self.p[3,0] = 41
        self.assertEqual(classify(self.w,self.p,20)[2]["status"],"rim_possible")

    def test_trigger(self):
        self.w[3:,2] = 0
        self.assertEqual(list(classify(self.w,self.p,30)[1]),[0])
        self.w[0,2] = 0
        self.assertIsNone(classify(self.w,self.p,30)[0])

    def test_mask(self):
        self.w[:,3:] = np.nan
        a = classify(self.w,self.p,30,moment=False)
        self.assertIsNone(a[0])
        self.assertEqual(a[2],classify(self.w[:,:3],self.p,30,moment=False)[2])
        with self.assertRaises(ValueError):
            classify(self.w,self.p,30)

    def test_angle(self):
        beta = boundary(3)
        self.assertAlmostEqual(beta,4.106967,places=5)
        self.assertAlmostEqual(min(slack(-beta,3)),0)
        self.assertGreater(boundary(3,True),beta)

    def test_exit(self):
        self.assertEqual(counts("a",[(".1",True),("0",True),("",False),(".2",False)]),
                         dict(group="a",TP=1,FP=1,FN=1,TN=0,exit=1))
