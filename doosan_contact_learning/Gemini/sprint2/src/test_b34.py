"""Offline regression of the read-only S1 adapter and B3.4 tolerance checks."""
import unittest
import numpy as np
import b34_phase_design as b


class PhaseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p,cls.n,cls.proxy=b.budgets()
        cls.design=cls.p[b.DESIGN]

    def test_source_and_sensitivity(self):
        self.assertEqual(sum(self.n.values()),237)
        self.assertEqual(sum(n==10 for n in self.n.values()),17)
        self.assertEqual(min(self.n.values()),7)
        np.testing.assert_allclose(self.p["A_median10_n7"],[.272508,1.475488],atol=1e-5)
        np.testing.assert_allclose(self.p["A_mean10_n7"],[.316742,1.019415],atol=1e-5)
        np.testing.assert_allclose(self.design,[1.126137,1.989907],atol=1e-5)
        np.testing.assert_allclose(self.p["C_rss_B_single"],np.hypot(self.proxy,self.p["B_single"]))

    def test_frozen_equivalence_no_global_patch(self):
        orig=b.geo.cad
        self.assertEqual([r["tier"] for r in b.reference_checks()],[3,2,1]*2)
        self.assertIs(b.pg.solve.__globals__["cad"],orig)
        self.assertIs(b.geo.probability.__globals__["cad"],orig)
        self.assertIs(b.kernel("D")[0].__code__,b.pg.solve.__code__)
        self.assertIs(b.kernel("D")[1].__code__,b.geo.probability.__code__)
        self.assertIs(b.pg.common_lp,b.cf.common_lp)
        self.assertEqual(b.pg.tier(False,.50),2)

    def test_stroke_is_binding(self):
        n=np.vstack([np.eye(2),-np.eye(2)])
        offset=np.array([[10.,0.]])
        limits=np.ones(4)
        self.assertLess(b.cf.common_lp(n,limits,offset)[0][2],0)
        self.assertGreater(b.cf.common_lp(n,limits,offset,False)[0][2],0)
        self.assertEqual(len(b.cf.CAPTURE),16)
        self.assertEqual(len(b.cf.STROKE),64)

    def test_empty_rigid_polygon_never_expanded(self):
        for name in b.NAMES:
            x=b.certify(name,*self.design,.4,0)
            y=b.certify(name,*self.design,.4,.5)
            self.assertFalse(y["certified"])
            self.assertAlmostEqual(x["margin_mm"],y["margin_mm"])
            self.assertGreater(b.loss(name),.12)

    def test_machining_tiers_and_jaws(self):
        for name in b.NAMES:
            p,n,h=b.profile(name)
            self.assertTrue(np.all(p@n.T<=h+1e-8))
            self.assertLess(min(np.ptp(p,axis=0))+.30,70.)
            for i,(c,w) in enumerate(b.SCHEMES,1):
                self.assertEqual(b.route(name,self.design,c,w)["tier"],i)
                self.assertEqual(b.bracket(name,self.design,c,w,True)["tier_bounds"],[i,i])
            self.assertTrue(b.certify(name,*self.design,2.85,0)["certified"])
        self.assertEqual(b.bracket("D",self.design,.4,.5)["tier_bounds"],[2,3])
        self.assertEqual(b.bracket("R84",self.design,.4,.5)["tier_bounds"],[3,3])
        self.assertEqual(b.bracket(b.G4,self.design,.4,.5)["tier_bounds"],[2,3])

    def test_tight_slot_is_budget_dependent(self):
        a=b.route("D",self.p["A_median10"],.4,.5)
        self.assertEqual(a["tier"],2)
        self.assertEqual(b.route("D",self.design,.4,.5)["tier"],3)


if __name__=="__main__":
    unittest.main()
