import json
import unittest
import numpy as np
from experiments.active_probe import config, motion
from experiments.size_review import CFG, choose, design, geometry, routes, aggregate, FIELDS


class ProbeSizeTests(unittest.TestCase):
    def test_parent_crossing(self):
        cfg = json.loads(CFG.read_bytes())
        cases = list(design(cfg))
        self.assertEqual(len(cases),48)
        for i in range(0,48,4):
            block = cases[i:i+4]
            self.assertEqual(len({(c["offset"],c["slot_error"]) for c in block}),4)
            for k in ("x","tool_yaw","clearance_m"):
                self.assertEqual(len({c[k] for c in block}),1)

    def test_targets(self):
        for a in (28,40,52):
            steps = motion(np.zeros(4),"probe",probe_x=a*1e-6)
            self.assertAlmostEqual(steps[-1][0][0],a*1e-6)
            self.assertEqual(sum(n for _,n in steps),240)

    def test_geometry_direction(self):
        model = config("placement")
        q,r = geometry(model,[28,40,52],0.,np.array([-14.,0.,14.]),4)
        self.assertTrue((q+r<=1+1e-12).all())
        np.testing.assert_array_equal(choose(q,r,.1),[3,2,1])
        with self.assertRaises(ValueError):
            geometry(model,[28],0.,np.array([25.]),4)

    def test_risk_and_tie(self):
        q = np.array([[.3,.6],[.5,.5],[0.,0.],[.3,.5]])
        r = np.array([[.1,.2],[0.,0.],[0.,0.],[.3,.4]])
        np.testing.assert_array_equal(choose(q,r,.1),[1,1,0,0])

    def test_routes_do_not_take_late_reading(self):
        q = np.array([3,2,0])
        result = routes(np.array([0.,11.,0.]),np.array([.003,0.,0.]),q,q,q,[28,40,52])
        np.testing.assert_array_equal(result["predicted"],[0,2,0])
        np.testing.assert_array_equal(result["wrist"],[3,0,0])
        np.testing.assert_array_equal(result["force_40"],[0,2,2])

    def test_block_resampling(self):
        methods = routes(np.zeros(1),np.zeros(1),*[np.ones(1,int)]*3,[28,40,52])
        rows = []
        for method in methods:
            for parent in range(4):
                row = dict.fromkeys(FIELDS,0)
                row.update(profile="p",level="fine",method=method,block=0,parent=parent,
                           rate=int(method=="predicted" and parent==0))
                rows.append(row)
        _,pairs = aggregate(rows,dict(seed=7,blocks=1))
        self.assertEqual([pairs[0][k] for k in ("delta","lo","hi")],[.25]*3)
