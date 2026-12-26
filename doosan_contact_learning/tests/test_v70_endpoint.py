import unittest
from experiments.v70_endpoint import score, REFS, TIMES, LIMITS


class EndpointTests(unittest.TestCase):
    def setUp(self):
        self.p = dict(protocol_id="example",budget_ms=10,stability_ms=1,
                      max_depth_error_mm=1,max_gap_mm=1,max_slip_mm=1)
        self.r = dict(started=True,protected_stop=False,independent_measurement=True,
                      released=True,separated=True,retracted=True,stable=True,window_complete=True,
                      gap_mm=1,depth_error_mm=1,slip_mm=1,**dict.fromkeys(REFS,"example"),
                      **dict(zip(TIMES,range(7))))

    def test_denominator(self):
        self.assertIsNone(score(dict(started=False),None)["Y"])
        self.assertEqual(score(dict(started=True),None)["Y"],0)
        with self.assertRaises(ValueError):
            score({},self.p)

    def test_no_missing_pass(self):
        self.assertEqual(score(self.r,self.p)["Y"],1)
        for field in set(self.r)-{"started"}:
            self.assertEqual(score(dict(self.r,**{field:None}),self.p)["Y"],0,field)
        for field in LIMITS:
            self.assertEqual(score(self.r,dict(self.p,**{field:None}))["Y"],0)

    def test_time_stop_and_slip(self):
        for change in [dict(slip_mm=1.1),dict(gap_mm=-1),dict(stable_end_ms=5),
                       dict(release_ms=4),dict(stable_end_ms=11),dict(protected_stop=True),
                       dict(gap_mm=float("nan")),dict(released=1),dict(protocol_id="other")]:
            self.assertEqual(score(dict(self.r,**change),self.p)["Y"],0)
