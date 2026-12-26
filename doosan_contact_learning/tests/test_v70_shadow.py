import unittest
from experiments.v70_shadow import observation,worker,mutate,FAULTS
from policy.v70_shadow import decide,decode


class ShadowTests(unittest.TestCase):
    def test_reject_each(self):
        x = observation(32,30)
        self.assertEqual(decide(x)["goal"],200)
        for name,reason in FAULTS.items():
            self.assertEqual(decide(mutate(x,name)),dict(status="reject",reason=reason,goal=None))

    def test_bad_stream(self):
        for r in worker('not json\n{"now":0,"now":1}\nnull\n'):
            self.assertEqual(r["status"],"reject")
        self.assertEqual(decode('{')['reason'],"malformed")

    def test_invalid_reading(self):
        x = observation(32,30)
        x["wrench"][2][3] = float("nan")
        self.assertEqual(decide(x)["reason"],"invalid")
        x = observation(32,30)
        x["frame"][0] = False
        self.assertEqual(decide(x)["reason"],"invalid")
        x["frame"][0] = None
        self.assertEqual(decide(x)["reason"],"invalid")
        x = observation(32,30)
        x["wrench"][0][2] = 0
        self.assertEqual(decide(x)["reason"],"trigger")
