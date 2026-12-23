import tempfile
import unittest
from pathlib import Path
import numpy as np
from experiments.route_b_fork import design,config,slot,surface
from experiments.fork_review import comparisons,rules


class ForkTests(unittest.TestCase):
    def setUp(self):
        self.jobs = list(design(config("route_b_fork")))
        self.ep = config("endpoints")

    def test_unique_and_paired(self):
        self.assertEqual(len({j["name"] for j in self.jobs}),24)
        self.assertEqual(len({j["seed"] for j in self.jobs}),24)
        for i in range(0,24,2):
            self.assertEqual(self.jobs[i]["value"],self.jobs[i+1]["value"])

    def test_observable_only(self):
        self.assertEqual(rules("P",dict(xy=[.0007,0]))["vision"],"minus")
        self.assertEqual(rules("I",dict(yaw=-.036))["vision"],"plus")
        v = dict(wrist=dict(values=[dict(wrench=[0,0,-f,0,0,0]) for f in [.36]*7+[.2]]))
        self.assertEqual(rules("S",v),dict(current="press",history="ease",vision="maintain"))

    def test_immediate_violation_is_not_future_reversal(self):
        r = dict(a=dict(p1=.8,first_ok="True",completed="False"),
                 b=dict(p1=.2,first_ok="True",completed="True"))
        self.assertTrue(comparisons(r)[0]["reversal"])
        r["a"]["first_ok"]="False"
        self.assertFalse(comparisons(r)[0]["reversal"])

    def test_guided_release(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            _,rows = slot(self.jobs[-2],path,self.ep["placement"])
            self.assertEqual(len({r["prefix"] for r in rows}),1)
            self.assertEqual([r["action"] for r in rows if r["completed"]],["minus"])
            with np.load(path/"minus.npz") as file:
                raw = file["trace"]
            self.assertFalse(raw[2480:,8:12].any())
            self.assertTrue(raw[2480:,19].all())
            self.assertGreater(rows[0]["slip"],0)
            self.assertAlmostEqual(rows[0]["release_s"],.12)

    def test_equal_tangent(self):
        with tempfile.TemporaryDirectory() as tmp:
            _,rows = surface(self.jobs[8],Path(tmp),self.ep["surface"])
            self.assertEqual(len({r["prefix"] for r in rows}),1)
            self.assertTrue(all(r["first_ok"] and r["arc"]>.0095 for r in rows))
            self.assertEqual([r["action"] for r in rows if not r["completed"]],["press"])
