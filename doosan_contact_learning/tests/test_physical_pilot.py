from collections import Counter
import json
from math import hypot
import unittest

from experiments import physical_pilot, spiral_trial
from experiments.records import ROOT


class PilotTests(unittest.TestCase):
    def setUp(self):
        self.settings = {t:json.loads((ROOT/"configs"/(t+".json")).read_bytes())
                         for t in ("surface","placement")}

    def test_spiral(self):
        p = spiral_trial.waypoint(10,(0,0),(0,0),cap=1)
        self.assertAlmostEqual(p.delta[0],.0005)
        self.assertAlmostEqual(p.delta[1],0)
        step = spiral_trial.waypoint(1,(.001,.001),(0,0))
        self.assertAlmostEqual(hypot(*step.delta[:2]),.000125)
        self.assertEqual(step.delta[2],0)
        with self.assertRaises(ValueError):
            spiral_trial.waypoint(21,(0,0),(0,0))

    def test_strata_and_seeds(self):
        plan = list(physical_pilot.design(self.settings))
        self.assertEqual(plan,list(physical_pilot.design(self.settings)))
        self.assertEqual(len({f["seed"] for t,f in plan}),44)
        self.assertTrue(all(f["split_role"]=="development" for t,f in plan))
        self.assertEqual(Counter(t for t,f in plan),dict(peg=20,surface=12,placement=12))
        self.assertEqual(Counter(f["stratum"] for t,f in plan if t=="peg"),
                         {f"{x}_{y}":5 for x in (450,550) for y in (1060,1300)})
        self.assertEqual(Counter(f["stratum"] for t,f in plan if t=="surface"),
                         dict(flat=4,slope=4,arc=4))
        self.assertEqual({f["stratum"] for t,f in plan if t=="placement"},{"tight","wide"})

    def test_no_release(self):
        self.settings["placement"]["action_release"] = True
        with self.assertRaises(ValueError):
            list(physical_pilot.design(self.settings))

    def test_readiness_counts_index_zero(self):
        from experiments.evaluate import blockers
        reasons = dict(blockers([dict(task="peg",first_disagreement="0")],
                                [dict(task="peg",overload="True")]))
        self.assertNotIn("no execution disagreement",reasons["peg"])
        self.assertIn("no overload exit",reasons["surface"])
        self.assertTrue(all("T41 unsigned" in r for r in reasons.values()))
