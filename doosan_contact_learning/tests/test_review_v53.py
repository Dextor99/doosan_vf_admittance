import json
import unittest
from copy import deepcopy

import numpy as np

from experiments import review_v53 as audit


class SupportReviewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.case = next(audit.episode.cases(json.loads(audit.episode.CONFIG.read_bytes())))

    def test_band_edges(self):
        for value,index in ((.8499,0),(.85,1),(1.15,1),(1.1501,2),(2,2),(3,3),(4,4),(5,5),(5.01,6)):
            self.assertEqual(audit.band(value),audit.BANDS[index])
        with self.assertRaises(ValueError):
            audit.band(float("nan"))

    def test_archive_frame_times_and_reference(self):
        view = deepcopy(self.case.initial[1])
        view["vision"]["age_s"] = .02
        pose = view["pose"]["values"][-1]
        pose.update(center_m=[0,0,.001],previous_cmd_m=[0,0,.0015],reference_m=[0,0,.0008],
                    error_m=[0,0,.0002])
        z = audit.ZERO-np.linspace(0,.001,81)
        state = audit.state(view,z,np.arange(81)>5,self.case.context[-1].mode_limits)
        self.assertAlmostEqual(state["sample_mm"],0)
        self.assertAlmostEqual(state["true_mm"],1)
        self.assertAlmostEqual(state["tracking_mm"],-.5)
        self.assertAlmostEqual(state["cumulative_mm"],.7)
        self.assertEqual(state["switch20"],1)
        view["vision"]["age_s"] = .021
        with self.assertRaises(ValueError):
            audit.state(view,z,np.arange(81)>5,self.case.context[-1].mode_limits)

    def test_modes_and_failure_reasons(self):
        seed = self.case.initial[1]
        before = deepcopy(seed)
        cases = {r["case"]:r for r in audit.probes(self.case.context,seed)}
        self.assertEqual(seed,before)
        self.assertEqual(cases["boundary"]["modes"],"approach")
        self.assertEqual(cases["past_band"]["modes"],"")
        self.assertEqual(cases["low_load"]["reason"],"unsupported_mode")
        self.assertEqual(cases["contact"]["choice"],"advance_1_zero")
        self.assertEqual(cases["lost"]["modes"],"")
        self.assertEqual(cases["overlap"]["modes"],"mouth|inside")
        self.assertFalse(cases["goal"]["hold_available"])
        self.assertEqual(cases["stale"]["reason"],"invalid_observation")
        self.assertEqual(cases["missing"]["exit"],"invalid_observation")

    def test_empty_bins_and_ambiguous_modes(self):
        view = self.case.initial[1]
        row = audit.state(view,np.zeros(401),np.ones(401),self.case.context[-1].mode_limits)
        row.update(role="model_fit",group="a",modes="mouth|inside",design="mouth",action="+z")
        rows = list(audit.summarize([row]))
        self.assertEqual(len(rows),84)
        self.assertEqual(sum(r["families"] for r in rows),2)
        self.assertTrue(all(r["contact_fraction"] is None for r in rows if not r["families"]))
        with self.assertRaises(ValueError):
            list(audit.summarize([row,row]))
