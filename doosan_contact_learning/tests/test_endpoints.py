import json
from math import pi, sqrt
import unittest

import numpy as np

from experiments.endpoints import CONFIG, examples
from tasks.endpoints import SlotPoint, SurfacePoint, peg, placement, surface


class EndpointTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = json.loads(CONFIG.read_bytes())
        cls.cases = examples(cls.cfg)
        cls.fixture = dict(peg_radius_m=.005, bore_radius_m=.0055, chamfer_m=.001, clamp_rad=0.)

    def test_peg_progress_and_endpoint(self):
        self.assertTrue(self.cases["peg_held"]["completed"])
        self.assertEqual(self.cases["peg_outside"]["ph"], 0.)
        withdrawn = self.cases["peg_withdrawn"]
        self.assertEqual(withdrawn["ph"], 1.)
        self.assertFalse(withdrawn["completed"])
        self.assertAlmostEqual(withdrawn["slip_m"], .001)
        self.assertFalse(self.cases["peg_overload"]["completed"])

    def test_fork_and_penetration(self):
        r = peg([(0, 0, .012)]*7, [.001]+[0.]*6, self.fixture, self.cfg["peg"], .02,
                fork=1, first=3)
        self.assertTrue(r["prefix_invalid"])
        self.assertFalse(r["branch_invalid"])
        self.assertFalse(r["completed"])
        self.assertEqual(r["first_invalid_step"], 0)
        self.assertEqual(r["p0"], 1.)

    def test_polygon_rotation(self):
        args = ([(.000556, 0., .012)]*6, [0]*6)
        self.assertEqual(peg(*args, self.fixture, self.cfg["peg"], .02)["ph"], 0.)
        tilted = dict(self.fixture, clamp_rad=pi/32)
        self.assertTrue(peg(*args, tilted, self.cfg["peg"], .02)["completed"])

    def test_surface_union_and_loss(self):
        self.assertEqual(self.cases["surface_repeat"]["ph"], 1.)
        self.assertEqual(self.cases["surface_jump"]["ph"], 0.)
        lost = self.cases["surface_lost"]
        self.assertAlmostEqual(lost["ph"], .8)
        self.assertAlmostEqual(lost["loss_fraction"], .1)
        self.assertAlmostEqual(lost["rmse_n"], .3/sqrt(10))
        self.assertAlmostEqual(lost["contact_s"], .18)

    def test_reference_normals_and_path_band(self):
        n = (0., .6, .8)
        def point(s, normal=n, err=0.):
            return SurfacePoint(s, err, normal, (0., .18, .24))
        path = [point(0.), point(.0008), point(.0003), point(.0012), point(.002, err=.001)]
        r = surface(path, self.cfg["surface"], .02)
        self.assertAlmostEqual(r["ph"], .12)
        self.assertAlmostEqual(r["rmse_n"], 0.)
        with self.assertRaises(ValueError):
            surface(path+[point(.002, (0., -.6, -.8))], self.cfg["surface"], .02)

    def test_timeout_and_synchronous_failure(self):
        path = [SurfacePoint(i*.001, 0., (0,0,1), (0,0,.3)) for i in range(11)]
        self.assertEqual(surface(path, self.cfg["surface"], .03)["failure"], "timeout")
        path[-1] = SurfacePoint(.01, 0., (0,0,1), (0,0,.3), failure="overload")
        self.assertFalse(surface(path, self.cfg["surface"], .02)["completed"])

    def test_held_release_and_drop(self):
        self.assertTrue(self.cases["placement_held"]["constrained"])
        self.assertFalse(self.cases["placement_held"]["completed"])
        self.assertTrue(self.cases["placement_released"]["completed"])
        self.assertFalse(self.cases["placement_drop"]["completed"])
        self.assertAlmostEqual(self.cases["placement_drop"]["slip_m"], .001)

    def test_misoriented_blocked_and_reversed(self):
        self.assertEqual(self.cases["placement_wrong"]["ph"], 0.)
        self.assertEqual(self.cases["placement_reverse"]["failure"], "stage_reversal")
        slot = self.cfg["placement"]
        entry = SlotPoint((0,0,0))
        seat = SlotPoint((0,0,.003))
        blocked = SlotPoint((0,0,.001), legal=False)
        self.assertEqual(placement([entry, blocked, seat], slot, .02)["ph"], 0.)
        self.assertEqual(placement([entry, seat], slot, .02)["failure"], "skipped_entry")
        self.assertFalse(placement([seat]*10, slot, .02)["constrained"])

    def test_hold_duration_and_failure_priority(self):
        prefix = [SlotPoint((0,0,0)), SlotPoint((0,0,.001))]
        seat = SlotPoint((0,0,.003))
        free = SlotPoint((0,0,.003), released=True)
        run = lambda seq: placement(prefix+seq, self.cfg["placement"], .02)
        self.assertFalse(run([seat]*5)["constrained"])
        self.assertEqual(run([seat]*5+[free])["failure"], "premature_release")
        self.assertFalse(run([seat]*6+[free]*5)["completed"])
        failed = SlotPoint((0,0,.003), released=True, failure="overload")
        self.assertFalse(run([seat]*6+[free]*5+[failed])["completed"])

    def test_invalid_clock(self):
        with self.assertRaises(ValueError):
            placement([SlotPoint((0,0,0))], self.cfg["placement"], 0.)
        with self.assertRaises(ValueError):
            peg([(0,0,np.nan)], [0], self.fixture, self.cfg["peg"], .02)
