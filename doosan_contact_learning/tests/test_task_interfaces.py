from copy import deepcopy
from dataclasses import replace
import json
import unittest

from experiments.decision_data import sample
from experiments.split import CONFIG
from experiments.task_interfaces import example
from tasks import task
from tasks.evaluation import Measurement, evaluate
from tasks.interfaces import FEATURES, observe, propose, screen, rank, execute

FIXTURE = ("fixture_step_v1", "fixture_cal_v1")


class InterfaceTests(unittest.TestCase):
    def setUp(self):
        self.rows = json.loads(CONFIG.read_bytes())["episodes"]
        self.desc = task.describe("placement")
        data, _, _, self.limits = sample(self.rows[2])
        self.frames = data["frames_json"]
        self.meta = dict(frame=data["frame"], reference_point=data["reference_point"],
                         units=data["units_json"])
        self.obs = self.read()
        self.menu = propose(self.desc, self.obs)
        self.checked = screen(self.desc, self.obs, self.menu, *FIXTURE)

    def read(self):
        return observe(self.frames, 100, .001, self.limits, **self.meta)

    def test_all_three_examples_and_no_metadata(self):
        for row in self.rows:
            case = example(row)
            self.assertEqual(case["default_exit"]["status"], "invalid_model")
            self.assertEqual(case["decision"]["choice"], "advance")
            self.assertEqual(len(case["execution"]["references_m"]), 4)
            changed = dict(row, initial_family="opposite_offset", episode_id="other",
                           true_error_m=-1, label=42, future_curvature=9)
            for key in ("fixture_screen", "decision", "execution"):
                self.assertEqual(case[key], example(changed)[key])
            for c in case["fixture_screen"]["checks"]:
                self.assertEqual(c["action"]["delta"][3:], (0.,)*3)

    def test_arrival_and_estimate_change(self):
        b = deepcopy(self.frames["vision"][0])
        b.update(seq=1, sampled=95, received=110)
        b["value"]["tip_m"][1] *= -1
        self.frames["vision"].append(b)
        self.frames["truth"] = {"offset": 1}
        self.assertEqual(self.read(), self.obs)
        b["received"] = 100
        changed = propose(self.desc, self.read())
        self.assertEqual(changed[1].delta[1], -self.menu[1].delta[1])
        self.assertNotEqual(changed, self.menu)
        b["value"]["label"] = 4
        with self.assertRaisesRegex(ValueError, "whitelist"):
            self.read()

    def test_surface_force_band_and_task_match(self):
        obs = replace(self.obs, frame="surface_local", reference_point="tool_wrist",
                      tip_m=(0., 0., 0.))
        desc = task.describe("surface")
        for force, sign in [(.1, 1), (.3, 0), (.5, -1)]:
            changed = replace(obs, wrench_history=((0, 0, -force, 0, 0, 0),))
            actions = {a.action_id: a.delta for a in propose(desc, changed)}
            self.assertEqual(actions.get("correct", (0,)*6)[2], sign*desc.scale_m)
        with self.assertRaisesRegex(ValueError, "frame"):
            propose(desc, self.obs)
        self.meta["units"]["length"] = "mm"
        with self.assertRaises(ValueError):
            self.read()

    def test_stale_or_unavailable_exits(self):
        self.limits["vision"]["max_age_s"] = .029
        self.assertIsNone(self.read())
        for obs, versions, reason in [(None, FIXTURE, "invalid_observation"),
                                      (self.obs, (), "invalid_model"),
                                      (self.obs, (FIXTURE[0], "old"), "invalid_calibration")]:
            result = screen(self.desc, obs, propose(self.desc, obs), *versions)
            choice = rank(result, lambda _: self.fail("unexpected ranking"))
            self.assertIsNone(choice.choice)
            log = execute(result, choice)
            self.assertEqual(log.status, reason)
            self.assertFalse(log.references_m)

    def test_mask_order_features_and_rejected_choice(self):
        seen = []
        choice = rank(self.checked, lambda x: seen.append(x) or 1.)
        self.assertEqual(choice.choice, "advance")
        self.assertEqual(len(seen), 2)
        self.assertEqual(len(seen[0]), len(FEATURES))
        self.assertEqual(seen[0][6:12], self.desc.dof_mask)
        self.assertEqual(seen[0][14:17], self.obs.tip_m)
        self.assertEqual(seen[0][-3:], self.obs.ages_s)
        self.assertEqual(self.checked.checks[1].reason, "step_limit")
        self.assertEqual(execute(self.checked, replace(choice, choice="correct")).status,
                         "not_allowed")
        reverse = screen(self.desc, self.obs, reversed(self.menu), *FIXTURE)
        self.assertEqual(self.checked, reverse)
        with self.assertRaisesRegex(ValueError, "menu"):
            screen(self.desc, self.obs, self.menu[:-1], *FIXTURE)
        with self.assertRaisesRegex(ValueError, "score"):
            rank(self.checked, lambda _: float("nan"))

    def test_fixed_budget_and_reference_endpoint(self):
        for direction in (1, -1):
            decision = rank(self.checked, lambda x: direction*x[12])
            log = execute(self.checked, decision)
            self.assertEqual(len(log.controller_log), 4)
            self.assertEqual(len(log.references_m), 4)
            self.assertAlmostEqual(log.references_m[-1][2],
                                   self.obs.reference_m[2]+direction*self.desc.scale_m)

    def test_offline_failure_and_rollback_do_not_affect_decision(self):
        initial = rank(self.checked)
        end = Measurement(1., .3, True)
        self.assertTrue(evaluate([end])["completed"])
        self.assertFalse(evaluate([replace(end, failure="overload")])["completed"])
        trace = evaluate([end, Measurement(.4, .1, False)])
        self.assertEqual((trace["progress"], trace["peak_progress"]), (.4, 1.))
        self.assertFalse(trace["completed"])
        self.assertEqual(rank(self.checked), initial)
        with self.assertRaises(ValueError):
            evaluate([replace(end, cost=float("nan"))])
