from copy import deepcopy
from itertools import islice
import json
import unittest

import numpy as np

from contact_sim.frames import insertion_frame
from contact_sim.sensors import CHANNELS, Sensors, select
from contact_sim.snapshot import Snapshot
from experiments.sensors import CONFIG, TimingAudit, setup
from experiments.timing import STEP, check, probe


class TimingTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CONFIG.read_text())
        self.v = self.cfg["sensors"]["vision"]
        self.w = self.cfg["sensors"]["wrist"]

    def sample(self, step=80):
        run, sensors = setup(self.cfg)
        rows = run.samples(observe_solve=sensors)
        list(islice(rows, step+1))
        return sensors.observation()

    def test_hand_timing(self):
        a = dict(sampled=70, received=90, valid=True)
        b = dict(sampled=95, received=110, valid=True)
        self.assertEqual(select([b, a], 100, 30), ([a], "ok"))
        self.assertEqual(select([a, b], 100, 29), ([], "expired"))
        self.assertEqual(select([b], 100, 30), ([], "waiting"))
        self.assertEqual(select([a], 100, 30, 8), ([a], "short_history"))

    def test_select_arrival_order_duplicates_and_future(self):
        a = dict(seq=3, sampled=70, received=98, valid=True, value=[3])
        b = dict(a, seq=5, sampled=90, received=95, value=[5])
        duplicate = dict(b, received=100, value=[-5])
        # A late older sample can fill a real gap. The missing sequence stays missing.
        expected = ([a, b], "short_history")
        for future in ([], [dict(a, received=101, value=None)],
                       [dict(a, seq=6, sampled=99, received=110, value=[1e6])],
                       [dict(b, seq=7, sampled=101, received=130, value=None)]):
            frames, status = select(future + [duplicate, a, b], 100, 10, 3)
            self.assertEqual((frames, status), expected)
            frames[-1]["value"][0] = 42
            self.assertEqual(b["value"], [5])
        self.assertEqual(select([a, b, duplicate], 100, 9, 2), ([], "expired"))

    def test_select_rejects_clock_jumps_and_bad_feedback(self):
        good = dict(seq=4, sampled=80, received=90, valid=True, clock="simulation")
        for changes in (dict(seq=3), dict(sampled=79), dict(sampled=101),
                        dict(sampled=-2), dict(received=99.5), dict(clock="unmapped"),
                        dict(valid=False), dict(seq=-1), dict(channel="pose", sampled=100),
                        dict(channel="wrist", sampled=100)):
            with self.subTest(changes=changes):
                bad = dict(good, seq=5, sampled=95, received=100)
                bad.update(changes)
                self.assertEqual(select([bad, good], 100, 20), ([good], "ok"))
        self.assertEqual(select([dict(good, valid=False)], 100, 20), ([], "invalid"))
        self.assertEqual(select([dict(good, sampled=120)], 100, 20), ([], "waiting"))
        self.assertEqual(select([dict(good, channel="vision", received=80)], 80, 0),
                         ([dict(good, channel="vision", received=80)], "ok"))

    def test_live_late_frame_and_duplicate_do_not_evict_history(self):
        self.w["history"] = 3
        audit = TimingAudit(.0005)
        run, sensors = setup(self.cfg, on_receive=audit.receive)
        rows = run.samples(observe_solve=sensors)
        list(islice(rows, 5))
        delayed = next(m for m in sensors.state["pending"]
                       if m["channel"] == "wrist" and m["seq"] == 1)
        delayed["received"] = 17
        list(islice(rows, 12))  # seq 2 arrives before seq 1
        obs = sensors.observation()
        self.assertEqual([m["seq"] for m in obs["wrist"]["frames"]], [0, 2])
        self.assertEqual(obs["wrist"]["status"], "short_history")
        late = deepcopy(obs["wrist"]["frames"][0])
        next(rows)
        good = sensors.observation()["wrist"]
        self.assertEqual([m["seq"] for m in good["frames"]], [0, 1, 2])
        self.assertEqual(good["status"], "ok")
        duplicate = dict(delayed, received=18, value=None)
        sensors.state["pending"].extend([duplicate, dict(late, received=21)])
        next(rows)
        self.assertEqual(sensors.observation()["wrist"]["frames"], good["frames"])
        list(islice(rows, 3))
        self.assertEqual([m["seq"] for m in sensors.observation()["wrist"]["frames"]],
                         [1, 2, 3])
        self.assertEqual([r["reason"] for r in audit.rows if r["reason"]],
                         ["duplicate", "outside_history"])

    def test_lost_frames_and_expiry_audit(self):
        audit = TimingAudit(.0005)
        run, sensors = setup(self.cfg, on_receive=audit.receive)
        rows = run.samples(observe_solve=sensors)
        list(islice(rows, 9))
        pending = sensors.state["pending"]
        pending.remove(next(m for m in pending if m["channel"] == "wrist" and m["seq"] == 1))
        list(islice(rows, 28))
        obs = sensors.observation()
        self.assertEqual(obs["wrist"]["status"], "short_history")
        self.assertEqual([m["seq"] for m in obs["wrist"]["frames"]], [0, 2, 3, 4, 5, 6, 7])
        self.assertEqual(probe(obs), (None, None))
        list(islice(rows, 44))
        pending = sensors.state["pending"]
        pending.remove(next(m for m in pending if m["channel"] == "vision"))
        list(islice(rows, 80))
        self.assertEqual(sensors.observation()["vision"]["age_s"], .08)
        next(rows)
        obs = sensors.observation()
        self.assertEqual(obs["vision"]["status"], "expired")
        self.assertFalse(obs["vision"]["frames"])
        audit.decision(sensors, obs)
        expired = next(r for r in audit.rows if r["reason"] == "expired")
        self.assertEqual((expired["seq"], expired["sampled"], expired["received"],
                          expired["decision_step"], expired["used_step"]), (0, 0, 60, 161, None))

    def test_live_clock_and_physics_step_jumps(self):
        audit = TimingAudit(.0005)
        run, sensors = setup(self.cfg, on_receive=audit.receive)
        rows = run.samples(observe_solve=sensors)
        list(islice(rows, 11))
        before = sensors.observation()["wrist"]["frames"]
        for step in (10, 12, 11.0):
            with self.assertRaises(ValueError):
                sensors(run.model, run.data, dict(step=step))
        msg = dict(before[0], seq=2, sampled=8, received=11)
        sensors.state["pending"].extend([dict(msg, clock="other"), dict(msg, sampled=9),
                                         dict(msg, received=7), dict(msg, valid=False)])
        next(rows)
        self.assertEqual(sensors.observation()["wrist"]["frames"], before)
        self.assertEqual([r["reason"] for r in audit.rows if r["reason"]],
                         ["wrong_clock", "clock_jump", "clock_jump", "invalid"])
        next(rows)
        self.assertEqual(sensors.observation()["wrist"]["frames"][-1]["seq"], 1)

    def test_future_timestamp_does_not_change_waiting_or_reappear(self):
        audit = TimingAudit(.0005)
        run, sensors = setup(self.cfg, on_receive=audit.receive)
        rows = run.samples(observe_solve=sensors)
        next(rows)
        msg = next(m for m in sensors.state["pending"] if m["channel"] == "wrist")
        sensors.state["pending"].append(dict(msg, sampled=4, received=1, seq=1))
        for row in islice(rows, 7):
            self.assertEqual(sensors.observation()["wrist"]["status"], "waiting")
        self.assertEqual(audit.rows[0]["reason"], "future_sample")
        next(rows)
        self.assertEqual(sensors.observation()["wrist"]["frames"], [msg])

    def test_initial_occlusion_restores_from_both_queue_formats(self):
        self.v["occluded_seq"] = [0]
        run, sensors = setup(self.cfg)
        rows = run.samples(observe_solve=sensors)
        list(islice(rows, 61))
        obs = sensors.observation()
        self.assertEqual(obs["vision"]["status"], "invalid")
        modern = Snapshot.capture(run)
        self.assertEqual(Sensors(modern.restore()).observation(), obs)
        legacy = modern.restore()
        state = legacy.records["sensors"]
        state["delivered"]["vision"] = [state.pop("invalid")["vision"]]
        restored = Sensors(legacy)
        self.assertEqual(restored.observation(), obs)
        list(islice(legacy.samples(observe_solve=restored), 80))
        self.assertEqual(restored.observation()["vision"]["status"], "ok")
        self.assertFalse(restored.state["invalid"])

    def test_tampered_in_flight_values_become_visible_only_on_arrival(self):
        run, sensors = setup(self.cfg)
        rows = run.samples(observe_solve=sensors)
        list(islice(rows, STEP+1))
        for name in CHANNELS:
            with self.subTest(channel=name):
                branch = Snapshot.capture(run).restore()
                other = Sensors(branch)
                msg = next(m for m in other.state["pending"] if m["channel"] == name)
                msg["value"] = {"marker": True}
                recovered = branch.samples(observe_solve=other)
                self.assertEqual(other.observation(), sensors.observation())
                list(islice(recovered, msg["received"]-STEP-1))
                self.assertNotIn(msg, other.observation()[name]["frames"])
                next(recovered)
                self.assertIn(msg, other.observation()[name]["frames"])

    def test_contact_decision_isolation_and_positive_controls(self):
        run, sensors = setup(self.cfg)
        rows = run.samples(observe_solve=sensors)
        list(islice(rows, STEP))
        snapshot = Snapshot.capture(run)
        next(rows)
        results, audit = check(snapshot, sensors.observation())
        self.assertTrue(all(r["passed"] for r in results))
        self.assertEqual([r["choice"] for r in results], ["test_A"]*9 + ["test_B"]*3)
        command = next(r for r in results if r["case"] == "command")
        for field in ("cmd_x_m", "filtered_fx_n"):
            self.assertNotEqual(results[0][field], command[field])
        self.assertEqual([(r["channel"], r["seq"]) for r in audit if r["event"] == "drop"],
                         [("vision", 26), ("wrist", 529)])
        self.assertEqual([r["reason"] for r in audit if r["status"] == "rejected"],
                         ["future_sample"]*3 + ["duplicate"] + ["same_step_feedback"]*2)
        used = [r for r in audit if r["used_step"] is not None]
        self.assertTrue(all(r["sampled"] <= r["received"] <= r["used_step"] for r in used))
        self.assertEqual([r["seq"] for r in used if r["case"] == "baseline"
                          and r["channel"] == "wrist"], list(range(521, 529)))

    def test_registration_noise_and_history_independent(self):
        base = self.sample()
        self.v["registration_m"] = [0., 0., 0.]
        no_bias = self.sample()
        def tip(o):
            return np.array(o["vision"]["frames"][0]["value"]["tip_m"])
        np.testing.assert_allclose(tip(base)-tip(no_bias), [5e-5, -3e-5, 2e-5])
        self.v.update(noise_std_m=0, axis_noise_std_rad=0)
        quiet = self.sample()
        np.testing.assert_allclose(tip(quiet), [.0006, 0., -.003])
        self.assertNotEqual(tip(quiet).tolist(), tip(no_bias).tolist())
        self.assertEqual(base["wrist"], quiet["wrist"])
        self.w["history"] = 1
        short = self.sample()
        self.assertEqual(short["wrist"]["frames"], base["wrist"]["frames"][-1:])
        self.assertEqual(short["vision"], quiet["vision"])
        self.w.update(noise_std=[0]*6)
        self.assertEqual(self.sample()["wrist"]["frames"][0]["value"]["wrench"], self.w["bias"])

    def test_contact_history_and_pose_source(self):
        self.w.update(noise_std=[0]*6, bias=[0]*6, alpha=1.)
        source, sensors = setup(self.cfg)
        rows = list(islice(source.samples(contact_details=True, observe_solve=sensors), 2161))
        obs = sensors.observation()
        frames = obs["wrist"]["frames"]
        self.assertEqual([f["sampled"] for f in frames], list(range(2124, 2153, 4)))
        for f in frames:
            row = rows[f["sampled"]]
            force = insertion_frame().vector_to_task([row["constraint_"+a+"_n"] for a in "xyz"])
            np.testing.assert_allclose(f["value"]["wrench"][:3], force, atol=1e-14)
        self.assertTrue(any(abs(f["value"]["wrench"][4]) > 1e-7 for f in frames))
        pose = obs["pose"]["frames"][0]
        row = rows[pose["sampled"]]
        expected = insertion_frame().point_to_task([row[a+"_m"] for a in "xyz"])
        np.testing.assert_array_equal(pose["value"]["center_m"], expected)
        self.assertAlmostEqual(obs["skew_s"], .036)

    def test_occlusion_and_resume(self):
        source, sensors = setup(self.cfg)
        rows = source.samples(observe_solve=sensors)
        list(islice(rows, 2153))
        branch = Snapshot.capture(source).restore()
        other = Sensors(branch)
        recovered = branch.samples(observe_solve=other)
        expired = []
        for row in islice(rows, 250):
            next(recovered)
            if row["command_update"]:
                obs = sensors.observation()
                self.assertEqual(other.observation(), obs)
                if obs["vision"]["status"] == "expired":
                    self.assertFalse(obs["vision"]["frames"])
                    expired.append(row["step"])
        self.assertEqual(expired, [2280, 2320, 2360])
        self.assertEqual(sensors.observation()["vision"]["status"], "ok")

    def test_bad_settings(self):
        for key, bad in (("period_s", .0003), ("history", 0), ("noise_std", [0]*5),
                         ("delay_s", 0), ("alpha", 2)):
            old = self.w[key]
            self.w[key] = bad
            with self.assertRaises(ValueError):
                setup(self.cfg)
            self.w[key] = old
