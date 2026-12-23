import json
from math import sqrt
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from experiments import hardware_log_audit as audit
from experiments import records


def sample(index, x, feedback=0, seq=None, hold=0):
    r = dict(time_s=index*.02, dt_s=.02, skew_ms=4, mode="free-6d", state=1, safety=12, access=2)
    for prefix, value in (("target", x), ("actual", feedback)):
        r.update({prefix+"_"+k: v for k, v in
                  zip(("x_mm", "y_mm", "z_mm", "qw", "qx", "qy", "qz"), (value, 0, 0, 1, 0, 0, 0))})
    if seq is not None:
        r.update(robot_sequence=seq, tracking_hold=str(hold), tracking_error_mm=abs(x-feedback),
                 rotation_tracking_error_deg=0, controller_x_mm=feedback+.1,
                 controller_y_mm=0, controller_z_mm=0, controller_a_deg=0, controller_b_deg=0,
                 controller_c_deg=0)
        for j in range(1, 7):
            r.update({f"actual_j{j}_deg": 0, f"controller_j{j}_deg": 0, f"feedback_task_velocity_{j}": 0})
    return r


BASIC = dict(mode="free-6d", start_tcp_mm_deg="0 0 0 0 0 0", sensor_to_tcp_m="0 0 -0.01")
EXTENDED = dict(BASIC, tracking_governor="1")
LIMIT = "mode=free-6d\nRobot TCP tracking error exceeded 15 mm\n"
TIMEOUT = ("mode=free-6d\n6D controller did not catch held target within 2 s: position error=2.480601 mm, "
           "rotation error=0.333792 deg. Check controller setpoints/joints in CSV.\n")


class StopAuditTests(unittest.TestCase):
    def test_no_invented_trigger_or_sequence(self):
        data = audit.timeline([sample(1, 1), sample(2, 14.987)], BASIC)
        stop = audit.stop_note(LIMIT)
        result = audit.summarize("legacy", data, BASIC, stop)
        self.assertEqual(result["last_mm"], 14.987)
        self.assertEqual(result["stop_limit_mm"], 15)
        self.assertIsNone(result["stop_error_mm"])
        self.assertIsNone(result.get("repeated_seq"))
        self.assertIsNone(data[-1].get("controller_actual_mm"))
        self.assertIsNone(list(audit.milestones("legacy", data, stop))[-1].get("time_s"))
        for malformed in (LIMIT + LIMIT, TIMEOUT.replace("free-6d", "free-xyz"), LIMIT.replace("15", "16")):
            with self.assertRaises(ValueError):
                audit.stop_note(malformed)

    def test_updates_and_hold_use_previous_target(self):
        data = [sample(1, 0, seq=10), sample(2, 5.1, seq=10), sample(3, 5.1, 0, 10, 1),
                sample(4, 5.1, 3.2, 11), sample(5, 8.3, 3.2, 11), sample(6, 8.3, 3.2, 11, 1)]
        trace = audit.timeline(data, EXTENDED)
        self.assertEqual([r["transition"] for r in trace], ["", "", "enter", "resume", "", "enter"])
        self.assertEqual(trace[1]["prior_host_actual_mm"], 0)
        self.assertAlmostEqual(trace[1]["host_controller_mm"], 5)
        self.assertAlmostEqual(trace[1]["controller_actual_mm"], .1)
        self.assertIsNone(trace[0]["repeat"])
        summary = audit.summarize("new", trace, EXTENDED, audit.stop_note(TIMEOUT))
        self.assertAlmostEqual(summary["median_update_s"], .06)
        self.assertEqual(summary["repeated_seq"], 4)
        self.assertEqual(summary["repeats_with_host_xyz_change"], 2)
        self.assertAlmostEqual(summary["last_mm"], 5.1)
        self.assertEqual(summary["stop_error_mm"], 2.480601)
        self.assertIsNone(summary["trigger_row"])
        self.assertEqual(summary["root_cause"], "unknown")

    def test_hysteresis_and_strict_timeout(self):
        self.assertEqual(audit.hold_state(None, 1, 0, .7), (1, "enter"))
        self.assertEqual(audit.hold_state(1, 3, 2, .31), (1, ""))
        self.assertEqual(audit.hold_state(1, 3.01, 2.1, .3), (1, "timeout"))
        self.assertEqual(audit.hold_state(1, 3.01, 2, .3), (None, "resume"))

    def test_zyz_and_antipodes(self):
        r = sample(1, 0, seq=1)
        r.update(controller_a_deg=90, controller_b_deg=90, controller_c_deg=0,
                 target_qw=-.5, target_qx=.5, target_qy=-.5, target_qz=-.5)
        ctrl, host = audit.pose(r, "controller"), audit.pose(r, "target")
        self.assertAlmostEqual(audit.difference(ctrl, host)[1], 0)
        self.assertAlmostEqual(audit.difference(ctrl, audit.pose(r, "actual"))[1], 120)
        r.update(target_qx=0, target_qz=0, target_qw=sqrt(.5), target_qy=sqrt(.5))
        self.assertAlmostEqual(audit.difference(ctrl, audit.pose(r, "target"))[1], 90)

    def test_inconsistent_records(self):
        for changed in (dict(time_s=.02), dict(skew_ms=float("nan")), dict(actual_qw=0),
                        dict(robot_sequence=9), dict(actual_x_mm=.1), dict(tracking_hold="1")):
            with self.subTest(changed=changed), self.assertRaises(ValueError):
                audit.timeline([sample(1, 0, seq=10), dict(sample(2, 1, seq=10), **changed)], EXTENDED)

    def test_rejects_unverified_input(self):
        cfg = json.loads(audit.CONFIG.read_bytes())
        with self.assertRaises(ValueError):
            audit.verify(dict(cfg, action_release=True))
        with TemporaryDirectory() as tmp, patch.object(audit, "LEGACY", Path(tmp)):
            f = Path(tmp) / audit.LOGS["153058"]
            f.parent.mkdir()
            f.write_text("different")
            with self.assertRaisesRegex(ValueError, "digest mismatch"):
                audit.verify(cfg)

    @unittest.skipUnless((audit.LEGACY / audit.LOGS["153058"]).exists(), "legacy evidence unavailable")
    def test_pinned_traces(self):
        with TemporaryDirectory() as tmp, patch.object(records, "OUTPUTS", Path(tmp)):
            out = audit.run()
            a, b = audit.rows(out/"hardware_log_audit.csv")
            self.assertEqual([a["rows"], b["rows"]], ["327", "364"])
            self.assertEqual(a["hold_rows"], "")
            self.assertEqual(b["hold_rows"], "143")
            self.assertEqual(b["repeated_seq"], "291")
            self.assertAlmostEqual(float(b["peak_controller_actual_mm"]), .3197506564)
            self.assertLess(float(b["max_record_delta_mm"]), 2e-5)
            self.assertLess(float(b["max_record_delta_deg"]), 1e-6)
            events = audit.rows(out/"milestones.csv")
            self.assertEqual([r["row"] for r in events if r["event"] == "hold_enter"], ["182", "265"])
            self.assertEqual([r["row"] for r in events if r["source"] == "stop.txt"], ["", ""])
