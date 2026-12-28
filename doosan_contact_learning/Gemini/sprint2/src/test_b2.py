"""No device access. Native checks inspect exports without calling the SDK."""
import ctypes as ct
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import numpy as np
import b2_run as run
import b2_control as c
import b2_analysis as m


def frame():
    f = np.zeros(28)
    f[23:26] = [1, 12, 1]
    return f


class Plant:
    """Ideal sampled position follower and unilateral 20 N/mm spring."""
    def __init__(self, overload=None):
        self.f = frame()
        self.t = 100.
        self.events = []
        self.overload = overload

    def frame(self):
        return self.f.copy()

    def clock(self):
        self.t += .0001
        return self.t

    def call(self, op, *args):
        if op == "send_xyz":
            self.f[:3] = args[0][:3]
        self.events.append((op, *args))

    def sample(self, arm):
        self.t += .016
        self.f[18] = self.t
        w = np.zeros(6)
        w[2] = max(0, (-22-self.f[2])*20)
        if self.overload is not None and self.f[2] < -10:
            w[self.overload] = 10 if self.overload < 3 else .5
        return self.t, self.frame(), w, w


def air_log():
    t = np.arange(0, 30.001, .02)
    x = np.array([c.air(i) for i in t])
    y = np.array([c.air(max(0, i-.073)) for i in t])
    return np.column_stack([t, x, t, y])


class TestB2(unittest.TestCase):
    def handover(self, rc, state=3):
        from unittest.mock import Mock
        arm = Mock(feedback_limit=.150)
        arm.dll.request_control.return_value = rc
        f = frame()
        f[23:25] = [state, 4]
        arm.frame.return_value = f
        sensor = Mock()
        sensor.sample.return_value = (0, f, None, np.zeros(6))
        return arm, sensor

    def test_standby_skips_enable(self):
        arm, sensor = self.handover(0, 1)
        with patch.object(run, "baseline"), patch.object(run, "confirm") as ask:
            run.acquire(arm, sensor, frame(), False)
            ask.assert_not_called()
            arm.call.assert_called_once_with("enter_autonomous")

    def test_grant_off_one_enable(self):
        from unittest.mock import call
        arm, sensor = self.handover(7)
        with patch.object(run, "baseline"), patch.object(run, "confirm") as ask:
            run.acquire(arm, sensor, frame(), False)
            ask.assert_not_called()
            self.assertEqual(arm.call.call_args_list,
                             [call("enable_after_grant"), call("enter_autonomous")])
            arm.dll.request_control.assert_called_once()

    def test_grant_veto(self):
        for k, value in ((23, 5), (24, 3), (25, 0), (26, 1), (27, .151), (0, 1)):
            arm, sensor = self.handover(7)
            arm.frame.return_value[k] = value
            with patch.object(run, "confirm"), self.assertRaises(c.Trip):
                run.acquire(arm, sensor, frame(), False)
            arm.call.assert_not_called()

    def test_air_off_initial(self):
        for safety in (2, 4):
            park = frame()
            park[23:26] = [3, safety, 0]
            arm, sensor = self.handover(7)
            arm.frame.return_value[24] = safety
            arm.dll.request_air_off.return_value = 7
            with patch.object(run, "confirm"), patch.object(run, "baseline"):
                run.acquire(arm, sensor, park, False)
            arm.dll.request_air_off.assert_called_once()
            arm.dll.request_control.assert_not_called()
            self.assertEqual(arm.call.call_args_list[0].args, ("enable_after_grant",))

    def test_off_does_not_override_protection(self):
        for k, value in ((24, 3), (26, 1), (27, .16)):
            f = frame()
            f[23:26] = [3, 4, 0]
            f[k] = value
            arm, sensor = self.handover(7)
            with self.assertRaises(c.Trip):
                run.acquire(arm, sensor, f, False)
            arm.dll.request_air_off.assert_not_called()
            arm.call.assert_not_called()

    def test_off_only_before_air_grant(self):
        park = frame()
        park[23:26] = [3, 2, 0]
        with self.assertRaises(c.Trip):
            c.check_frame(park, park, True, air_off=True)
        with self.assertRaises(c.Trip):
            run.stationary(park, park)

    def test_grant_cancel(self):
        from unittest.mock import Mock
        args = Mock(stage="air")
        arm, sensor = self.handover(7)
        with patch.object(run, "confirm", side_effect=c.Trip("cancelled")), self.assertRaises(c.Trip):
            run.run_stage(args, arm, sensor, frame(), Path("."), ["start"])
        arm.dll.request_control.assert_not_called()
        arm.call.assert_not_called()

    def test_single_start(self):
        from unittest.mock import Mock
        args = Mock(stage="air")
        arm, sensor = self.handover(7)
        with tempfile.TemporaryDirectory() as out, patch.object(run, "confirm") as ask, \
                patch.object(run, "baseline", return_value=(np.zeros(6), [])), \
                patch.object(run, "drive", side_effect=c.Trip("test end")), self.assertRaises(c.Trip):
            run.run_stage(args, arm, sensor, frame(), Path(out), ["start"])
        ask.assert_called_once()
        arm.dll.request_control.assert_called_once()
        self.assertEqual(arm.call.call_count, 2)

    def test_no_random_confirmation(self):
        with patch.object(run.sys.stdin, "isatty", return_value=True), \
                patch.object(run.sys.stdout, "isatty", return_value=True), \
                patch("builtins.input", side_effect=["y", "q", ""]), \
                patch.object(run, "clock", side_effect=AssertionError):
            run.confirm("AIR")
            for _ in range(2):
                with self.assertRaises(c.Trip):
                    run.confirm("AIR")

    def test_grant_denial(self):
        for rc, contact in ((3, False), (3, True)):
            arm, sensor = self.handover(rc)
            with self.assertRaises(c.Trip):
                run.acquire(arm, sensor, frame(), contact)
            arm.call.assert_not_called()

    def test_enable_rejected_no_retry(self):
        arm, sensor = self.handover(7)
        arm.call.side_effect = c.Trip("rejected")
        with patch.object(run, "confirm"), self.assertRaises(c.Trip):
            run.acquire(arm, sensor, frame(), False)
        arm.call.assert_called_once_with("enable_after_grant")

    def test_failure_record(self):
        with tempfile.TemporaryDirectory() as d:
            for exc, expected in ((OSError("private-port"), "OSError"),
                                  (c.Trip("cancelled"), "cancelled"),
                                  (c.Trip("request_control rc=3"), "request_control rc=3"),
                                  (c.Trip("private-port"), "Trip")):
                run.record_failure(Path(d), "serial_open", exc)
                self.assertEqual(json.loads((Path(d)/"failure.json").read_text()),
                                 {"phase":"serial_open", "error":expected})

    def test_callback_profiles(self):
        for hz, limit in ((10, .150), (50, .040), (100, .040)):
            n = np.arange(8*hz)
            data = np.column_stack((n, n/hz, n/hz))
            stats = run.packet_stats(data)
            self.assertAlmostEqual(stats["hz"], hz)
            self.assertEqual(run.feedback_budget(stats), limit)
            data[-1, 2] = data[-2, 2]
            with self.assertRaises(c.Trip):
                run.feedback_budget(run.packet_stats(data))
            data[-1, 0] += 1
            with self.assertRaises(c.Trip):
                run.packet_stats(data)

    def test_feedback_budget_only(self):
        f = frame()
        f[27] = .15
        c.check_frame(f, f, feedback_limit=.150)
        with self.assertRaises(c.Trip):
            c.interval(.041)
        f[27] += .000001
        with self.assertRaises(c.Trip):
            c.check_frame(f, f, feedback_limit=.150)
        for hz, gap in ((10, 151), (50, 41), (20, 50)):
            with self.assertRaises(c.Trip):
                run.feedback_budget(dict(sync_strict=True, span_s=7, hz=hz, dt_ms={"max":gap}))

    def test_watchdog_preserves_error(self):
        from unittest.mock import Mock
        arm = object.__new__(run.Arm)
        arm.dll = Mock()
        for rc in (0, 2):
            arm.dll.stop_safe.return_value = rc
            with self.assertRaisesRegex(c.Trip, "original"):
                try:
                    raise c.Trip("original")
                except c.Trip:
                    arm.call("stop_safe", 1)
                    raise
        for rc in (1, 3, 4, 5):
            arm.dll.stop_safe.return_value = rc
            with self.assertRaises(c.Trip):
                arm.call("stop_safe", 1)

    def test_air_tracking_only(self):
        run.check_tracking(np.array([5.99, 0, 0]), np.zeros(3), 1)
        for kind, mm in ((1, 6), (2, 3), (3, 3), (4, 3)):
            with self.assertRaises(c.Trip):
                run.check_tracking(np.array([0, 0, mm]), np.zeros(3), kind)

    def test_safe_off_veto(self):
        f = frame()
        f[23:27] = [3, 2, 0, 1]
        with self.assertRaises(c.Trip):
            c.check_frame(f, f, False, .150)

    def test_touch_height_and_deceleration(self):
        law = c.Touch(25)
        law.z, law.v = -20, -6
        law.step(4, .02, 0)
        self.assertAlmostEqual(law.v, -.4)
        law.z = -21
        law.step(5, .02, 2)
        self.assertEqual(law.phase, "load")
        law = c.Touch(25)
        law.z = -20.99
        with self.assertRaises(c.Trip):
            law.step(5, .02, 2)

    def test_recovery_corridor(self):
        p = Plant()
        p.f[:3] = [.6, .6, -21]
        with patch.object(run, "clock", p.clock), patch.object(run, "confirm"):
            run.recover(p, p, frame(), np.zeros(6), True, [])
        p.f[:3] = [1.01, 0, -21]
        with self.assertRaises(c.Trip):
            run.recover(p, p, frame(), np.zeros(6), True, [])

    def test_air_force_output(self):
        data = air_log()
        w = np.zeros((len(data), 6))
        w[0, :2] = [.3, .4]
        with tempfile.TemporaryDirectory() as d:
            a = m.export(Path(d)/"air.json", air_rows=data, base_wrench=w)
            self.assertAlmostEqual(a["air"]["force_peak_N"], .5)

    def test_default_never_connects(self):
        with patch.object(run, "Arm") as arm:
            run.main([])
            run.main(["--stage", "touch"])
            arm.assert_not_called()

    def test_contact_requires_review(self):
        with patch.object(run.sys.stdin, "isatty", return_value=True):
            with self.assertRaises(c.Trip):
                run.main(["--stage", "touch", "--allow-motion"])

    def test_console(self):
        with patch.object(run.sys.stdin, "isatty", return_value=True), patch.object(run.sys.stdout, "isatty", return_value=True), patch("builtins.input", return_value="wrong"):
            with self.assertRaises(c.Trip):
                run.confirm("TEST")

    def test_symbols(self):
        if run.os.name == "nt":
            ro = run.Arm(False).dll
            rw = run.Arm(True).dll
            for name in ("stop_safe", "send_xyz", "request_control", "begin_path", "path_origin", "force_pulse", "configure_feedback",
                         "enable_after_grant", "enter_autonomous", "request_air_off"):
                self.assertFalse(hasattr(ro, name))
                self.assertTrue(hasattr(rw, name))
            for name in ("feedback", "open_connection", "close_connection", "packet_log", "current_mode"):
                self.assertTrue(hasattr(ro, name))

    def test_native_constraints(self):
        src = Path(run.__file__).with_name("b2_servol_win.cpp").read_text()
        for s in ("STOP_TYPE_SLOW;break", "STOP_TYPE_QUICK;break", "QueryPerformanceCounter",
                  "tilted(f.tcp)", "motion_flag()", "robot->servol(", "halt(1)",
                  "MANAGE_ACCESS_CONTROL_FORCE_REQUEST", "STATE_EMERGENCY_STOP"):
            self.assertIn(s, src)
        for s in ("GetTickCount", "CONTROL_RESET_SAFET_STOP", "CONTROL_RECOVERY_SAFE_STOP", "cdrflex"):
            self.assertNotIn(s, src)

    def test_trajectory(self):
        x = air_log()[:, 1:4]
        self.assertEqual(np.abs(x).max(), 8)
        self.assertFalse(x[[0, -1]].any())
        self.assertFalse((x[:, 0]*x[:, 2]).any())
        self.assertLess(np.linalg.norm(np.diff(x, axis=0), axis=1).max()/.02, 10.001)
        self.assertLess(abs(np.diff(x, n=2, axis=0)).max()/.02**2, 25)

    def test_rotation(self):
        f = frame()
        f[3:6] = (120, 0, -120)
        c.check_frame(f, frame())
        f[4] = 2.
        c.check_frame(f, frame())
        f[4] = 2.001
        with self.assertRaises(c.Trip):
            c.check_frame(f, frame())

    def test_bad_feedback(self):
        for k, v in ((27, .041), (25, 0), (23, 9), (24, 2), (26, 1), (5, np.nan)):
            f = frame()
            f[k] = v
            with self.assertRaises(c.Trip):
                c.check_frame(f, frame())

    def test_gap(self):
        c.interval(.04)
        for v in (0, -.01, .0401, np.nan):
            with self.assertRaises(c.Trip):
                c.interval(v)

    def test_tare(self):
        a = np.zeros((26, 7))
        a[:, 0] = np.arange(26)*.02
        for v in (.16, -.3, .12):
            a[:, 3] = v
            self.assertAlmostEqual(c.tare(a)[2], v)
        for v in (1, np.nan, -167):
            a[-1, 3] = v
            with self.assertRaises(c.Trip):
                c.tare(a)
        with self.assertRaises(c.Trip):
            c.tare(a[:-1])

    def test_limits_before_and_after_tare(self):
        for force, bias, touch in ((5, 0, False), (10, .2, True), (9.9, -.2, True)):
            w = np.zeros(6)
            w[0] = force
            with self.assertRaises(c.Trip):
                c.limits(w, np.array([bias, 0, 0, 0, 0, 0]), touch)
        with self.assertRaises(c.Trip):
            c.limits(np.array([0, 0, 0, .3, .4, 0]), 0, True)

    def test_clearance(self):
        for gap in (19, 31, np.nan):
            with self.assertRaises(c.Trip):
                c.Touch(gap)
        law = c.Touch(20)
        with self.assertRaises(c.Trip):
            for i in range(2000):
                law.step(i*.02, .02, 0)

    def test_stop_each_channel(self):
        for k in range(6):
            p = Plant(k)
            with patch.object(run, "clock", p.clock), self.assertRaises(c.Trip):
                run.drive(p, p, frame(), np.zeros(6), 2, 24, run.Record())
            self.assertEqual(p.events[-1], ("stop_safe", 1))

    def test_recovery(self):
        p = Plant()
        p.f[2] = -21
        logs = []
        with patch.object(run, "clock", p.clock), patch.object(run, "confirm") as confirm:
            run.recover(p, p, frame(), np.zeros(6), True, logs)
            confirm.assert_called_once()
        z = np.array(logs[0].commands)[:, 3]
        self.assertAlmostEqual(z[-1], -1)
        self.assertTrue(np.all(np.diff(z) >= 0))
        self.assertLess(np.diff(z).max(), .16)
        self.assertEqual(p.f[2], 0)

    def test_never_recover_lost(self):
        p = Plant()
        p.f[25] = 0
        with self.assertRaises(c.Trip):
            run.recover(p, p, frame(), np.zeros(6), True, [])
        self.assertFalse(p.events)

    def test_three_contacts(self):
        trials = []
        for _ in range(3):
            p = Plant()
            with patch.object(run, "clock", p.clock):
                bias, samples = run.baseline(p, p, frame())
                rows = run.drive(p, p, frame(), bias, 2, 24, run.Record())
            result = m.touch(*rows)
            self.assertLess(abs(result["steady_mean_N"]-3.5), .1)
            self.assertFalse(result["oscillation"] or result["bounce"])
            self.assertGreaterEqual(result["windows_50"], 2)
            self.assertAlmostEqual(p.f[2], 0)
            self.assertEqual(p.events[-1], ("stop_safe", 0))
            trials.append(rows)
        with tempfile.TemporaryDirectory() as d:
            summary = m.export(Path(d)/"touch.json", trials=trials)
            self.assertEqual(len(summary["touch"]), 3)

    def test_oscillation(self):
        a = np.zeros((60, 7))
        a[:, 0] = np.arange(60)*.02
        a[:, 3] = np.tile([3., 4.], 30)
        a[3, 3] = .1
        result = m.touch(a, .1, 1.12)
        self.assertTrue(result["oscillation"] and result["bounce"])

    def test_air_drive(self):
        p = Plant()
        with patch.object(run, "clock", p.clock):
            rows = run.drive(p, p, frame(), np.zeros(6), 1, 10, run.Record())
        self.assertAlmostEqual(rows[-1][0]-rows[0][0], 30, delta=.04)
        self.assertLess(m.air(rows)["dt_ms"]["max"], 25)
        self.assertEqual(p.events[-1], ("stop_safe", 0))

    def test_overrun_stops_before_next_command(self):
        p = Plant()
        def stalled(arm):
            p.t += .05
            return p.sample(arm)
        with patch.object(run, "clock", p.clock), patch.object(run.Sensor, "sample", side_effect=stalled):
            with self.assertRaises(c.Trip):
                run.drive(p, run.Sensor(None, 1), frame(), np.zeros(6), 1, 10, run.Record())
        self.assertEqual(p.events[-1], ("stop_safe", 1))
        self.assertNotIn("send_xyz", [e[0] for e in p.events])

    def test_early_contact(self):
        with self.assertRaises(c.Trip):
            c.Touch(22).step(.02, .02, 2)

    def test_interrupted(self):
        p = Plant()
        readings = [p.sample(p), KeyboardInterrupt()]
        with patch.object(run, "clock", p.clock), patch.object(p, "sample", side_effect=readings):
            with self.assertRaises(KeyboardInterrupt):
                run.drive(p, p, frame(), np.zeros(6), 1, 10, run.Record())
        self.assertEqual(p.events[-1], ("stop_safe", 1))

    def test_delay(self):
        data = air_log()
        result = m.air(data)
        for axis in ("X", "Z"):
            self.assertAlmostEqual(result[axis]["correlation_ms"], 73, delta=1)
            self.assertAlmostEqual(result[axis]["half_step_ms"], 73, delta=1)
            self.assertAlmostEqual(result[axis]["d_steps"], 3.65, delta=.05)
        data[:, 5] = 0
        with self.assertRaises(ValueError):
            m.air(data)

    def test_timing(self):
        result = m.timing([0, .020, .045, .075, .095])
        self.assertEqual(result["over_25_fraction"], .25)
        self.assertAlmostEqual(result["max"], 30)

    def test_sanitized(self):
        with tempfile.TemporaryDirectory() as d:
            out = Path(d)/"private_name.json"
            m.export(out, air_rows=air_log())
            raw = out.read_text()
            self.assertNotIn("private_name", raw)
            self.assertEqual(set(json.loads(raw)["air"]), {"X", "Z", "dt_ms"})
            with self.assertRaises(ValueError):
                m.export(out, trials=[])

    def test_recovery_origin_sync_under_feedback_jitter(self):
        class JitterPlant(Plant):
            def __init__(self):
                super().__init__()
                self.stage = 0
                self.origin = None
                self.prev_target = None

            def _set_xyz(self, xyz):
                self.f[:3] = xyz
                # Realistic M0609 joint coupling for vertical Z motion (~3.1 deg over 20 mm)
                z = xyz[2]
                self.f[13] = .06 * z
                self.f[14] = .10 * z
                self.f[16] = -.16 * z

            def call(self, op, *args):
                if op == "begin_path":
                    self.stage = args[0]
                    # Simulate -0.015 mm 10 Hz feedback jitter right at begin_path
                    if self.stage == 3:
                        self._set_xyz(self.f[:3] + np.array([0., 0., -.015]))
                        self.lift_origin = self.f[:6].copy()
                    self.origin = self.f[:6].copy()
                    self.prev_target = self.f[:3].copy()
                elif op == "send_xyz":
                    xyz = np.array([args[0][0], args[0][1], args[0][2]], float)
                    if self.stage == 3:
                        dz = xyz[2] - self.origin[2]
                        if dz < 0 or dz > 20.00001 or xyz[2] < self.prev_target[2]:
                            raise c.Trip("send_xyz rc=6")
                    self.prev_target = xyz.copy()
                    self._set_xyz(xyz)
                self.events.append((op, *args))

            def path_origin(self):
                return self.origin.copy()

        p = JitterPlant()
        p._set_xyz(np.array([0., 0., -22.1]))
        logs = []
        def drift_during_confirm(_label):
            # Simulate additional idle jitter while waiting for operator 'y'
            p._set_xyz(p.f[:3] + np.array([0., 0., -.014]))
        with patch.object(run, "clock", p.clock), patch.object(run, "confirm", side_effect=drift_during_confirm):
            run.recover(p, p, frame(), np.zeros(6), True, logs)
        z = np.array(logs[0].commands)[:, 3]
        self.assertTrue(np.all(np.diff(z) >= 0))
        self.assertAlmostEqual(z[-1] - p.lift_origin[2], 20., places=6)
        self.assertAlmostEqual(p.f[2], 0., places=4)
        self.assertLess(np.max(np.abs(p.f[12:18])), 1e-3)
        # Final park verification must still reject >0.2 deg joint drift
        bad = frame()
        bad[16] = .25
        with self.assertRaises(c.Trip):
            run.stationary(bad, frame())

    def test_recovery_preserves_initial_failure_reason(self):
        from unittest.mock import Mock
        args = Mock(stage="touch", gap_mm=25.)
        arm, sensor = self.handover(0, 1)
        progress = ["start"]
        with tempfile.TemporaryDirectory() as d:
            folder = Path(d)
            with patch.object(run, "confirm"), \
                    patch.object(run, "baseline", return_value=(np.zeros(6), np.zeros((26, 7)))), \
                    patch.object(run, "drive", side_effect=c.Trip("contact range")), \
                    patch.object(run, "recover", side_effect=c.Trip("send_xyz rc=6")):
                try:
                    run.run_stage(args, arm, sensor, frame(), folder, progress)
                except c.Trip as exc:
                    run.record_failure(folder, progress[0], exc, initial=getattr(exc, "_b2_initial", None))
            self.assertEqual(json.loads((folder/"stop_reason.json").read_text()),
                             {"phase": "drive", "error": "contact range"})
            self.assertEqual(json.loads((folder/"failure.json").read_text()),
                             {"phase": "recover", "error": "send_xyz rc=6",
                              "initial_phase": "drive", "initial_error": "contact range"})

    def test_touch_lift_speed_immune_to_bimodal_sensor_timestamps(self):
        class BimodalPlant(Plant):
            def __init__(self):
                super().__init__()
                self.k = 0
                self.sensor_t = 100.
                self.prev_cmd = None
                self.prev_t = None

            def sample(self, arm):
                # Emulate FTDI 16 ms / 16 ms / 16 ms / 32 ms bimodal USB packet timestamps
                self.sensor_t += .032 if (self.k % 4 == 3) else .016
                self.k += 1
                self.t = max(self.t + .0001, self.sensor_t)
                self.f[18] = self.sensor_t
                w = np.zeros(6)
                w[2] = max(0, (-20. - self.f[2]) * 20)
                return self.sensor_t, self.frame(), w, w

            def call(self, op, *args):
                if op == "send_xyz":
                    xyz = np.array([args[0][0], args[0][1], args[0][2]], float)
                    if self.prev_cmd is not None:
                        step = np.linalg.norm(xyz - self.prev_cmd)
                        dt = min(.040, self.t - self.prev_t)
                        if step > 8. * dt + 1e-6:
                            raise c.Trip("send_xyz rc=7")
                    self.prev_cmd = xyz.copy()
                    self.prev_t = self.t
                    self.f[:3] = xyz
                self.events.append((op, *args))

        p = BimodalPlant()
        with patch.object(run, "clock", p.clock):
            rows = run.drive(p, p, frame(), np.zeros(6), 2, 23, run.Record())
        result = m.touch(*rows)
        self.assertLess(abs(result["steady_mean_N"] - 3.5), .15)
        self.assertFalse(result["bounce"] or result["oscillation"])
        self.assertAlmostEqual(p.f[2], 0., places=4)
